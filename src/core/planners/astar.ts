import { validateGridPath } from '../environment/collision';
import type { OccupancyGrid } from '../environment/occupancyGrid';
import {
  computeAngularSmoothness,
  computeMinClearance,
  computePathLength,
} from '../metrics/pathMetrics';
import { MinHeap } from '../structures/minHeap';
import type {
  CellSearchState,
  Connectivity,
  ExpandedNodeInfo,
  GridCell,
  GridCellInspection,
  HeuristicType,
  NeighborUpdate,
  PlannerMetrics,
  PlannerSnapshot,
  PlannerStatus,
  StepNarration,
} from '../types';
import type { PathPlanner } from './planner';

export interface AStarConfig {
  heuristic: HeuristicType;
  connectivity: Connectivity;
  /** Weight multiplier for Weighted A* (1.0 = optimal A*, >1.0 = greedier/faster). */
  weight: number;
  allowCornerCutting: boolean;
}

export const DEFAULT_ASTAR_CONFIG: AStarConfig = {
  heuristic: 'octile',
  connectivity: 8,
  weight: 1.0,
  allowCornerCutting: false,
};

interface HeapEntry {
  index: number;
  g: number;
  h: number;
  f: number;
}

const DIRS_4: ReadonlyArray<readonly [number, number, number]> = [
  [1, 0, 1],
  [-1, 0, 1],
  [0, 1, 1],
  [0, -1, 1],
];

const SQRT2 = Math.SQRT2;

const DIRS_8: ReadonlyArray<readonly [number, number, number]> = [
  ...DIRS_4,
  [1, 1, SQRT2],
  [1, -1, SQRT2],
  [-1, 1, SQRT2],
  [-1, -1, SQRT2],
];

export function computeHeuristic(
  a: GridCell,
  b: GridCell,
  type: HeuristicType,
): number {
  const dx = Math.abs(a.x - b.x);
  const dy = Math.abs(a.y - b.y);
  switch (type) {
    case 'manhattan':
      return dx + dy;
    case 'euclidean':
      return Math.hypot(dx, dy);
    case 'octile': {
      const minD = Math.min(dx, dy);
      const maxD = Math.max(dx, dy);
      return maxD + (SQRT2 - 1) * minD;
    }
  }
}

export class AStarPlanner implements PathPlanner<AStarConfig> {
  readonly id = 'astar';

  private grid!: OccupancyGrid;
  private config: AStarConfig = { ...DEFAULT_ASTAR_CONFIG };
  private heap: MinHeap<HeapEntry>;
  private gCosts!: Float64Array;
  private hCosts!: Float64Array;
  private parents!: Int32Array;
  private closedFlags!: Uint8Array;
  private openFlags!: Uint8Array;
  private openCount = 0;
  private closedCount = 0;
  private maxG = 0;
  private status: PlannerStatus = 'idle';
  private startIdx = -1;
  private goalIdx = -1;
  private current: GridCell | null = null;
  private relaxedNeighbors: GridCell[] = [];
  private path: GridCell[] = [];
  private pathSet = new Set<number>();
  private elapsedMs = 0;
  private stepCount = 0;
  private narration: StepNarration = {
    kind: 'init',
    stepNumber: 0,
    current: null,
    updatedNeighbors: [],
    pathLengthCells: 0,
  };
  private cachedMetrics!: PlannerMetrics;

  constructor() {
    this.heap = new MinHeap<HeapEntry>((a, b) => {
      if (a.f !== b.f) {
        return a.f - b.f;
      }
      // Subtle tie-breaker toward lower h(n) keeps expansions focused in open space
      if (a.h !== b.h) {
        return a.h - b.h;
      }
      return a.index - b.index;
    });
  }

  init(grid: OccupancyGrid, config: AStarConfig): void {
    this.grid = grid.clone();
    this.config = {
      ...config,
      weight: Math.max(1.0, Math.min(5.0, config.weight)),
    };

    const count = this.grid.cellCount;
    this.gCosts = new Float64Array(count).fill(Infinity);
    this.hCosts = new Float64Array(count).fill(NaN);
    this.parents = new Int32Array(count).fill(-1);
    this.closedFlags = new Uint8Array(count);
    this.openFlags = new Uint8Array(count);
    this.heap.clear();
    this.openCount = 0;
    this.closedCount = 0;
    this.maxG = 0;
    this.elapsedMs = 0;
    this.stepCount = 0;
    this.current = null;
    this.relaxedNeighbors = [];
    this.path = [];
    this.pathSet.clear();

    const start = this.grid.start;
    const goal = this.grid.goal;
    this.startIdx = this.grid.index(start.x, start.y);
    this.goalIdx = this.grid.index(goal.x, goal.y);

    const h0 = computeHeuristic(start, goal, this.config.heuristic);
    this.gCosts[this.startIdx] = 0;
    this.hCosts[this.startIdx] = h0;
    this.openFlags[this.startIdx] = 1;
    this.openCount = 1;

    const f0 = this.config.weight * h0;
    this.heap.push({ index: this.startIdx, g: 0, h: h0, f: f0 });

    this.status = 'idle';
    this.narration = {
      kind: 'init',
      stepNumber: 0,
      current: { cell: start, g: 0, h: h0, f: f0 },
      updatedNeighbors: [],
      pathLengthCells: 0,
    };
    this.cachedMetrics = this.buildMetrics();
  }

  step(): PlannerSnapshot {
    if (this.status === 'found' || this.status === 'no_path') {
      return this.getSnapshot();
    }

    const t0 = performance.now();
    this.status = 'running';
    this.relaxedNeighbors = [];

    // Lazy deletion: skip stale heap entries belonging to already-closed cells or outdated g-costs
    let entry: HeapEntry | undefined;
    while (!this.heap.isEmpty()) {
      const candidate = this.heap.pop() as HeapEntry;
      if (this.closedFlags[candidate.index] === 1) {
        continue;
      }
      if (candidate.g > this.gCosts[candidate.index] + 1e-12) {
        continue;
      }
      entry = candidate;
      break;
    }

    if (!entry) {
      this.status = 'no_path';
      this.current = null;
      this.stepCount++;
      this.narration = {
        kind: 'no_path',
        stepNumber: this.stepCount,
        current: null,
        updatedNeighbors: [],
        pathLengthCells: 0,
      };
      this.elapsedMs += performance.now() - t0;
      this.cachedMetrics = this.buildMetrics();
      return this.getSnapshot();
    }

    const currIdx = entry.index;
    if (this.openFlags[currIdx] === 1) {
      this.openFlags[currIdx] = 0;
      this.openCount--;
    }
    this.closedFlags[currIdx] = 1;
    this.closedCount++;
    this.stepCount++;

    const currCell = this.grid.coords(currIdx);
    this.current = currCell;

    const currentInfo: ExpandedNodeInfo = {
      cell: currCell,
      g: entry.g,
      h: entry.h,
      f: entry.f,
    };

    if (currIdx === this.goalIdx) {
      this.path = this.reconstructPath(currIdx);
      this.pathSet = new Set(this.path.map((c) => this.grid.index(c.x, c.y)));
      this.status = 'found';
      this.narration = {
        kind: 'found',
        stepNumber: this.stepCount,
        current: currentInfo,
        updatedNeighbors: [],
        pathLengthCells: this.path.length,
      };
      this.elapsedMs += performance.now() - t0;
      this.cachedMetrics = this.buildMetrics();
      return this.getSnapshot();
    }

    const dirs = this.config.connectivity === 4 ? DIRS_4 : DIRS_8;
    const goal = this.grid.goal;
    const updatedNeighbors: NeighborUpdate[] = [];

    for (const [dx, dy, moveCost] of dirs) {
      const nx = currCell.x + dx;
      const ny = currCell.y + dy;
      if (!this.grid.inBounds(nx, ny) || this.grid.isBlocked(nx, ny)) {
        continue;
      }

      if (!this.config.allowCornerCutting && dx !== 0 && dy !== 0) {
        if (this.grid.isBlocked(currCell.x + dx, currCell.y) || this.grid.isBlocked(currCell.x, currCell.y + dy)) {
          continue;
        }
      }

      const nIdx = this.grid.index(nx, ny);
      if (this.closedFlags[nIdx] === 1) {
        continue;
      }

      const tentativeG = entry.g + moveCost;
      const prevG = this.gCosts[nIdx];
      if (tentativeG + 1e-12 < prevG) {
        const improved = Number.isFinite(prevG);
        const h = Number.isNaN(this.hCosts[nIdx])
          ? computeHeuristic({ x: nx, y: ny }, goal, this.config.heuristic)
          : this.hCosts[nIdx];
        const f = tentativeG + this.config.weight * h;

        this.gCosts[nIdx] = tentativeG;
        this.hCosts[nIdx] = h;
        this.parents[nIdx] = currIdx;
        if (tentativeG > this.maxG) {
          this.maxG = tentativeG;
        }

        if (this.openFlags[nIdx] === 0) {
          this.openFlags[nIdx] = 1;
          this.openCount++;
        }

        this.heap.push({ index: nIdx, g: tentativeG, h, f });

        const neighborCell: GridCell = { x: nx, y: ny };
        this.relaxedNeighbors.push(neighborCell);
        updatedNeighbors.push({
          cell: neighborCell,
          g: tentativeG,
          h,
          f,
          improved,
        });
      }
    }

    this.narration = {
      kind: 'expand',
      stepNumber: this.stepCount,
      current: currentInfo,
      updatedNeighbors,
      pathLengthCells: 0,
    };
    this.elapsedMs += performance.now() - t0;
    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  solve(maxSteps = 200_000): PlannerSnapshot {
    let iterations = 0;
    while (this.status !== 'found' && this.status !== 'no_path' && iterations < maxSteps) {
      this.step();
      iterations++;
    }
    return this.getSnapshot();
  }

  getSnapshot(): PlannerSnapshot {
    const openSet: GridCell[] = [];
    const closedSet: GridCell[] = [];

    for (let i = 0; i < this.grid.cellCount; i++) {
      if (this.openFlags[i] === 1) {
        openSet.push(this.grid.coords(i));
      } else if (this.closedFlags[i] === 1) {
        closedSet.push(this.grid.coords(i));
      }
    }

    return {
      plannerId: this.id as 'astar',
      status: this.status,
      gridWidth: this.grid.width,
      gridHeight: this.grid.height,
      current: this.current ? { ...this.current } : null,
      openSet,
      closedSet,
      relaxedNeighbors: this.relaxedNeighbors.map((c) => ({ ...c })),
      path: this.path.map((c) => ({ ...c })),
      parents: this.parents,
      gCosts: this.gCosts,
      maxG: this.maxG,
      metrics: { ...this.cachedMetrics },
      narration: {
        ...this.narration,
        current: this.narration.current
          ? {
              ...this.narration.current,
              cell: { ...this.narration.current.cell },
            }
          : null,
        updatedNeighbors: this.narration.updatedNeighbors.map((u) => ({
          ...u,
          cell: { ...u.cell },
        })),
      },
    };
  }

  inspectCell(x: number, y: number): GridCellInspection | null {
    if (!this.grid || !this.grid.inBounds(x, y)) {
      return null;
    }

    const idx = this.grid.index(x, y);
    let state: CellSearchState = 'unvisited';
    if (this.grid.isStart(x, y)) {
      state = 'start';
    } else if (this.grid.isGoal(x, y)) {
      state = 'goal';
    } else if (this.grid.isBlocked(x, y)) {
      state = 'obstacle';
    } else if (this.pathSet.has(idx)) {
      state = 'path';
    } else if (this.closedFlags[idx] === 1) {
      state = 'closed';
    } else if (this.openFlags[idx] === 1) {
      state = 'open';
    }

    const rawG = this.gCosts[idx];
    const hasG = Number.isFinite(rawG);
    const hVal = computeHeuristic({ x, y }, this.grid.goal, this.config.heuristic);
    const fVal = hasG ? rawG + this.config.weight * hVal : null;
    const parentIdx = this.parents[idx];
    const parent = parentIdx >= 0 ? this.grid.coords(parentIdx) : null;

    return {
      x,
      y,
      state,
      g: hasG ? rawG : null,
      h: state === 'obstacle' ? null : hVal,
      f: fVal,
      parent,
    };
  }

  private reconstructPath(goalIdx: number): GridCell[] {
    const result: GridCell[] = [];
    let cursor = goalIdx;
    let safety = this.grid.cellCount + 1;
    while (cursor >= 0 && safety > 0) {
      result.push(this.grid.coords(cursor));
      if (cursor === this.startIdx) {
        break;
      }
      cursor = this.parents[cursor];
      safety--;
    }
    result.reverse();
    return result;
  }

  private buildMetrics(): PlannerMetrics {
    const hasPath = this.path.length > 0;
    const smoothness = hasPath
      ? computeAngularSmoothness(this.path)
      : { totalAngleRad: 0, totalAngleDeg: 0, turnCount: 0 };
    const validation = hasPath
      ? validateGridPath(this.grid, this.path, this.config.allowCornerCutting)
      : { valid: false };

    return {
      elapsedMs: this.elapsedMs,
      nodesExpanded: this.closedCount,
      openSetSize: this.openCount,
      pathLength: hasPath ? computePathLength(this.path, this.grid.cellSizeMeters) : 0,
      smoothnessRad: smoothness.totalAngleRad,
      smoothnessDeg: smoothness.totalAngleDeg,
      turnCount: smoothness.turnCount,
      minClearance: hasPath ? computeMinClearance(this.grid, this.path) : Infinity,
      collisionFree: hasPath ? validation.valid : false,
    };
  }
}
