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
  DStarReplanStats,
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
import { AStarPlanner, computeHeuristic } from './astar';
import type { PathPlanner } from './planner';

export interface DStarLiteConfig {
  heuristic: HeuristicType;
  connectivity: Connectivity;
  allowCornerCutting: boolean;
}

export const DEFAULT_DSTAR_LITE_CONFIG: DStarLiteConfig = {
  heuristic: 'octile',
  connectivity: 8,
  allowCornerCutting: false,
};

interface HeapEntry {
  index: number;
  k1: number;
  k2: number;
  version: number;
}

const SQRT2 = Math.SQRT2;
const EPS = 1e-9;
/**
 * Fixed-point scale for priority queue keys (k1, k2).
 * Using integer ticks guarantees that MinHeap ordering and termination checks
 * share the exact same strict weak order without EPS-vs-exact comparison bugs.
 */
const KEY_SCALE = 1e9;

const DIRS_4: ReadonlyArray<readonly [number, number, number]> = [
  [1, 0, 1],
  [-1, 0, 1],
  [0, 1, 1],
  [0, -1, 1],
];

const DIRS_8: ReadonlyArray<readonly [number, number, number]> = [
  ...DIRS_4,
  [1, 1, SQRT2],
  [1, -1, SQRT2],
  [-1, 1, SQRT2],
  [-1, -1, SQRT2],
];

const NEIGHBORS_8_OFFSETS: ReadonlyArray<readonly [number, number]> = [
  [0, 0],
  [1, 0],
  [-1, 0],
  [0, 1],
  [0, -1],
  [1, 1],
  [1, -1],
  [-1, 1],
  [-1, -1],
];

function toKeyTick(value: number): number {
  return Number.isFinite(value) ? Math.round(value * KEY_SCALE) : Infinity;
}

function keyLessThan(k1a: number, k2a: number, k1b: number, k2b: number): boolean {
  if (k1a !== k1b) {
    return k1a < k1b;
  }
  return k2a < k2b;
}

function approxEqual(a: number, b: number): boolean {
  if (a === b) {
    return true;
  }
  if (!Number.isFinite(a) || !Number.isFinite(b)) {
    return false;
  }
  return Math.abs(a - b) <= EPS;
}

/**
 * Optimized D* Lite incremental dynamic path planner (Koenig & Likhachev, 2002).
 * Searches backward from the goal toward the robot's current cell (`robotCell`) so
 * dynamic obstacle changes only repair the affected region of the search graph.
 */
export class DStarLitePlanner implements PathPlanner<DStarLiteConfig> {
  readonly id = 'dstar_lite';

  private grid!: OccupancyGrid;
  private config: DStarLiteConfig = { ...DEFAULT_DSTAR_LITE_CONFIG };
  private heap: MinHeap<HeapEntry>;

  private g!: Float64Array;
  private rhs!: Float64Array;
  private parents!: Int32Array;
  private inOpen!: Uint8Array;
  private openVersion!: Uint32Array;
  private closedFlags!: Uint8Array;
  private openCount = 0;

  private sStartIdx = -1;
  private sLastIdx = -1;
  private goalIdx = -1;
  private robotCell: GridCell = { x: 0, y: 0 };
  private km = 0;

  private status: PlannerStatus = 'idle';
  private maxG = 0;
  private current: GridCell | null = null;
  private relaxedNeighbors: GridCell[] = [];
  private recalculatedCells: GridCell[] = [];
  private path: GridCell[] = [];
  private pathSet = new Set<number>();

  private elapsedMs = 0;
  private stepCount = 0;
  private expandedCount = 0;

  private dstarStats: DStarReplanStats = {
    replanCount: 0,
    lastReplanMs: 0,
    lastReplanNodes: 0,
    lastAStarBaselineNodes: 0,
    totalReplanNodes: 0,
  };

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
      if (a.k1 !== b.k1) {
        return a.k1 - b.k1;
      }
      if (a.k2 !== b.k2) {
        return a.k2 - b.k2;
      }
      return a.index - b.index;
    });
  }

  init(grid: OccupancyGrid, config: DStarLiteConfig): void {
    this.grid = grid.clone();
    this.config = { ...config };

    const count = this.grid.cellCount;
    this.g = new Float64Array(count).fill(Infinity);
    this.rhs = new Float64Array(count).fill(Infinity);
    this.parents = new Int32Array(count).fill(-1);
    this.inOpen = new Uint8Array(count);
    this.openVersion = new Uint32Array(count);
    this.closedFlags = new Uint8Array(count);
    this.heap.clear();
    this.openCount = 0;

    const start = this.grid.start;
    const goal = this.grid.goal;
    this.robotCell = { ...start };
    this.sStartIdx = this.grid.index(start.x, start.y);
    this.sLastIdx = this.sStartIdx;
    this.goalIdx = this.grid.index(goal.x, goal.y);
    this.km = 0;

    this.maxG = 0;
    this.current = null;
    this.relaxedNeighbors = [];
    this.recalculatedCells = [];
    this.path = [];
    this.pathSet.clear();
    this.elapsedMs = 0;
    this.stepCount = 0;
    this.expandedCount = 0;
    this.dstarStats = {
      replanCount: 0,
      lastReplanMs: 0,
      lastReplanNodes: 0,
      lastAStarBaselineNodes: 0,
      totalReplanNodes: 0,
    };

    this.rhs[this.goalIdx] = 0;
    const [k1, k2] = this.calculateKey(this.goalIdx);
    this.insertOrUpdateOpen(this.goalIdx, k1, k2);
    const h0 = computeHeuristic(this.robotCell, goal, this.config.heuristic);

    this.status = 'idle';
    this.narration = {
      kind: 'init',
      stepNumber: 0,
      current: { cell: { ...goal }, g: Infinity, h: h0, f: h0 },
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

    const expanded = this.expandUntilNextVertex(false);

    if (!expanded) {
      this.finalizeSearchState();
    } else {
      this.stepCount++;
      this.current = expanded.cell;

      if (this.isSearchComplete()) {
        this.finalizeSearchState();
      } else {
        this.narration = {
          kind: 'expand',
          stepNumber: this.stepCount,
          current: expanded.info,
          updatedNeighbors: expanded.updatedNeighbors,
          pathLengthCells: 0,
        };
      }
    }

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

  /**
   * Moves the robot 1 cell forward along the current shortest path without
   * recomputing the entire search graph. Accumulates the heuristic modifier `km`.
   */
  advanceRobot(): PlannerSnapshot {
    if (this.status !== 'found' || this.path.length < 2) {
      return this.getSnapshot();
    }

    const next = this.path[1];
    if (!this.isTransitionAllowed(this.robotCell.x, this.robotCell.y, next.x, next.y)) {
      return this.getSnapshot();
    }

    // Per Koenig & Likhachev (2002), km is updated lazily in applyObstacleChange
    // when edge costs actually change, keeping priority keys as tight as possible.
    this.robotCell = { x: next.x, y: next.y };
    this.sStartIdx = this.grid.index(next.x, next.y);
    this.current = { ...this.robotCell };

    this.path = this.path.slice(1);
    this.pathSet = new Set(this.path.map((c) => this.grid.index(c.x, c.y)));

    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  /**
   * Applies a dynamic obstacle update at (x, y) and incrementally repairs
   * the shortest path from `robotCell` to `goal` using D* Lite.
   */
  applyObstacleChange(x: number, y: number, blocked: boolean): PlannerSnapshot {
    if (!this.grid.inBounds(x, y)) {
      return this.getSnapshot();
    }
    if (blocked && ((x === this.robotCell.x && y === this.robotCell.y) || this.grid.isGoal(x, y))) {
      return this.getSnapshot();
    }
    if (!this.grid.setBlocked(x, y, blocked)) {
      return this.getSnapshot();
    }

    const t0 = performance.now();
    this.relaxedNeighbors = [];
    this.recalculatedCells = [];
    const recalculatedSet = new Set<number>();

    if (this.sLastIdx !== this.sStartIdx) {
      const sLast = this.grid.coords(this.sLastIdx);
      this.km += computeHeuristic(sLast, this.robotCell, this.config.heuristic);
      this.sLastIdx = this.sStartIdx;
    }

    const changedIdx = this.grid.index(x, y);
    if (blocked) {
      this.g[changedIdx] = Infinity;
      this.rhs[changedIdx] = Infinity;
      this.parents[changedIdx] = -1;
      this.closedFlags[changedIdx] = 0;
      this.removeFromOpen(changedIdx);
    }

    // Refresh the changed cell and all 8 surrounding cells so both direct
    // edges and diagonal corner-cutting transitions are completely updated.
    for (const [dx, dy] of NEIGHBORS_8_OFFSETS) {
      const nx = x + dx;
      const ny = y + dy;
      if (!this.grid.inBounds(nx, ny)) {
        continue;
      }
      const nIdx = this.grid.index(nx, ny);
      if (this.grid.isBlocked(nx, ny)) {
        this.g[nIdx] = Infinity;
        this.rhs[nIdx] = Infinity;
        this.parents[nIdx] = -1;
        this.closedFlags[nIdx] = 0;
        this.removeFromOpen(nIdx);
        continue;
      }
      if (nIdx !== this.goalIdx) {
        const { minRhs, bestSucc } = this.computeMinRhs(nIdx);
        this.rhs[nIdx] = minRhs;
        this.parents[nIdx] = bestSucc;
      }
      this.updateVertex(nIdx);
    }

    let replanNodes = 0;
    const maxReplanSteps = 200_000;
    while (!this.isSearchComplete() && replanNodes < maxReplanSteps) {
      const expanded = this.expandUntilNextVertex(true);
      if (!expanded) {
        break;
      }
      replanNodes++;
      this.stepCount++;
      this.current = expanded.cell;
      if (!recalculatedSet.has(expanded.index)) {
        recalculatedSet.add(expanded.index);
        this.recalculatedCells.push(expanded.cell);
      }
    }

    if (Number.isFinite(this.g[this.sStartIdx])) {
      this.path = this.extractPath();
      this.pathSet = new Set(this.path.map((c) => this.grid.index(c.x, c.y)));
      this.status = this.path.length > 0 ? 'found' : 'no_path';
    } else {
      this.path = [];
      this.pathSet.clear();
      this.status = 'no_path';
    }

    const replanMs = performance.now() - t0;
    this.elapsedMs += replanMs;

    // Run a reference optimal A* from robotCell to goal solely to report baseline node count.
    const baselineGrid = this.grid.clone();
    baselineGrid.setStart(this.robotCell.x, this.robotCell.y);
    const baselinePlanner = new AStarPlanner();
    baselinePlanner.init(baselineGrid, {
      heuristic: this.config.heuristic,
      connectivity: this.config.connectivity,
      weight: 1.0,
      allowCornerCutting: this.config.allowCornerCutting,
    });
    const baselineSnap = baselinePlanner.solve();
    const baselineAStarNodes = baselineSnap.metrics.nodesExpanded;

    this.dstarStats = {
      replanCount: this.dstarStats.replanCount + 1,
      lastReplanMs: replanMs,
      lastReplanNodes: replanNodes,
      lastAStarBaselineNodes: baselineAStarNodes,
      totalReplanNodes: this.dstarStats.totalReplanNodes + replanNodes,
    };

    const currentInfo = this.current
      ? this.makeNodeInfo(this.grid.index(this.current.x, this.current.y))
      : null;

    this.narration = {
      kind: 'dstar_replan',
      stepNumber: this.stepCount,
      current: currentInfo,
      updatedNeighbors: [],
      pathLengthCells: this.path.length,
      replanNodes,
      baselineAStarNodes,
    };

    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  getGrid(): OccupancyGrid {
    return this.grid.clone();
  }

  getSnapshot(): PlannerSnapshot {
    const openSet: GridCell[] = [];
    const closedSet: GridCell[] = [];

    for (let i = 0; i < this.grid.cellCount; i++) {
      if (this.inOpen[i] === 1) {
        openSet.push(this.grid.coords(i));
      } else if (this.closedFlags[i] === 1) {
        closedSet.push(this.grid.coords(i));
      }
    }

    return {
      plannerId: this.id,
      status: this.status,
      gridWidth: this.grid.width,
      gridHeight: this.grid.height,
      current: this.current ? { ...this.current } : null,
      openSet,
      closedSet,
      relaxedNeighbors: this.relaxedNeighbors.map((c) => ({ ...c })),
      path: this.path.map((c) => ({ ...c })),
      robotCell: { ...this.robotCell },
      recalculatedCells: this.recalculatedCells.map((c) => ({ ...c })),
      dstarStats: { ...this.dstarStats },
      parents: this.parents,
      gCosts: this.g,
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
    if (this.grid.isGoal(x, y)) {
      state = 'goal';
    } else if (x === this.robotCell.x && y === this.robotCell.y) {
      state = 'start';
    } else if (this.grid.isBlocked(x, y)) {
      state = 'obstacle';
    } else if (this.pathSet.has(idx)) {
      state = 'path';
    } else if (this.closedFlags[idx] === 1) {
      state = 'closed';
    } else if (this.inOpen[idx] === 1) {
      state = 'open';
    }

    const rawG = this.g[idx];
    const hasG = Number.isFinite(rawG);
    const hVal = computeHeuristic(this.robotCell, { x, y }, this.config.heuristic);
    const fVal = hasG ? rawG + hVal : null;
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

  private calculateKey(idx: number): [number, number] {
    const m = Math.min(this.g[idx], this.rhs[idx]);
    const cell = this.grid.coords(idx);
    const h = computeHeuristic(this.robotCell, cell, this.config.heuristic);
    return [toKeyTick(m + h + this.km), toKeyTick(m)];
  }

  private isConsistent(idx: number): boolean {
    return approxEqual(this.g[idx], this.rhs[idx]);
  }

  private insertOrUpdateOpen(idx: number, k1: number, k2: number): void {
    if (this.inOpen[idx] === 0) {
      this.inOpen[idx] = 1;
      this.openCount++;
    }
    this.openVersion[idx]++;
    this.heap.push({ index: idx, k1, k2, version: this.openVersion[idx] });
  }

  private removeFromOpen(idx: number): void {
    if (this.inOpen[idx] === 1) {
      this.inOpen[idx] = 0;
      this.openCount--;
      this.openVersion[idx]++;
    }
  }

  private peekValidTop(): HeapEntry | undefined {
    while (!this.heap.isEmpty()) {
      const top = this.heap.peek() as HeapEntry;
      if (this.inOpen[top.index] === 0 || top.version !== this.openVersion[top.index]) {
        this.heap.pop();
        continue;
      }
      return top;
    }
    return undefined;
  }

  private isSearchComplete(): boolean {
    const top = this.peekValidTop();
    if (!top) {
      return true;
    }
    const [startK1, startK2] = this.calculateKey(this.sStartIdx);
    // Allow 2 fixed-point ticks (2e-9) slack on k1 when checking termination so
    // an equal-k1 underconsistent vertex never gets missed on a rounding boundary.
    return !keyLessThan(top.k1, top.k2, startK1 + 2, startK2) && this.isConsistent(this.sStartIdx);
  }

  private updateVertex(idx: number): void {
    const cell = this.grid.coords(idx);
    if (this.grid.isBlocked(cell.x, cell.y)) {
      this.g[idx] = Infinity;
      this.rhs[idx] = Infinity;
      this.parents[idx] = -1;
      this.closedFlags[idx] = 0;
      this.removeFromOpen(idx);
      return;
    }

    if (!this.isConsistent(idx)) {
      const [k1, k2] = this.calculateKey(idx);
      this.insertOrUpdateOpen(idx, k1, k2);
    } else {
      this.removeFromOpen(idx);
    }
  }

  private computeMinRhs(idx: number): { minRhs: number; bestSucc: number } {
    if (idx === this.goalIdx) {
      return { minRhs: 0, bestSucc: -1 };
    }
    const cell = this.grid.coords(idx);
    if (this.grid.isBlocked(cell.x, cell.y)) {
      return { minRhs: Infinity, bestSucc: -1 };
    }

    const dirs = this.config.connectivity === 4 ? DIRS_4 : DIRS_8;
    let minRhs = Infinity;
    let bestSucc = -1;

    for (const [dx, dy, moveCost] of dirs) {
      const nx = cell.x + dx;
      const ny = cell.y + dy;
      if (!this.isTransitionAllowed(cell.x, cell.y, nx, ny)) {
        continue;
      }
      const nIdx = this.grid.index(nx, ny);
      const cost = moveCost + this.g[nIdx];
      if (cost < minRhs - EPS) {
        minRhs = cost;
        bestSucc = nIdx;
      }
    }

    return { minRhs, bestSucc };
  }

  private expandUntilNextVertex(
    isReplan: boolean,
  ): { index: number; cell: GridCell; info: ExpandedNodeInfo; updatedNeighbors: NeighborUpdate[] } | null {
    const dirs = this.config.connectivity === 4 ? DIRS_4 : DIRS_8;

    while (!this.isSearchComplete()) {
      const top = this.peekValidTop();
      if (!top) {
        return null;
      }

      const u = top.index;
      const kOld1 = top.k1;
      const kOld2 = top.k2;
      const [kNew1, kNew2] = this.calculateKey(u);

      if (keyLessThan(kOld1, kOld2, kNew1, kNew2)) {
        // Lazy key update after robot movement shifted km
        this.insertOrUpdateOpen(u, kNew1, kNew2);
        continue;
      }

      if (this.isConsistent(u)) {
        this.removeFromOpen(u);
        continue;
      }

      const uCell = this.grid.coords(u);
      const updatedNeighbors: NeighborUpdate[] = [];
      this.expandedCount++;

      if (this.g[u] > this.rhs[u]) {
        // Overconsistent: settle g[u] = rhs[u] and propagate improvement to predecessors
        this.g[u] = this.rhs[u];
        if (Number.isFinite(this.g[u]) && this.g[u] > this.maxG) {
          this.maxG = this.g[u];
        }
        this.removeFromOpen(u);
        this.closedFlags[u] = 1;

        for (const [dx, dy, moveCost] of dirs) {
          const sx = uCell.x + dx;
          const sy = uCell.y + dy;
          if (!this.isTransitionAllowed(uCell.x, uCell.y, sx, sy)) {
            continue;
          }
          const s = this.grid.index(sx, sy);
          let improved = false;
          let changed = false;
          if (s !== this.goalIdx) {
            const candidate = moveCost + this.g[u];
            if (candidate + EPS < this.rhs[s]) {
              improved = Number.isFinite(this.rhs[s]);
              this.rhs[s] = candidate;
              this.parents[s] = u;
              changed = true;
            }
          }
          this.updateVertex(s);
          if (changed && !isReplan) {
            const neighborCell: GridCell = { x: sx, y: sy };
            this.relaxedNeighbors.push(neighborCell);
            const h = computeHeuristic(this.robotCell, neighborCell, this.config.heuristic);
            updatedNeighbors.push({
              cell: neighborCell,
              g: this.rhs[s],
              h,
              f: this.rhs[s] + h,
              improved,
            });
          } else if (changed && isReplan) {
            this.relaxedNeighbors.push({ x: sx, y: sy });
          }
        }
      } else {
        // Underconsistent: invalidate g[u] = Infinity and refresh u plus affected predecessors
        const gOld = this.g[u];
        this.g[u] = Infinity;
        this.closedFlags[u] = 0;

        if (u !== this.goalIdx) {
          const { minRhs, bestSucc } = this.computeMinRhs(u);
          this.rhs[u] = minRhs;
          this.parents[u] = bestSucc;
        }
        this.updateVertex(u);

        for (const [dx, dy, moveCost] of dirs) {
          const sx = uCell.x + dx;
          const sy = uCell.y + dy;
          if (!this.isTransitionAllowed(uCell.x, uCell.y, sx, sy)) {
            continue;
          }
          const s = this.grid.index(sx, sy);
          let changed = false;
          if (
            s !== this.goalIdx &&
            (this.parents[s] === u || !Number.isFinite(gOld) || approxEqual(this.rhs[s], moveCost + gOld))
          ) {
            const prevRhs = this.rhs[s];
            const { minRhs, bestSucc } = this.computeMinRhs(s);
            this.rhs[s] = minRhs;
            this.parents[s] = bestSucc;
            changed = !approxEqual(prevRhs, minRhs);
          }
          this.updateVertex(s);
          if (changed) {
            const neighborCell: GridCell = { x: sx, y: sy };
            this.relaxedNeighbors.push(neighborCell);
            if (!isReplan) {
              const h = computeHeuristic(this.robotCell, neighborCell, this.config.heuristic);
              updatedNeighbors.push({
                cell: neighborCell,
                g: this.rhs[s],
                h,
                f: Number.isFinite(this.rhs[s]) ? this.rhs[s] + h : Infinity,
                improved: false,
              });
            }
          }
        }
      }

      return {
        index: u,
        cell: uCell,
        info: this.makeNodeInfo(u),
        updatedNeighbors,
      };
    }

    return null;
  }

  private finalizeSearchState(): void {
    if (Number.isFinite(this.g[this.sStartIdx])) {
      this.path = this.extractPath();
      this.pathSet = new Set(this.path.map((c) => this.grid.index(c.x, c.y)));
      if (this.path.length > 0) {
        this.status = 'found';
        this.narration = {
          kind: 'found',
          stepNumber: this.stepCount,
          current: this.makeNodeInfo(this.sStartIdx),
          updatedNeighbors: [],
          pathLengthCells: this.path.length,
        };
        return;
      }
    }

    this.path = [];
    this.pathSet.clear();
    this.status = 'no_path';
    this.narration = {
      kind: 'no_path',
      stepNumber: this.stepCount,
      current: null,
      updatedNeighbors: [],
      pathLengthCells: 0,
    };
  }

  private extractPath(): GridCell[] {
    if (!Number.isFinite(this.g[this.sStartIdx])) {
      return [];
    }

    const dirs = this.config.connectivity === 4 ? DIRS_4 : DIRS_8;
    const result: GridCell[] = [];
    const visited = new Uint8Array(this.grid.cellCount);

    let currIdx = this.sStartIdx;
    visited[currIdx] = 1;
    result.push(this.grid.coords(currIdx));

    while (currIdx !== this.goalIdx && result.length <= this.grid.cellCount) {
      const currCell = this.grid.coords(currIdx);
      let bestIdx = -1;
      let bestScore = Infinity;
      let bestG = Infinity;

      for (const [dx, dy, moveCost] of dirs) {
        const nx = currCell.x + dx;
        const ny = currCell.y + dy;
        if (!this.isTransitionAllowed(currCell.x, currCell.y, nx, ny)) {
          continue;
        }
        const nIdx = this.grid.index(nx, ny);
        if (visited[nIdx] === 1) {
          continue;
        }
        const nG = this.g[nIdx];
        if (!Number.isFinite(nG)) {
          continue;
        }
        const score = moveCost + nG;
        if (score < bestScore - EPS || (approxEqual(score, bestScore) && nG < bestG - EPS)) {
          bestScore = score;
          bestG = nG;
          bestIdx = nIdx;
        }
      }

      if (bestIdx < 0) {
        return [];
      }

      this.parents[currIdx] = bestIdx;
      visited[bestIdx] = 1;
      currIdx = bestIdx;
      result.push(this.grid.coords(currIdx));
    }

    return currIdx === this.goalIdx ? result : [];
  }

  private isTransitionAllowed(ax: number, ay: number, bx: number, by: number): boolean {
    if (!this.grid.inBounds(ax, ay) || !this.grid.inBounds(bx, by)) {
      return false;
    }
    if (this.grid.isBlocked(ax, ay) || this.grid.isBlocked(bx, by)) {
      return false;
    }
    const dx = bx - ax;
    const dy = by - ay;
    if (Math.abs(dx) > 1 || Math.abs(dy) > 1 || (dx === 0 && dy === 0)) {
      return false;
    }
    if (this.config.connectivity === 4 && dx !== 0 && dy !== 0) {
      return false;
    }
    if (!this.config.allowCornerCutting && dx !== 0 && dy !== 0) {
      if (this.grid.isBlocked(ax + dx, ay) || this.grid.isBlocked(ax, ay + dy)) {
        return false;
      }
    }
    return true;
  }

  private makeNodeInfo(idx: number): ExpandedNodeInfo {
    const cell = this.grid.coords(idx);
    const gVal = this.g[idx];
    const hVal = computeHeuristic(this.robotCell, cell, this.config.heuristic);
    return {
      cell,
      g: gVal,
      h: hVal,
      f: Number.isFinite(gVal) ? gVal + hVal : Infinity,
    };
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
      replanMs: this.dstarStats.lastReplanMs,
      nodesExpanded: this.expandedCount,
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
