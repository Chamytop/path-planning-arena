import { isSegmentCollisionFree } from '../environment/collision';
import type { OccupancyGrid } from '../environment/occupancyGrid';
import {
  computeContinuousMinClearance,
  computeContinuousPathLength,
  computeContinuousSmoothness,
} from '../metrics/pathMetrics';
import { SeededRandom } from '../structures/prng';
import type {
  CellSearchState,
  ExpandedNodeInfo,
  GridCell,
  GridCellInspection,
  PlannerMetrics,
  PlannerSnapshot,
  PlannerStatus,
  RewiredEdge,
  StepNarration,
  TreeEdge,
  Vec2,
} from '../types';
import type { PathPlanner } from './planner';

export interface RRTStarConfig {
  stepSize: number;
  rewireRadius: number;
  goalBias: number;
  maxIterations: number;
  goalTolerance: number;
  seed: number;
}

export const DEFAULT_RRT_STAR_CONFIG: RRTStarConfig = {
  stepSize: 2.0,
  rewireRadius: 4.5,
  goalBias: 0.12,
  maxIterations: 1500,
  goalTolerance: 1.5,
  seed: 42,
};

interface RRTNode {
  id: number;
  x: number;
  y: number;
  parent: number;
  cost: number;
  children: number[];
}

const COLLISION_CHECK_STEP = 0.1;
const MIN_EPS = 1e-9;
const COST_EPS = 1e-9;

function dist(a: Vec2, b: Vec2): number {
  return Math.hypot(b.x - a.x, b.y - a.y);
}

function distSq(a: Vec2, b: Vec2): number {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  return dx * dx + dy * dy;
}

/**
 * Continuous sampling-based RRT* path planner operating in cell-center coordinates.
 * Integer grid cell (cx, cy) has its center at (cx, cy) and occupies [cx - 0.5, cx + 0.5] x [cy - 0.5, cy + 0.5].
 */
export class RRTStarPlanner implements PathPlanner<RRTStarConfig> {
  readonly id = 'rrt_star';

  private grid!: OccupancyGrid;
  private config: RRTStarConfig = { ...DEFAULT_RRT_STAR_CONFIG };
  private rng = new SeededRandom(DEFAULT_RRT_STAR_CONFIG.seed);

  private nodes: RRTNode[] = [];
  private goalCandidates: number[] = [];
  private bestGoalParentId = -1;
  private bestSolutionCost = Infinity;
  private firstSolutionCost: number | null = null;
  private lastPathCost = Infinity;
  private lastPathParentId = -1;

  private parents!: Int32Array;
  private gCosts!: Float64Array;
  private maxG = 0;

  private status: PlannerStatus = 'idle';
  private iterations = 0;
  private elapsedMs = 0;
  private current: GridCell | null = null;
  private samplePoint: Vec2 | null = null;
  private rewiredEdges: RewiredEdge[] = [];
  private continuousPath: Vec2[] = [];
  private path: GridCell[] = [];
  private pathCellSet = new Set<number>();

  private sampleMinX = -0.45;
  private sampleMaxX = 0;
  private sampleMinY = -0.45;
  private sampleMaxY = 0;

  private narration: StepNarration = {
    kind: 'init',
    stepNumber: 0,
    current: null,
    updatedNeighbors: [],
    pathLengthCells: 0,
  };
  private cachedMetrics!: PlannerMetrics;

  init(grid: OccupancyGrid, config: RRTStarConfig): void {
    this.grid = grid.clone();
    this.config = {
      stepSize: Math.max(0.1, config.stepSize),
      rewireRadius: Math.max(0, config.rewireRadius),
      goalBias: Math.max(0, Math.min(1, config.goalBias)),
      maxIterations: Math.max(1, Math.floor(config.maxIterations)),
      goalTolerance: Math.max(0, config.goalTolerance),
      seed: Math.floor(config.seed),
    };
    this.rng = new SeededRandom(this.config.seed);

    this.sampleMinX = -0.45;
    this.sampleMaxX = this.grid.width - 0.55;
    this.sampleMinY = -0.45;
    this.sampleMaxY = this.grid.height - 0.55;

    const count = this.grid.cellCount;
    this.parents = new Int32Array(count).fill(-1);
    this.gCosts = new Float64Array(count).fill(Infinity);
    this.maxG = 0;

    const start = this.grid.start;
    const goal = this.grid.goal;

    const root: RRTNode = {
      id: 0,
      x: start.x,
      y: start.y,
      parent: -1,
      cost: 0,
      children: [],
    };
    this.nodes = [root];
    this.goalCandidates = [];
    this.bestGoalParentId = -1;
    this.bestSolutionCost = Infinity;
    this.firstSolutionCost = null;
    this.lastPathCost = Infinity;
    this.lastPathParentId = -1;

    const startIdx = this.grid.index(start.x, start.y);
    this.gCosts[startIdx] = 0;

    this.status = 'idle';
    this.iterations = 0;
    this.elapsedMs = 0;
    this.current = null;
    this.samplePoint = null;
    this.rewiredEdges = [];
    this.continuousPath = [];
    this.path = [];
    this.pathCellSet.clear();

    const h0 = dist(start, goal);
    this.narration = {
      kind: 'init',
      stepNumber: 0,
      current: { cell: { ...start }, g: 0, h: h0, f: h0 },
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
    this.iterations++;
    this.rewiredEdges = [];
    this.current = null;

    const goal = this.grid.goal;
    const sample = this.sample();
    this.samplePoint = sample;

    const nearest = this.findNearest(sample);
    const steered = this.steer(nearest, sample, this.config.stepSize);

    let currentInfo: ExpandedNodeInfo | null = null;
    let addedNewNode = false;

    if (
      steered &&
      this.inContinuousBounds(steered) &&
      dist(nearest, steered) > MIN_EPS &&
      isSegmentCollisionFree(this.grid, nearest, steered, COLLISION_CHECK_STEP)
    ) {
      // 1. Collect neighbors within rewireRadius
      const neighborIds = this.findNeighbors(steered, this.config.rewireRadius);

      // 2. Choose lowest-cost collision-free parent among nearest and neighbors
      let bestParentId = nearest.id;
      let bestCost = nearest.cost + dist(nearest, steered);

      for (const nId of neighborIds) {
        if (nId === nearest.id) {
          continue;
        }
        const candidate = this.nodes[nId];
        const candidateCost = candidate.cost + dist(candidate, steered);
        if (
          candidateCost + COST_EPS < bestCost &&
          isSegmentCollisionFree(this.grid, candidate, steered, COLLISION_CHECK_STEP)
        ) {
          bestParentId = nId;
          bestCost = candidateCost;
        }
      }

      // 3. Insert new node into tree
      const newId = this.nodes.length;
      const newNode: RRTNode = {
        id: newId,
        x: steered.x,
        y: steered.y,
        parent: bestParentId,
        cost: bestCost,
        children: [],
      };
      this.nodes.push(newNode);
      this.nodes[bestParentId].children.push(newId);
      this.recordCellCost(newNode);
      addedNewNode = true;

      const roundedCell: GridCell = {
        x: Math.round(newNode.x),
        y: Math.round(newNode.y),
      };
      this.current = roundedCell;
      const h = dist(newNode, goal);
      currentInfo = {
        cell: roundedCell,
        g: newNode.cost,
        h,
        f: newNode.cost + h,
      };

      // 4. Rewire neighbors if routing through newNode strictly reduces cost
      for (const nId of neighborIds) {
        if (nId === bestParentId || nId === 0) {
          continue;
        }
        const neighbor = this.nodes[nId];
        const newCost = newNode.cost + dist(newNode, neighbor);
        if (
          newCost + COST_EPS < neighbor.cost &&
          !this.isAncestor(nId, newId) &&
          isSegmentCollisionFree(this.grid, newNode, neighbor, COLLISION_CHECK_STEP)
        ) {
          const oldParentId = neighbor.parent;
          const oldParent = this.nodes[oldParentId];
          this.removeChild(oldParent, nId);

          neighbor.parent = newId;
          neighbor.cost = newCost;
          newNode.children.push(nId);
          this.recordCellCost(neighbor);

          this.rewiredEdges.push({
            oldFrom: { x: oldParent.x, y: oldParent.y },
            newFrom: { x: newNode.x, y: newNode.y },
            to: { x: neighbor.x, y: neighbor.y },
          });

          this.propagateCosts(nId);
        }
      }

      // 5. Check whether newNode can connect directly to the goal
      const distToGoal = dist(newNode, goal);
      if (
        distToGoal <= this.config.goalTolerance &&
        isSegmentCollisionFree(this.grid, newNode, goal, COLLISION_CHECK_STEP)
      ) {
        this.goalCandidates.push(newId);
      }

      // 6. Re-evaluate best goal parent whenever a new goal candidate arrives or rewiring occurs
      if (this.goalCandidates.length > 0 && (this.rewiredEdges.length > 0 || distToGoal <= this.config.goalTolerance)) {
        this.refreshBestGoalSolution();
      }
    }

    // Check termination condition: keep 'running' before maxIterations so playback keeps refining
    if (this.iterations >= this.config.maxIterations) {
      if (this.bestGoalParentId >= 0) {
        this.status = 'found';
        this.narration = {
          kind: 'found',
          stepNumber: this.iterations,
          current: currentInfo,
          updatedNeighbors: [],
          pathLengthCells: this.path.length,
          rewireCount: this.rewiredEdges.length,
          samplePoint: { ...sample },
        };
      } else {
        this.status = 'no_path';
        this.narration = {
          kind: 'no_path',
          stepNumber: this.iterations,
          current: currentInfo,
          updatedNeighbors: [],
          pathLengthCells: 0,
          rewireCount: 0,
          samplePoint: { ...sample },
        };
      }
    } else if (addedNewNode && this.rewiredEdges.length > 0) {
      this.narration = {
        kind: 'rrt_rewire',
        stepNumber: this.iterations,
        current: currentInfo,
        updatedNeighbors: [],
        pathLengthCells: this.path.length,
        rewireCount: this.rewiredEdges.length,
        samplePoint: { ...sample },
      };
    } else {
      this.narration = {
        kind: 'rrt_sample',
        stepNumber: this.iterations,
        current: currentInfo,
        updatedNeighbors: [],
        pathLengthCells: this.path.length,
        rewireCount: 0,
        samplePoint: { ...sample },
      };
    }

    this.elapsedMs += performance.now() - t0;
    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  solve(maxSteps = this.config.maxIterations): PlannerSnapshot {
    let executed = 0;
    while (this.status !== 'found' && this.status !== 'no_path' && executed < maxSteps) {
      this.step();
      executed++;
    }
    return this.getSnapshot();
  }

  getSnapshot(): PlannerSnapshot {
    const treeEdges: TreeEdge[] = [];
    for (let i = 1; i < this.nodes.length; i++) {
      const node = this.nodes[i];
      if (node.parent >= 0) {
        const parent = this.nodes[node.parent];
        treeEdges.push({
          from: { x: parent.x, y: parent.y },
          to: { x: node.x, y: node.y },
        });
      }
    }

    return {
      plannerId: 'rrt_star',
      status: this.status,
      gridWidth: this.grid.width,
      gridHeight: this.grid.height,
      current: this.current ? { ...this.current } : null,
      openSet: [],
      closedSet: [],
      relaxedNeighbors: [],
      path: this.path.map((c) => ({ ...c })),
      continuousPath: this.continuousPath.map((p) => ({ ...p })),
      treeEdges,
      rewiredEdges: this.rewiredEdges.map((e) => ({
        oldFrom: { ...e.oldFrom },
        newFrom: { ...e.newFrom },
        to: { ...e.to },
      })),
      samplePoint: this.samplePoint ? { ...this.samplePoint } : null,
      sampleRadius: this.config.rewireRadius,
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
        updatedNeighbors: [],
        samplePoint: this.narration.samplePoint ? { ...this.narration.samplePoint } : undefined,
      },
    };
  }

  inspectCell(x: number, y: number): GridCellInspection | null {
    if (!this.grid || !this.grid.inBounds(x, y)) {
      return null;
    }

    const idx = this.grid.index(x, y);
    const goal = this.grid.goal;

    if (this.grid.isBlocked(x, y)) {
      return {
        x,
        y,
        state: 'obstacle',
        g: null,
        h: null,
        f: null,
        parent: null,
      };
    }

    if (this.grid.isStart(x, y)) {
      const h = dist({ x, y }, goal);
      return {
        x,
        y,
        state: 'start',
        g: 0,
        h,
        f: h,
        parent: null,
      };
    }

    // Find lowest-cost tree node residing in rounded cell (x, y)
    let bestNode: RRTNode | null = null;
    for (const node of this.nodes) {
      if (Math.round(node.x) === x && Math.round(node.y) === y) {
        if (bestNode === null || node.cost < bestNode.cost) {
          bestNode = node;
        }
      }
    }

    if (this.grid.isGoal(x, y)) {
      if (this.bestGoalParentId >= 0) {
        const parentNode = this.nodes[this.bestGoalParentId];
        return {
          x,
          y,
          state: 'goal',
          g: this.bestSolutionCost,
          h: 0,
          f: this.bestSolutionCost,
          parent: { x: Math.round(parentNode.x), y: Math.round(parentNode.y) },
        };
      }
      const g = bestNode ? bestNode.cost : null;
      const parent =
        bestNode && bestNode.parent >= 0
          ? { x: Math.round(this.nodes[bestNode.parent].x), y: Math.round(this.nodes[bestNode.parent].y) }
          : null;
      return {
        x,
        y,
        state: 'goal',
        g,
        h: 0,
        f: g,
        parent,
      };
    }

    let state: CellSearchState = 'unvisited';
    if (this.pathCellSet.has(idx)) {
      state = 'path';
    } else if (bestNode !== null) {
      state = 'closed';
    }

    const h = dist({ x, y }, goal);
    const g = bestNode ? bestNode.cost : null;
    const f = g !== null ? g + h : null;
    const parent =
      bestNode && bestNode.parent >= 0
        ? { x: Math.round(this.nodes[bestNode.parent].x), y: Math.round(this.nodes[bestNode.parent].y) }
        : null;

    return { x, y, state, g, h, f, parent };
  }

  getFirstSolutionCost(): number | null {
    return this.firstSolutionCost;
  }

  getBestSolutionCost(): number {
    return this.bestSolutionCost;
  }

  private sample(): Vec2 {
    if (this.rng.next() < this.config.goalBias) {
      const goal = this.grid.goal;
      return { x: goal.x, y: goal.y };
    }
    return {
      x: this.rng.range(this.sampleMinX, this.sampleMaxX),
      y: this.rng.range(this.sampleMinY, this.sampleMaxY),
    };
  }

  private inContinuousBounds(p: Vec2): boolean {
    return (
      p.x >= this.sampleMinX &&
      p.x <= this.sampleMaxX &&
      p.y >= this.sampleMinY &&
      p.y <= this.sampleMaxY
    );
  }

  private findNearest(target: Vec2): RRTNode {
    let best = this.nodes[0];
    let bestDistSq = distSq(best, target);
    for (let i = 1; i < this.nodes.length; i++) {
      const candidate = this.nodes[i];
      const dSq = distSq(candidate, target);
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        best = candidate;
      }
    }
    return best;
  }

  private steer(from: Vec2, to: Vec2, maxStep: number): Vec2 | null {
    const dx = to.x - from.x;
    const dy = to.y - from.y;
    const d = Math.hypot(dx, dy);
    if (d <= MIN_EPS) {
      return null;
    }
    if (d <= maxStep) {
      return { x: to.x, y: to.y };
    }
    const scale = maxStep / d;
    return {
      x: from.x + dx * scale,
      y: from.y + dy * scale,
    };
  }

  private findNeighbors(point: Vec2, radius: number): number[] {
    const rSq = radius * radius;
    const neighbors: number[] = [];
    for (let i = 0; i < this.nodes.length; i++) {
      if (distSq(this.nodes[i], point) <= rSq) {
        neighbors.push(i);
      }
    }
    return neighbors;
  }

  private removeChild(parent: RRTNode, childId: number): void {
    const idx = parent.children.indexOf(childId);
    if (idx !== -1) {
      parent.children.splice(idx, 1);
    }
  }

  private isAncestor(possibleAncestorId: number, nodeId: number): boolean {
    let cursor = nodeId;
    let safety = this.nodes.length + 1;
    while (cursor >= 0 && safety > 0) {
      if (cursor === possibleAncestorId) {
        return true;
      }
      cursor = this.nodes[cursor].parent;
      safety--;
    }
    return false;
  }

  private propagateCosts(rootId: number): void {
    const stack: number[] = [rootId];
    const visited = new Set<number>([rootId]);

    while (stack.length > 0) {
      const parentId = stack.pop() as number;
      const parent = this.nodes[parentId];
      for (const childId of parent.children) {
        if (visited.has(childId)) {
          continue;
        }
        visited.add(childId);
        const child = this.nodes[childId];
        child.cost = parent.cost + dist(parent, child);
        this.recordCellCost(child);
        stack.push(childId);
      }
    }
  }

  private recordCellCost(node: RRTNode): void {
    const cx = Math.round(node.x);
    const cy = Math.round(node.y);
    if (!this.grid.inBounds(cx, cy)) {
      return;
    }
    const idx = this.grid.index(cx, cy);
    if (node.cost < this.gCosts[idx]) {
      this.gCosts[idx] = node.cost;
      if (node.cost > this.maxG) {
        this.maxG = node.cost;
      }
      if (node.parent >= 0) {
        const p = this.nodes[node.parent];
        const px = Math.round(p.x);
        const py = Math.round(p.y);
        if (this.grid.inBounds(px, py)) {
          const pIdx = this.grid.index(px, py);
          if (pIdx !== idx) {
            this.parents[idx] = pIdx;
          }
        }
      }
    }
  }

  private refreshBestGoalSolution(): void {
    const goal = this.grid.goal;
    let bestParentId = -1;
    let bestCost = Infinity;

    for (const cId of this.goalCandidates) {
      const candidate = this.nodes[cId];
      const totalCost = candidate.cost + dist(candidate, goal);
      if (totalCost < bestCost) {
        bestCost = totalCost;
        bestParentId = cId;
      }
    }

    if (bestParentId >= 0) {
      this.bestGoalParentId = bestParentId;
      this.bestSolutionCost = bestCost;
      if (this.firstSolutionCost === null) {
        this.firstSolutionCost = bestCost;
      }

      if (bestCost + 1e-12 < this.lastPathCost || bestParentId !== this.lastPathParentId) {
        this.lastPathCost = bestCost;
        this.lastPathParentId = bestParentId;
        this.rebuildPaths();
      }
    }
  }

  private rebuildPaths(): void {
    if (this.bestGoalParentId < 0) {
      this.continuousPath = [];
      this.path = [];
      this.pathCellSet.clear();
      return;
    }

    const goal = this.grid.goal;
    const rev: Vec2[] = [];
    let cursor = this.bestGoalParentId;
    const visited = new Set<number>();

    while (cursor >= 0 && !visited.has(cursor)) {
      visited.add(cursor);
      const node = this.nodes[cursor];
      rev.push({ x: node.x, y: node.y });
      if (cursor === 0) {
        break;
      }
      cursor = node.parent;
    }

    rev.reverse();
    const last = rev[rev.length - 1];
    if (!last || dist(last, goal) > MIN_EPS) {
      rev.push({ x: goal.x, y: goal.y });
    }
    this.continuousPath = rev;

    const discrete: GridCell[] = [];
    this.pathCellSet.clear();
    for (const pt of this.continuousPath) {
      const cell: GridCell = { x: Math.round(pt.x), y: Math.round(pt.y) };
      const prev = discrete[discrete.length - 1];
      if (!prev || prev.x !== cell.x || prev.y !== cell.y) {
        discrete.push(cell);
        if (this.grid.inBounds(cell.x, cell.y)) {
          this.pathCellSet.add(this.grid.index(cell.x, cell.y));
        }
      }
    }
    this.path = discrete;
  }

  private isContinuousPathCollisionFree(): boolean {
    if (this.continuousPath.length < 2) {
      return false;
    }
    for (let i = 1; i < this.continuousPath.length; i++) {
      if (
        !isSegmentCollisionFree(
          this.grid,
          this.continuousPath[i - 1],
          this.continuousPath[i],
          COLLISION_CHECK_STEP,
        )
      ) {
        return false;
      }
    }
    return true;
  }

  private buildMetrics(): PlannerMetrics {
    const hasPath = this.continuousPath.length > 0;
    const smoothness = hasPath
      ? computeContinuousSmoothness(this.continuousPath)
      : { totalAngleRad: 0, totalAngleDeg: 0, turnCount: 0 };

    return {
      elapsedMs: this.elapsedMs,
      nodesExpanded: this.nodes.length,
      openSetSize: Math.max(0, this.config.maxIterations - this.iterations),
      pathLength: hasPath
        ? computeContinuousPathLength(this.continuousPath, this.grid.cellSizeMeters)
        : 0,
      smoothnessRad: smoothness.totalAngleRad,
      smoothnessDeg: smoothness.totalAngleDeg,
      turnCount: smoothness.turnCount,
      minClearance: hasPath
        ? computeContinuousMinClearance(this.grid, this.continuousPath)
        : Infinity,
      collisionFree: hasPath ? this.isContinuousPathCollisionFree() : false,
    };
  }
}
