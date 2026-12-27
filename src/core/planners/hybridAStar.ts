import type { OccupancyGrid } from '../environment/occupancyGrid';
import {
  DEFAULT_VEHICLE,
  computeHolonomicHeuristicGrid,
  degToRad,
  isPoseCollisionFree,
  normalizeAngle,
  radToDeg,
  stepBicycle,
} from '../kinematics/bicycle';
import {
  computeContinuousMinClearance,
  computeContinuousPathLength,
  computeContinuousSmoothness,
} from '../metrics/pathMetrics';
import { MinHeap } from '../structures/minHeap';
import type {
  CellSearchState,
  ExpandedNodeInfo,
  GridCell,
  GridCellInspection,
  NeighborUpdate,
  PlannerMetrics,
  PlannerSnapshot,
  PlannerStatus,
  Pose2D,
  StepNarration,
  TreeEdge,
  Vec2,
  VehicleDimensions,
} from '../types';
import type { PathPlanner } from './planner';

export interface HybridAStarConfig {
  stepLength: number;
  headingBins: number;
  allowReverse: boolean;
  reversePenalty: number;
  switchPenalty: number;
  steerPenalty: number;
  startHeadingDeg: number;
  goalHeadingDeg: number;
  goalPosTolerance: number;
  goalHeadingToleranceDeg: number;
  maxIterations: number;
  vehicle: VehicleDimensions;
}

export const DEFAULT_HYBRID_ASTAR_CONFIG: HybridAStarConfig = {
  stepLength: 1.4,
  headingBins: 72,
  allowReverse: true,
  reversePenalty: 2.0,
  switchPenalty: 2.5,
  steerPenalty: 0.15,
  startHeadingDeg: 0,
  goalHeadingDeg: 0,
  goalPosTolerance: 1.5,
  goalHeadingToleranceDeg: 45,
  maxIterations: 15000,
  vehicle: { ...DEFAULT_VEHICLE },
};

const SUBSTEPS = 6;
const MAX_TREE_EDGES = 6000;
const TWO_PI = Math.PI * 2;

interface HybridNode {
  id: number;
  pose: Pose2D;
  parentId: number;
  stateIdx: number;
  cellIdx: number;
  g: number;
  h: number;
  f: number;
  reverse: boolean;
  steerRad: number;
  /** Intermediate + final poses from parent to this node (empty for start). */
  segment: Pose2D[];
}

interface HeapEntry {
  nodeId: number;
  stateIdx: number;
  g: number;
  h: number;
  f: number;
}

interface MotionPrimitive {
  steerRad: number;
  reverse: boolean;
}

export class HybridAStarPlanner implements PathPlanner<HybridAStarConfig> {
  readonly id = 'hybrid_astar';

  private grid!: OccupancyGrid;
  private config: HybridAStarConfig = {
    ...DEFAULT_HYBRID_ASTAR_CONFIG,
    vehicle: { ...DEFAULT_VEHICLE },
  };
  private headingBins = DEFAULT_HYBRID_ASTAR_CONFIG.headingBins;
  private startHeadingRad = 0;
  private goalHeadingRad = 0;
  private goalHeadingTolRad = 0;
  private primitives: MotionPrimitive[] = [];
  private holonomicHeuristic!: Float64Array;

  private heap: MinHeap<HeapEntry>;
  private nodes: HybridNode[] = [];
  private gCosts3D!: Float64Array;
  private closed3D!: Uint8Array;
  private open3D!: Uint8Array;

  // 2D projections for heatmap compatibility and inspectCell()
  private gCosts2D!: Float64Array;
  private parents2D!: Int32Array;
  private closed2D!: Uint8Array;
  private open2D!: Uint8Array;

  private openCount = 0;
  private nodesExpanded = 0;
  private maxG = 0;
  private status: PlannerStatus = 'idle';
  private current: GridCell | null = null;
  private relaxedNeighbors: GridCell[] = [];
  private path: GridCell[] = [];
  private continuousPath: Vec2[] = [];
  private posePath: Pose2D[] = [];
  private pathSet = new Set<number>();
  private treeEdges: TreeEdge[] = [];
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
      if (a.h !== b.h) {
        return a.h - b.h;
      }
      return a.nodeId - b.nodeId;
    });
  }

  init(grid: OccupancyGrid, config: HybridAStarConfig): void {
    this.grid = grid.clone();
    this.config = {
      ...config,
      stepLength: Math.max(0.2, config.stepLength),
      headingBins: Math.max(8, Math.round(config.headingBins)),
      maxIterations: Math.max(1, Math.floor(config.maxIterations)),
      vehicle: { ...config.vehicle },
    };

    this.headingBins = this.config.headingBins;
    this.startHeadingRad = normalizeAngle(degToRad(this.config.startHeadingDeg));
    this.goalHeadingRad = normalizeAngle(degToRad(this.config.goalHeadingDeg));
    this.goalHeadingTolRad = degToRad(this.config.goalHeadingToleranceDeg);
    this.primitives = this.buildPrimitives(this.config.vehicle.maxSteerRad, this.config.allowReverse);

    this.holonomicHeuristic = computeHolonomicHeuristicGrid(this.grid);

    const cellCount = this.grid.cellCount;
    const stateCount = cellCount * this.headingBins;
    this.gCosts3D = new Float64Array(stateCount).fill(Infinity);
    this.closed3D = new Uint8Array(stateCount);
    this.open3D = new Uint8Array(stateCount);

    this.gCosts2D = new Float64Array(cellCount).fill(Infinity);
    this.parents2D = new Int32Array(cellCount).fill(-1);
    this.closed2D = new Uint8Array(cellCount);
    this.open2D = new Uint8Array(cellCount);

    this.heap.clear();
    this.nodes = [];
    this.openCount = 0;
    this.nodesExpanded = 0;
    this.maxG = 0;
    this.elapsedMs = 0;
    this.stepCount = 0;
    this.current = null;
    this.relaxedNeighbors = [];
    this.path = [];
    this.continuousPath = [];
    this.posePath = [];
    this.pathSet.clear();
    this.treeEdges = [];

    const start = this.grid.start;
    const startPose: Pose2D = {
      x: start.x,
      y: start.y,
      theta: this.startHeadingRad,
    };

    if (!isPoseCollisionFree(this.grid, startPose, this.config.vehicle)) {
      this.status = 'no_path';
      this.narration = {
        kind: 'no_path',
        stepNumber: 0,
        current: null,
        updatedNeighbors: [],
        pathLengthCells: 0,
      };
      this.cachedMetrics = this.buildMetrics();
      return;
    }

    const startCellIdx = this.grid.index(start.x, start.y);
    const startStateIdx = this.computeStateIndex(start.x, start.y, this.startHeadingRad);
    const h0 = this.evaluateHeuristic(startPose, startCellIdx);

    if (!Number.isFinite(h0)) {
      this.status = 'no_path';
      this.narration = {
        kind: 'no_path',
        stepNumber: 0,
        current: null,
        updatedNeighbors: [],
        pathLengthCells: 0,
      };
      this.cachedMetrics = this.buildMetrics();
      return;
    }

    const startNode: HybridNode = {
      id: 0,
      pose: startPose,
      parentId: -1,
      stateIdx: startStateIdx,
      cellIdx: startCellIdx,
      g: 0,
      h: h0,
      f: h0,
      reverse: false,
      steerRad: 0,
      segment: [],
    };

    this.nodes.push(startNode);
    this.gCosts3D[startStateIdx] = 0;
    this.open3D[startStateIdx] = 1;
    this.gCosts2D[startCellIdx] = 0;
    this.open2D[startCellIdx] = 1;
    this.openCount = 1;

    this.heap.push({
      nodeId: 0,
      stateIdx: startStateIdx,
      g: 0,
      h: h0,
      f: h0,
    });

    this.status = 'idle';
    this.narration = {
      kind: 'init',
      stepNumber: 0,
      current: { cell: start, g: 0, h: h0, f: h0 },
      updatedNeighbors: [],
      pathLengthCells: 0,
      headingDeg: radToDeg(this.startHeadingRad),
      reverse: false,
    };
    this.cachedMetrics = this.buildMetrics();
  }

  step(): PlannerSnapshot {
    this.stepInternal();
    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  solve(maxSteps?: number): PlannerSnapshot {
    const limit = maxSteps ?? this.config.maxIterations;
    let iterations = 0;
    while (this.status !== 'found' && this.status !== 'no_path' && iterations < limit) {
      this.stepInternal();
      iterations++;
    }
    this.cachedMetrics = this.buildMetrics();
    return this.getSnapshot();
  }

  getSnapshot(): PlannerSnapshot {
    const openSet: GridCell[] = [];
    const closedSet: GridCell[] = [];

    for (let i = 0; i < this.grid.cellCount; i++) {
      if (this.closed2D[i] === 1) {
        closedSet.push(this.grid.coords(i));
      } else if (this.open2D[i] === 1) {
        openSet.push(this.grid.coords(i));
      }
    }

    return {
      plannerId: 'hybrid_astar',
      status: this.status,
      gridWidth: this.grid.width,
      gridHeight: this.grid.height,
      current: this.current ? { ...this.current } : null,
      openSet,
      closedSet,
      relaxedNeighbors: this.relaxedNeighbors.map((c) => ({ ...c })),
      path: this.path.map((c) => ({ ...c })),
      continuousPath: this.continuousPath.map((p) => ({ ...p })),
      posePath: this.posePath.map((p) => ({ ...p })),
      treeEdges: this.treeEdges.map((e) => ({
        from: { ...e.from },
        to: { ...e.to },
        reverse: e.reverse,
      })),
      vehicleDimensions: { ...this.config.vehicle },
      startHeadingRad: this.startHeadingRad,
      goalHeadingRad: this.goalHeadingRad,
      parents: this.parents2D,
      gCosts: this.gCosts2D,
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
    } else if (this.closed2D[idx] === 1) {
      state = 'closed';
    } else if (this.open2D[idx] === 1) {
      state = 'open';
    }

    const rawG = this.gCosts2D[idx];
    const hasG = Number.isFinite(rawG);
    const rawH = state === 'obstacle' ? Infinity : this.holonomicHeuristic[idx];
    const hasH = Number.isFinite(rawH);
    const fVal = hasG && hasH ? rawG + rawH : null;
    const parentIdx = this.parents2D[idx];
    const parent = parentIdx >= 0 ? this.grid.coords(parentIdx) : null;

    return {
      x,
      y,
      state,
      g: hasG ? rawG : null,
      h: hasH ? rawH : null,
      f: fVal,
      parent,
    };
  }

  private stepInternal(): void {
    if (this.status === 'found' || this.status === 'no_path') {
      return;
    }

    const t0 = performance.now();
    this.status = 'running';
    this.relaxedNeighbors = [];

    if (this.nodesExpanded >= this.config.maxIterations) {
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
      return;
    }

    // Lazy deletion: skip entries belonging to already-closed states or outdated g-costs
    let entry: HeapEntry | undefined;
    while (!this.heap.isEmpty()) {
      const candidate = this.heap.pop() as HeapEntry;
      if (this.closed3D[candidate.stateIdx] === 1) {
        continue;
      }
      if (candidate.g > this.gCosts3D[candidate.stateIdx] + 1e-12) {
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
      return;
    }

    const currNode = this.nodes[entry.nodeId];
    const currStateIdx = entry.stateIdx;
    if (this.open3D[currStateIdx] === 1) {
      this.open3D[currStateIdx] = 0;
      this.openCount--;
    }
    this.closed3D[currStateIdx] = 1;
    this.closed2D[currNode.cellIdx] = 1;
    this.nodesExpanded++;
    this.stepCount++;

    const currCell = this.grid.coords(currNode.cellIdx);
    this.current = currCell;

    const currentInfo: ExpandedNodeInfo = {
      cell: currCell,
      g: currNode.g,
      h: currNode.h,
      f: currNode.f,
    };

    if (this.isGoalPose(currNode.pose)) {
      this.reconstructPath(currNode.id);
      this.status = 'found';
      this.narration = {
        kind: 'found',
        stepNumber: this.stepCount,
        current: currentInfo,
        updatedNeighbors: [],
        pathLengthCells: this.path.length,
        headingDeg: radToDeg(currNode.pose.theta),
        reverse: currNode.reverse,
      };
      this.elapsedMs += performance.now() - t0;
      return;
    }

    if (this.nodesExpanded >= this.config.maxIterations) {
      this.status = 'no_path';
      this.current = null;
      this.narration = {
        kind: 'no_path',
        stepNumber: this.stepCount,
        current: null,
        updatedNeighbors: [],
        pathLengthCells: 0,
      };
      this.elapsedMs += performance.now() - t0;
      return;
    }

    const stepLen = this.config.stepLength;
    const { wheelbase } = this.config.vehicle;
    const updatedNeighbors: NeighborUpdate[] = [];

    for (const prim of this.primitives) {
      const signedStep = prim.reverse ? -stepLen : stepLen;
      const segment = stepBicycle(currNode.pose, prim.steerRad, signedStep, wheelbase, SUBSTEPS);

      let valid = true;
      for (const samplePose of segment) {
        if (!isPoseCollisionFree(this.grid, samplePose, this.config.vehicle)) {
          valid = false;
          break;
        }
      }
      if (!valid) {
        continue;
      }

      const nextPose = segment[segment.length - 1];
      const ix = Math.round(nextPose.x);
      const iy = Math.round(nextPose.y);
      if (!this.grid.inBounds(ix, iy)) {
        continue;
      }

      const nextCellIdx = this.grid.index(ix, iy);
      const nextStateIdx = this.computeStateIndex(ix, iy, nextPose.theta);
      if (this.closed3D[nextStateIdx] === 1) {
        continue;
      }

      const h = this.evaluateHeuristic(nextPose, nextCellIdx);
      if (!Number.isFinite(h)) {
        continue;
      }

      const directionSwitched = currNode.parentId >= 0 && currNode.reverse !== prim.reverse;
      const transitionCost =
        stepLen * (prim.reverse ? this.config.reversePenalty : 1.0) +
        (directionSwitched ? this.config.switchPenalty : 0) +
        this.config.steerPenalty * Math.abs(prim.steerRad);

      const tentativeG = currNode.g + transitionCost;
      const prevG = this.gCosts3D[nextStateIdx];
      if (tentativeG + 1e-12 < prevG) {
        const improved = Number.isFinite(prevG);
        const f = tentativeG + h;
        const nodeId = this.nodes.length;

        this.nodes.push({
          id: nodeId,
          pose: nextPose,
          parentId: currNode.id,
          stateIdx: nextStateIdx,
          cellIdx: nextCellIdx,
          g: tentativeG,
          h,
          f,
          reverse: prim.reverse,
          steerRad: prim.steerRad,
          segment,
        });

        this.gCosts3D[nextStateIdx] = tentativeG;
        if (this.open3D[nextStateIdx] === 0) {
          this.open3D[nextStateIdx] = 1;
          this.openCount++;
        }

        if (tentativeG + 1e-12 < this.gCosts2D[nextCellIdx]) {
          this.gCosts2D[nextCellIdx] = tentativeG;
          if (currNode.cellIdx !== nextCellIdx) {
            this.parents2D[nextCellIdx] = currNode.cellIdx;
          }
        }
        this.open2D[nextCellIdx] = 1;

        if (tentativeG > this.maxG) {
          this.maxG = tentativeG;
        }

        this.heap.push({
          nodeId,
          stateIdx: nextStateIdx,
          g: tentativeG,
          h,
          f,
        });

        if (this.treeEdges.length < MAX_TREE_EDGES) {
          this.treeEdges.push({
            from: { x: currNode.pose.x, y: currNode.pose.y },
            to: { x: nextPose.x, y: nextPose.y },
            reverse: prim.reverse,
          });
        }

        const neighborCell: GridCell = { x: ix, y: iy };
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
      kind: 'hybrid_expand',
      stepNumber: this.stepCount,
      current: currentInfo,
      updatedNeighbors,
      pathLengthCells: 0,
      headingDeg: radToDeg(currNode.pose.theta),
      reverse: currNode.reverse,
    };
    this.elapsedMs += performance.now() - t0;
  }

  private buildPrimitives(maxSteerRad: number, allowReverse: boolean): MotionPrimitive[] {
    const forwardSteers = [
      -maxSteerRad,
      -0.5 * maxSteerRad,
      0,
      0.5 * maxSteerRad,
      maxSteerRad,
    ];
    const list: MotionPrimitive[] = forwardSteers.map((steerRad) => ({
      steerRad,
      reverse: false,
    }));

    if (allowReverse) {
      const reverseSteers = [-maxSteerRad, 0, maxSteerRad];
      for (const steerRad of reverseSteers) {
        list.push({ steerRad, reverse: true });
      }
    }

    return list;
  }

  private computeStateIndex(ix: number, iy: number, theta: number): number {
    const norm = normalizeAngle(theta);
    const shifted = norm < 0 ? norm + TWO_PI : norm;
    const bin = Math.floor((shifted / TWO_PI) * this.headingBins) % this.headingBins;
    return (iy * this.grid.width + ix) * this.headingBins + bin;
  }

  private evaluateHeuristic(pose: Pose2D, cellIdx: number): number {
    const holo = this.holonomicHeuristic[cellIdx];
    const goal = this.grid.goal;
    const euclid = Math.hypot(pose.x - goal.x, pose.y - goal.y);
    return Math.max(holo, euclid);
  }

  private isGoalPose(pose: Pose2D): boolean {
    const goal = this.grid.goal;
    const dist = Math.hypot(pose.x - goal.x, pose.y - goal.y);
    if (dist > this.config.goalPosTolerance) {
      return false;
    }
    const headingErr = Math.abs(normalizeAngle(pose.theta - this.goalHeadingRad));
    return headingErr <= this.goalHeadingTolRad;
  }

  private reconstructPath(goalNodeId: number): void {
    const chain: HybridNode[] = [];
    let cursor = goalNodeId;
    while (cursor >= 0) {
      const node = this.nodes[cursor];
      chain.push(node);
      cursor = node.parentId;
    }
    chain.reverse();

    const poses: Pose2D[] = [];
    if (chain.length > 0) {
      poses.push({ ...chain[0].pose });
      for (let i = 1; i < chain.length; i++) {
        for (const p of chain[i].segment) {
          poses.push({ ...p });
        }
      }
    }

    const continuous: Vec2[] = poses.map((p) => ({ x: p.x, y: p.y }));
    const discrete: GridCell[] = [];
    const pathSet = new Set<number>();

    for (const p of continuous) {
      const cx = Math.round(p.x);
      const cy = Math.round(p.y);
      const last = discrete[discrete.length - 1];
      if (!last || last.x !== cx || last.y !== cy) {
        discrete.push({ x: cx, y: cy });
        if (this.grid.inBounds(cx, cy)) {
          pathSet.add(this.grid.index(cx, cy));
        }
      }
    }

    this.posePath = poses;
    this.continuousPath = continuous;
    this.path = discrete;
    this.pathSet = pathSet;
  }

  private buildMetrics(): PlannerMetrics {
    const hasPath = this.status === 'found' && this.posePath.length > 0;
    const smoothness = hasPath
      ? computeContinuousSmoothness(this.continuousPath)
      : { totalAngleRad: 0, totalAngleDeg: 0, turnCount: 0 };

    let collisionFree = false;
    if (hasPath) {
      collisionFree = true;
      for (const pose of this.posePath) {
        if (!isPoseCollisionFree(this.grid, pose, this.config.vehicle)) {
          collisionFree = false;
          break;
        }
      }
    }

    return {
      elapsedMs: this.elapsedMs,
      nodesExpanded: this.nodesExpanded,
      openSetSize: this.openCount,
      pathLength: hasPath
        ? computeContinuousPathLength(this.continuousPath, this.grid.cellSizeMeters)
        : 0,
      smoothnessRad: smoothness.totalAngleRad,
      smoothnessDeg: smoothness.totalAngleDeg,
      turnCount: smoothness.turnCount,
      minClearance: hasPath
        ? computeContinuousMinClearance(this.grid, this.continuousPath)
        : Infinity,
      collisionFree,
    };
  }
}
