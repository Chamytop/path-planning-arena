export interface Vec2 {
  x: number;
  y: number;
}

export interface GridCell {
  x: number;
  y: number;
}

export interface Pose2D {
  x: number;
  y: number;
  theta: number;
}

export type PlannerId = 'astar' | 'rrt_star' | 'dstar_lite' | 'hybrid_astar';

export type PlannerStatus = 'idle' | 'running' | 'found' | 'no_path';

export type HeuristicType = 'euclidean' | 'manhattan' | 'octile';

export type Connectivity = 4 | 8;

export type CellSearchState = 'unvisited' | 'open' | 'closed' | 'start' | 'goal' | 'obstacle' | 'path';

export interface TreeEdge {
  from: Vec2;
  to: Vec2;
  reverse?: boolean;
}

export interface RewiredEdge {
  oldFrom: Vec2;
  newFrom: Vec2;
  to: Vec2;
}

export interface DStarReplanStats {
  replanCount: number;
  lastReplanMs: number;
  lastReplanNodes: number;
  lastAStarBaselineNodes: number;
  totalReplanNodes: number;
}

export interface VehicleDimensions {
  length: number;
  width: number;
  wheelbase: number;
  maxSteerRad: number;
}

export interface NeighborUpdate {
  cell: GridCell;
  g: number;
  h: number;
  f: number;
  improved: boolean;
}

export interface ExpandedNodeInfo {
  cell: GridCell;
  g: number;
  h: number;
  f: number;
}

export type StepNarrationKind =
  | 'init'
  | 'expand'
  | 'found'
  | 'no_path'
  | 'rrt_sample'
  | 'rrt_rewire'
  | 'dstar_replan'
  | 'hybrid_expand';

export interface StepNarration {
  kind: StepNarrationKind;
  stepNumber: number;
  current: ExpandedNodeInfo | null;
  updatedNeighbors: NeighborUpdate[];
  pathLengthCells: number;
  rewireCount?: number;
  samplePoint?: Vec2;
  replanNodes?: number;
  baselineAStarNodes?: number;
  headingDeg?: number;
  reverse?: boolean;
}

export interface PlannerMetrics {
  elapsedMs: number;
  replanMs?: number;
  nodesExpanded: number;
  openSetSize: number;
  pathLength: number;
  smoothnessRad: number;
  smoothnessDeg: number;
  turnCount: number;
  minClearance: number;
  collisionFree: boolean;
}

export interface GridCellInspection {
  x: number;
  y: number;
  state: CellSearchState;
  g: number | null;
  h: number | null;
  f: number | null;
  parent: GridCell | null;
}

export interface PlannerSnapshot {
  plannerId?: PlannerId;
  status: PlannerStatus;
  gridWidth: number;
  gridHeight: number;
  current: GridCell | null;
  openSet: GridCell[];
  closedSet: GridCell[];
  relaxedNeighbors: GridCell[];
  path: GridCell[];
  continuousPath?: Vec2[];
  posePath?: Pose2D[];
  treeEdges?: TreeEdge[];
  rewiredEdges?: RewiredEdge[];
  samplePoint?: Vec2 | null;
  sampleRadius?: number;
  robotCell?: GridCell | null;
  recalculatedCells?: GridCell[];
  dstarStats?: DStarReplanStats;
  vehicleDimensions?: VehicleDimensions;
  startHeadingRad?: number;
  goalHeadingRad?: number;
  /** Maps flat cell index (y * width + x) to parent flat index (-1 if none). */
  parents: Int32Array;
  /** Maps flat cell index to accumulated g-cost (Infinity if unvisited). */
  gCosts: Float64Array;
  /** Maximum finite g-cost discovered so far (used for heatmap normalization). */
  maxG: number;
  metrics: PlannerMetrics;
  narration: StepNarration;
}
