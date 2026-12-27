import type { OccupancyGrid } from '../environment/occupancyGrid';
import type { GridCellInspection, PlannerSnapshot } from '../types';

export interface PathPlanner<TConfig> {
  readonly id: string;
  init(grid: OccupancyGrid, config: TConfig): void;
  step(): PlannerSnapshot;
  solve(maxSteps?: number): PlannerSnapshot;
  getSnapshot(): PlannerSnapshot;
  inspectCell(x: number, y: number): GridCellInspection | null;
}
