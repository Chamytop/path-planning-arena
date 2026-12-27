import type { GridCell, Vec2 } from '../types';
import type { OccupancyGrid } from '../environment/occupancyGrid';

export interface SmoothnessMetrics {
  totalAngleRad: number;
  totalAngleDeg: number;
  turnCount: number;
}

export function computeContinuousPathLength(path: Vec2[], cellSizeMeters = 1.0): number {
  if (path.length < 2) {
    return 0;
  }
  let total = 0;
  for (let i = 1; i < path.length; i++) {
    const dx = path[i].x - path[i - 1].x;
    const dy = path[i].y - path[i - 1].y;
    total += Math.hypot(dx, dy) * cellSizeMeters;
  }
  return total;
}

export function computePathLength(path: GridCell[], cellSizeMeters = 1.0): number {
  return computeContinuousPathLength(path, cellSizeMeters);
}

/**
 * Computes total absolute heading change (sum |delta theta|) along a continuous polyline path.
 */
export function computeContinuousSmoothness(path: Vec2[]): SmoothnessMetrics {
  if (path.length < 3) {
    return { totalAngleRad: 0, totalAngleDeg: 0, turnCount: 0 };
  }

  let totalAngleRad = 0;
  let turnCount = 0;

  for (let i = 1; i < path.length - 1; i++) {
    const v1x = path[i].x - path[i - 1].x;
    const v1y = path[i].y - path[i - 1].y;
    const v2x = path[i + 1].x - path[i].x;
    const v2y = path[i + 1].y - path[i].y;

    const len1 = Math.hypot(v1x, v1y);
    const len2 = Math.hypot(v2x, v2y);
    if (len1 === 0 || len2 === 0) {
      continue;
    }

    const dot = (v1x * v2x + v1y * v2y) / (len1 * len2);
    const clampedDot = Math.max(-1, Math.min(1, dot));
    const angle = Math.acos(clampedDot);
    if (angle > 1e-6) {
      totalAngleRad += angle;
      turnCount++;
    }
  }

  return {
    totalAngleRad,
    totalAngleDeg: (totalAngleRad * 180) / Math.PI,
    turnCount,
  };
}

export function computeAngularSmoothness(path: GridCell[]): SmoothnessMetrics {
  return computeContinuousSmoothness(path);
}

/**
 * Returns the minimum Euclidean distance from any node in a continuous `path`
 * to the center of the nearest obstacle cell.
 * Returns Infinity when the grid contains no obstacles or the path is empty.
 */
export function computeContinuousMinClearance(grid: OccupancyGrid, path: Vec2[]): number {
  if (path.length === 0) {
    return Infinity;
  }

  const obstacles: GridCell[] = [];
  for (let y = 0; y < grid.height; y++) {
    for (let x = 0; x < grid.width; x++) {
      if (grid.isBlocked(x, y)) {
        obstacles.push({ x, y });
      }
    }
  }

  if (obstacles.length === 0) {
    return Infinity;
  }

  let minDistSq = Infinity;
  for (const node of path) {
    for (const obs of obstacles) {
      const dx = node.x - obs.x;
      const dy = node.y - obs.y;
      const dSq = dx * dx + dy * dy;
      if (dSq < minDistSq) {
        minDistSq = dSq;
      }
    }
  }

  return Math.sqrt(minDistSq) * grid.cellSizeMeters;
}

export function computeMinClearance(grid: OccupancyGrid, path: GridCell[]): number {
  return computeContinuousMinClearance(grid, path);
}
