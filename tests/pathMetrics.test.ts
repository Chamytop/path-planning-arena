import { describe, expect, it } from 'vitest';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';
import {
  computeAngularSmoothness,
  computeMinClearance,
  computePathLength,
} from '../src/core/metrics/pathMetrics';

describe('pathMetrics', () => {
  it('computes length and smoothness for straight vs 90-degree paths', () => {
    const straight = [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 2, y: 0 },
      { x: 3, y: 0 },
    ];
    expect(computePathLength(straight, 1.0)).toBeCloseTo(3.0, 6);
    expect(computePathLength(straight, 0.5)).toBeCloseTo(1.5, 6);

    const straightSmooth = computeAngularSmoothness(straight);
    expect(straightSmooth.totalAngleRad).toBeCloseTo(0, 6);
    expect(straightSmooth.turnCount).toBe(0);

    const corner = [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 1, y: 1 },
    ];
    const cornerSmooth = computeAngularSmoothness(corner);
    expect(cornerSmooth.totalAngleRad).toBeCloseTo(Math.PI / 2, 6);
    expect(cornerSmooth.totalAngleDeg).toBeCloseTo(90, 5);
    expect(cornerSmooth.turnCount).toBe(1);
  });

  it('computes minimum clearance against nearest obstacle', () => {
    const grid = new OccupancyGrid(10, 10, 1.0);
    const path = [
      { x: 1, y: 2 },
      { x: 2, y: 2 },
      { x: 3, y: 2 },
    ];
    expect(computeMinClearance(grid, path)).toBe(Infinity);

    grid.setBlocked(2, 4, true);
    expect(computeMinClearance(grid, path)).toBeCloseTo(2.0, 6);
  });
});
