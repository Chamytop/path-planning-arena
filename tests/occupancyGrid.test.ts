import { describe, expect, it } from 'vitest';
import { isSegmentCollisionFree, validateGridPath } from '../src/core/environment/collision';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';

describe('OccupancyGrid & collision helpers', () => {
  it('protects start/goal from being blocked and handles bounds', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(1, 1);
    grid.setGoal(8, 8);

    expect(grid.setBlocked(1, 1, true)).toBe(false);
    expect(grid.setBlocked(8, 8, true)).toBe(false);
    expect(grid.isBlocked(1, 1)).toBe(false);
    expect(grid.isBlocked(-1, 0)).toBe(true);
    expect(grid.isBlocked(10, 0)).toBe(true);
  });

  it('supports square brushes and JSON round-trip serialization', () => {
    const grid = new OccupancyGrid(12, 12, 0.5);
    grid.setStart(0, 0);
    grid.setGoal(11, 11);
    const changed = grid.setBrush(5, 5, 3, true);
    expect(changed).toBe(9);
    expect(grid.isBlocked(4, 4)).toBe(true);
    expect(grid.isBlocked(6, 6)).toBe(true);

    const restored = OccupancyGrid.fromJSON(grid.toJSON());
    expect(restored.width).toBe(12);
    expect(restored.height).toBe(12);
    expect(restored.cellSizeMeters).toBe(0.5);
    expect(restored.start).toEqual({ x: 0, y: 0 });
    expect(restored.goal).toEqual({ x: 11, y: 11 });
    expect(restored.isBlocked(5, 5)).toBe(true);
  });

  it('detects segment collisions and illegal corner cutting', () => {
    const grid = new OccupancyGrid(8, 8);
    grid.setBlocked(3, 3, true);

    expect(isSegmentCollisionFree(grid, { x: 0, y: 3 }, { x: 6, y: 3 })).toBe(false);
    expect(isSegmentCollisionFree(grid, { x: 0, y: 1 }, { x: 6, y: 1 })).toBe(true);

    // Diagonal squeeze between (2,3) and (3,2)
    grid.clear();
    grid.setBlocked(2, 3, true);
    grid.setBlocked(3, 2, true);
    const diagPath = [
      { x: 2, y: 2 },
      { x: 3, y: 3 },
    ];
    expect(validateGridPath(grid, diagPath, false).valid).toBe(false);
    expect(validateGridPath(grid, diagPath, false).reason).toBe('corner_cut');
    expect(validateGridPath(grid, diagPath, true).valid).toBe(true);
  });

  it('catches narrow obstacle corner clips and exact corner touches via DDA', () => {
    const grid = new OccupancyGrid(30, 30);
    grid.setBlocked(13, 20, true);

    // Segment previously missed by coarse 0.1 sampling; enters [12.5, 13.5] x [19.5, 20.5] briefly
    expect(
      isSegmentCollisionFree(
        grid,
        { x: 12.273399573052304, y: 20.238845627871342 },
        { x: 13.490879132039847, y: 21.612429908919147 },
      ),
    ).toBe(false);

    // Exact diagonal corner pinch between (2, 3) and (3, 2)
    grid.clear();
    grid.setBlocked(2, 3, true);
    grid.setBlocked(3, 2, true);
    expect(isSegmentCollisionFree(grid, { x: 2, y: 2 }, { x: 3, y: 3 })).toBe(false);
    expect(isSegmentCollisionFree(grid, { x: 1, y: 1 }, { x: 4, y: 1 })).toBe(true);
  });
});
