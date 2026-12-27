import { describe, expect, it } from 'vitest';
import { validateGridPath } from '../src/core/environment/collision';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';
import { AStarPlanner, DEFAULT_ASTAR_CONFIG } from '../src/core/planners/astar';
import { MAP_PRESETS, buildPresetGrid } from '../src/core/presets/maps';

describe('AStarPlanner', () => {
  it('finds exact optimal path on an empty grid (4-way and 8-way)', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(1, 1);
    grid.setGoal(6, 4);

    const planner4 = new AStarPlanner();
    planner4.init(grid, {
      ...DEFAULT_ASTAR_CONFIG,
      connectivity: 4,
      heuristic: 'manhattan',
      weight: 1.0,
    });
    const snap4 = planner4.solve();
    expect(snap4.status).toBe('found');
    expect(snap4.metrics.pathLength).toBeCloseTo(8.0, 6);
    expect(snap4.metrics.collisionFree).toBe(true);

    const planner8 = new AStarPlanner();
    planner8.init(grid, {
      ...DEFAULT_ASTAR_CONFIG,
      connectivity: 8,
      heuristic: 'octile',
      weight: 1.0,
    });
    const snap8 = planner8.solve();
    expect(snap8.status).toBe('found');
    // 3 diagonal moves + 2 horizontal moves
    expect(snap8.metrics.pathLength).toBeCloseTo(3 * Math.SQRT2 + 2, 6);
    expect(snap8.metrics.collisionFree).toBe(true);
  });

  it('prevents corner cutting when allowCornerCutting is false', () => {
    const grid = new OccupancyGrid(8, 8);
    grid.setStart(2, 2);
    grid.setGoal(5, 5);
    grid.setBlocked(3, 4, true);
    grid.setBlocked(4, 3, true);

    const planner = new AStarPlanner();
    planner.init(grid, {
      ...DEFAULT_ASTAR_CONFIG,
      allowCornerCutting: false,
    });
    const snap = planner.solve();
    expect(snap.status).toBe('found');
    expect(validateGridPath(grid, snap.path, false).valid).toBe(true);
  });

  it('solves all 5 built-in presets with collision-free paths', () => {
    for (const preset of MAP_PRESETS) {
      const grid = preset.build();
      const planner = new AStarPlanner();
      planner.init(grid, DEFAULT_ASTAR_CONFIG);
      const snap = planner.solve();

      expect(snap.status, `preset ${preset.id}`).toBe('found');
      expect(snap.path[0]).toEqual(grid.start);
      expect(snap.path[snap.path.length - 1]).toEqual(grid.goal);
      expect(validateGridPath(grid, snap.path, false).valid, `valid path ${preset.id}`).toBe(true);
    }
  });

  it('returns no_path when the goal is completely walled off', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(1, 1);
    grid.setGoal(8, 8);
    grid.fillRect(0, 5, 9, 5, true);

    const planner = new AStarPlanner();
    planner.init(grid, DEFAULT_ASTAR_CONFIG);
    const snap = planner.solve();
    expect(snap.status).toBe('no_path');
    expect(snap.path).toEqual([]);
    expect(snap.narration.kind).toBe('no_path');
  });

  it('matches between step-by-step execution and instant solve()', () => {
    const grid = buildPresetGrid('u_trap');

    const stepPlanner = new AStarPlanner();
    stepPlanner.init(grid, DEFAULT_ASTAR_CONFIG);
    let stepSnap = stepPlanner.getSnapshot();
    while (stepSnap.status !== 'found' && stepSnap.status !== 'no_path') {
      stepSnap = stepPlanner.step();
    }

    const solvePlanner = new AStarPlanner();
    solvePlanner.init(grid, DEFAULT_ASTAR_CONFIG);
    const solveSnap = solvePlanner.solve();

    expect(stepSnap.status).toBe(solveSnap.status);
    expect(stepSnap.path).toEqual(solveSnap.path);
    expect(stepSnap.metrics.nodesExpanded).toBe(solveSnap.metrics.nodesExpanded);
    expect(stepSnap.metrics.pathLength).toBeCloseTo(solveSnap.metrics.pathLength, 6);
  });

  it('expands fewer or equal nodes with Weighted A* and reports consistent g/h/f inspection', () => {
    const grid = buildPresetGrid('u_trap');

    const optimal = new AStarPlanner();
    optimal.init(grid, { ...DEFAULT_ASTAR_CONFIG, weight: 1.0 });
    const optSnap = optimal.solve();

    const weighted = new AStarPlanner();
    weighted.init(grid, { ...DEFAULT_ASTAR_CONFIG, weight: 2.0 });
    const wSnap = weighted.solve();

    expect(wSnap.status).toBe('found');
    expect(wSnap.metrics.nodesExpanded).toBeLessThanOrEqual(optSnap.metrics.nodesExpanded);

    const goalInfo = weighted.inspectCell(grid.goal.x, grid.goal.y);
    expect(goalInfo).not.toBeNull();
    expect(goalInfo?.state).toBe('goal');
    expect(goalInfo?.g).not.toBeNull();
    expect(goalInfo?.h).toBeCloseTo(0, 6);
    expect(goalInfo?.f).toBeCloseTo((goalInfo?.g as number) + 2.0 * (goalInfo?.h as number), 6);
  });
});
