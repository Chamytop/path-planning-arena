import { describe, expect, it } from 'vitest';
import { validateGridPath } from '../src/core/environment/collision';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';
import { AStarPlanner, DEFAULT_ASTAR_CONFIG } from '../src/core/planners/astar';
import {
  DEFAULT_DSTAR_LITE_CONFIG,
  DStarLitePlanner,
} from '../src/core/planners/dstarLite';
import { buildPresetGrid, type PresetId } from '../src/core/presets/maps';
import { SeededRandom } from '../src/core/structures/prng';
import type { Connectivity, HeuristicType } from '../src/core/types';

function solveFreshAStar(
  grid: OccupancyGrid,
  start: { x: number; y: number },
  connectivity: Connectivity,
  heuristic: HeuristicType,
  allowCornerCutting = false,
) {
  const clone = grid.clone();
  clone.setStart(start.x, start.y);
  const astar = new AStarPlanner();
  astar.init(clone, {
    ...DEFAULT_ASTAR_CONFIG,
    connectivity,
    heuristic,
    weight: 1.0,
    allowCornerCutting,
  });
  return astar.solve();
}

describe('DStarLitePlanner', () => {
  it('matches A* (weight = 1.0) optimal path length on presets in both 4-way and 8-way', () => {
    const presets: PresetId[] = ['open_field', 'u_trap', 'dense_maze', 'dynamic_warehouse'];
    const configs: Array<{ connectivity: Connectivity; heuristic: HeuristicType }> = [
      { connectivity: 4, heuristic: 'manhattan' },
      { connectivity: 8, heuristic: 'octile' },
    ];

    for (const presetId of presets) {
      for (const cfg of configs) {
        const grid = buildPresetGrid(presetId);

        const dstar = new DStarLitePlanner();
        dstar.init(grid, {
          ...DEFAULT_DSTAR_LITE_CONFIG,
          connectivity: cfg.connectivity,
          heuristic: cfg.heuristic,
        });
        const dSnap = dstar.solve();

        const aSnap = solveFreshAStar(grid, grid.start, cfg.connectivity, cfg.heuristic, false);

        expect(dSnap.status, `${presetId} ${cfg.connectivity}-way`).toBe('found');
        expect(dSnap.plannerId).toBe('dstar_lite');
        expect(dSnap.path[0]).toEqual(grid.start);
        expect(dSnap.path[dSnap.path.length - 1]).toEqual(grid.goal);
        expect(validateGridPath(grid, dSnap.path, false).valid, `${presetId} valid`).toBe(true);
        expect(dSnap.metrics.collisionFree).toBe(true);
        expect(
          dSnap.metrics.pathLength,
          `${presetId} ${cfg.connectivity}-way length`,
        ).toBeCloseTo(aSnap.metrics.pathLength, 6);
      }
    }
  });

  it('matches between step-by-step execution and instant solve()', () => {
    const grid = buildPresetGrid('u_trap');

    const stepped = new DStarLitePlanner();
    stepped.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    let stepSnap = stepped.getSnapshot();
    while (stepSnap.status !== 'found' && stepSnap.status !== 'no_path') {
      stepSnap = stepped.step();
    }

    const instant = new DStarLitePlanner();
    instant.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    const instantSnap = instant.solve();

    expect(stepSnap.status).toBe('found');
    expect(stepSnap.status).toBe(instantSnap.status);
    expect(stepSnap.metrics.pathLength).toBeCloseTo(instantSnap.metrics.pathLength, 6);
    expect(stepSnap.metrics.nodesExpanded).toBe(instantSnap.metrics.nodesExpanded);
    expect(stepSnap.path).toEqual(instantSnap.path);
  });

  it('replans incrementally on dynamic_warehouse and expands fewer nodes than fresh A*', () => {
    const grid = buildPresetGrid('dynamic_warehouse');
    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    let snap = dstar.solve();
    expect(snap.status).toBe('found');

    // Advance the robot several cells along the initial path
    const stepsToAdvance = 5;
    for (let i = 0; i < stepsToAdvance; i++) {
      snap = dstar.advanceRobot();
    }
    expect(snap.status).toBe('found');
    const robot = snap.robotCell!;
    expect(robot).toEqual(snap.path[0]);
    expect(snap.path.length).toBeGreaterThan(6);

    // Place a small local obstacle directly on the remaining path
    const blockCell = snap.path[4];
    snap = dstar.applyObstacleChange(blockCell.x, blockCell.y, true);

    expect(snap.status).toBe('found');
    expect(snap.narration.kind).toBe('dstar_replan');
    expect(snap.dstarStats).toBeDefined();
    expect(snap.dstarStats!.replanCount).toBe(1);
    expect(snap.dstarStats!.lastReplanNodes).toBeLessThan(
      snap.dstarStats!.lastAStarBaselineNodes,
    );
    expect(snap.dstarStats!.totalReplanNodes).toBe(snap.dstarStats!.lastReplanNodes);
    expect(snap.metrics.replanMs).toBe(snap.dstarStats!.lastReplanMs);
    expect(snap.recalculatedCells!.length).toBeGreaterThan(0);

    // Verify optimality and collision-freedom against fresh A* from robotCell
    const updatedGrid = dstar.getGrid();
    expect(updatedGrid.isBlocked(blockCell.x, blockCell.y)).toBe(true);
    expect(validateGridPath(updatedGrid, snap.path, false).valid).toBe(true);
    expect(snap.path[0]).toEqual(robot);
    expect(snap.path[snap.path.length - 1]).toEqual(grid.goal);

    const freshAStar = solveFreshAStar(updatedGrid, robot, 8, 'octile', false);
    expect(freshAStar.status).toBe('found');
    expect(snap.metrics.pathLength).toBeCloseTo(freshAStar.metrics.pathLength, 6);
  });

  it('replans incrementally on open_field when an obstacle blocks the path ahead', () => {
    const grid = buildPresetGrid('open_field');
    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    let snap = dstar.solve();

    for (let i = 0; i < 4; i++) {
      snap = dstar.advanceRobot();
    }
    const robot = snap.robotCell!;
    const blockCell = snap.path[3];
    snap = dstar.applyObstacleChange(blockCell.x, blockCell.y, true);

    expect(snap.status).toBe('found');
    expect(validateGridPath(dstar.getGrid(), snap.path, false).valid).toBe(true);
    expect(snap.dstarStats!.replanCount).toBe(1);

    const freshAStar = solveFreshAStar(dstar.getGrid(), robot, 8, 'octile', false);
    expect(snap.metrics.pathLength).toBeCloseTo(freshAStar.metrics.pathLength, 6);
  });

  it('replans incrementally on dense_maze with fewer nodes than fresh A*', () => {
    const grid = buildPresetGrid('dense_maze');
    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    let snap = dstar.solve();

    for (let i = 0; i < 6; i++) {
      snap = dstar.advanceRobot();
    }
    const robot = snap.robotCell!;
    const blockCell = snap.path[4];
    snap = dstar.applyObstacleChange(blockCell.x, blockCell.y, true);

    expect(snap.status).toBe('found');
    expect(validateGridPath(dstar.getGrid(), snap.path, false).valid).toBe(true);
    expect(snap.dstarStats!.lastReplanNodes).toBeLessThan(
      snap.dstarStats!.lastAStarBaselineNodes,
    );

    const freshAStar = solveFreshAStar(dstar.getGrid(), robot, 8, 'octile', false);
    expect(snap.metrics.pathLength).toBeCloseTo(freshAStar.metrics.pathLength, 6);
  });

  it('updates to a shorter optimal path matching A* when an obstacle is removed', () => {
    const grid = new OccupancyGrid(20, 11);
    grid.setStart(2, 5);
    grid.setGoal(17, 5);
    // Vertical wall blocking the direct horizontal corridor
    grid.fillRect(10, 1, 10, 9, true);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    const detourSnap = dstar.solve();
    expect(detourSnap.status).toBe('found');
    const detourLength = detourSnap.metrics.pathLength;
    expect(detourLength).toBeGreaterThan(15);

    // Punch a direct shortcut right through the middle of the wall
    const shortcutSnap = dstar.applyObstacleChange(10, 5, false);
    expect(shortcutSnap.status).toBe('found');
    expect(shortcutSnap.metrics.pathLength).toBeLessThan(detourLength);

    const freshAStar = solveFreshAStar(dstar.getGrid(), grid.start, 8, 'octile', false);
    expect(shortcutSnap.metrics.pathLength).toBeCloseTo(freshAStar.metrics.pathLength, 6);
    expect(validateGridPath(dstar.getGrid(), shortcutSnap.path, false).valid).toBe(true);
    expect(shortcutSnap.metrics.pathLength).toBeCloseTo(15, 6);
  });

  it('handles corner-cutting constraints identically to A* on dynamic updates', () => {
    const grid = new OccupancyGrid(8, 8);
    grid.setStart(2, 2);
    grid.setGoal(5, 5);
    grid.setBlocked(3, 4, true);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, { ...DEFAULT_DSTAR_LITE_CONFIG, allowCornerCutting: false });
    let snap = dstar.solve();
    expect(snap.status).toBe('found');
    const before = solveFreshAStar(grid, grid.start, 8, 'octile', false);
    expect(snap.metrics.pathLength).toBeCloseTo(before.metrics.pathLength, 6);

    // Adding (4, 3) closes the diagonal pinch between (3, 3) and (4, 4)
    snap = dstar.applyObstacleChange(4, 3, true);
    expect(snap.status).toBe('found');
    const updatedGrid = dstar.getGrid();
    expect(validateGridPath(updatedGrid, snap.path, false).valid).toBe(true);
    const afterBlock = solveFreshAStar(updatedGrid, grid.start, 8, 'octile', false);
    expect(snap.metrics.pathLength).toBeCloseTo(afterBlock.metrics.pathLength, 6);

    // Removing (4, 3) re-opens the diagonal transition
    snap = dstar.applyObstacleChange(4, 3, false);
    expect(snap.status).toBe('found');
    expect(validateGridPath(dstar.getGrid(), snap.path, false).valid).toBe(true);
    expect(snap.metrics.pathLength).toBeCloseTo(before.metrics.pathLength, 6);
  });

  it('returns no_path and empty path when the robot is completely walled off', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(2, 2);
    grid.setGoal(7, 7);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    let snap = dstar.solve();
    expect(snap.status).toBe('found');

    // Surround the robot cell completely (8-neighborhood ring)
    const ring = [
      [1, 1],
      [2, 1],
      [3, 1],
      [1, 2],
      [3, 2],
      [1, 3],
      [2, 3],
      [3, 3],
    ];
    for (const [x, y] of ring) {
      snap = dstar.applyObstacleChange(x, y, true);
    }

    expect(snap.status).toBe('no_path');
    expect(snap.path).toEqual([]);
    expect(snap.metrics.collisionFree).toBe(false);

    // Opening one cell in the ring restores a valid optimal path
    snap = dstar.applyObstacleChange(3, 2, false);
    expect(snap.status).toBe('found');
    expect(validateGridPath(dstar.getGrid(), snap.path, false).valid).toBe(true);
    const freshAStar = solveFreshAStar(dstar.getGrid(), grid.start, 8, 'octile', false);
    expect(snap.metrics.pathLength).toBeCloseTo(freshAStar.metrics.pathLength, 6);
  });

  it('protects robotCell and goal from being blocked and clones getGrid()', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(2, 2);
    grid.setGoal(7, 7);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    dstar.solve();
    const afterAdvance = dstar.advanceRobot();
    const robot = afterAdvance.robotCell!;

    const blockRobot = dstar.applyObstacleChange(robot.x, robot.y, true);
    expect(blockRobot.status).toBe('found');
    expect(blockRobot.dstarStats!.replanCount).toBe(0);

    const blockGoal = dstar.applyObstacleChange(grid.goal.x, grid.goal.y, true);
    expect(blockGoal.status).toBe('found');
    expect(blockGoal.dstarStats!.replanCount).toBe(0);

    // Mutating the returned clone must not corrupt planner internals
    const leaked = dstar.getGrid();
    leaked.setBlocked(5, 5, true);
    expect(dstar.getGrid().isBlocked(5, 5)).toBe(false);
  });

  it('inspects cell state, g, h, f, and parent consistently', () => {
    const grid = new OccupancyGrid(10, 10);
    grid.setStart(1, 1);
    grid.setGoal(6, 1);
    grid.setBlocked(3, 5, true);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
    dstar.solve();

    const goalInfo = dstar.inspectCell(6, 1);
    expect(goalInfo).not.toBeNull();
    expect(goalInfo?.state).toBe('goal');
    expect(goalInfo?.g).toBeCloseTo(0, 6);
    expect(goalInfo?.h).toBeCloseTo(5, 6);
    expect(goalInfo?.f).toBeCloseTo(5, 6);

    const startInfo = dstar.inspectCell(1, 1);
    expect(startInfo).not.toBeNull();
    expect(startInfo?.state).toBe('start');
    expect(startInfo?.g).toBeCloseTo(5, 6);
    expect(startInfo?.h).toBeCloseTo(0, 6);
    expect(startInfo?.f).toBeCloseTo(5, 6);
    expect(startInfo?.parent).toEqual({ x: 2, y: 1 });

    const obsInfo = dstar.inspectCell(3, 5);
    expect(obsInfo?.state).toBe('obstacle');
    expect(obsInfo?.h).toBeNull();
    expect(obsInfo?.g).toBeNull();
    expect(obsInfo?.f).toBeNull();
  });

  it('maintains exact optimality and status parity with A* across heavy dynamic fuzzing', () => {
    const rng = new SeededRandom(2026);
    const configs: Array<{
      connectivity: Connectivity;
      heuristic: HeuristicType;
      allowCornerCutting: boolean;
    }> = [
      { connectivity: 4, heuristic: 'manhattan', allowCornerCutting: false },
      { connectivity: 8, heuristic: 'octile', allowCornerCutting: false },
      { connectivity: 8, heuristic: 'octile', allowCornerCutting: true },
    ];

    for (const cfg of configs) {
      const grid = new OccupancyGrid(14, 10);
      grid.setStart(1, 1);
      grid.setGoal(12, 8);
      for (let y = 0; y < grid.height; y++) {
        for (let x = 0; x < grid.width; x++) {
          if (!grid.isStart(x, y) && !grid.isGoal(x, y) && rng.next() < 0.22) {
            grid.setBlocked(x, y, true);
          }
        }
      }

      const dstar = new DStarLitePlanner();
      dstar.init(grid, cfg);
      let snap = dstar.solve();

      for (let op = 0; op < 120; op++) {
        if (rng.next() < 0.25 && snap.status === 'found' && snap.path.length >= 2) {
          snap = dstar.advanceRobot();
        } else {
          snap = dstar.applyObstacleChange(
            rng.int(0, grid.width - 1),
            rng.int(0, grid.height - 1),
            rng.next() < 0.55,
          );
        }

        const robot = snap.robotCell!;
        if (robot.x === grid.goal.x && robot.y === grid.goal.y) {
          expect(snap.status).toBe('found');
          expect(snap.metrics.pathLength).toBeCloseTo(0, 6);
          break;
        }

        const updated = dstar.getGrid();
        const fresh = solveFreshAStar(
          updated,
          robot,
          cfg.connectivity,
          cfg.heuristic,
          cfg.allowCornerCutting,
        );
        expect(snap.status, `cfg=${cfg.connectivity}/${cfg.allowCornerCutting} op=${op}`).toBe(
          fresh.status,
        );
        if (snap.status === 'found') {
          expect(validateGridPath(updated, snap.path, cfg.allowCornerCutting).valid).toBe(true);
          expect(snap.metrics.pathLength).toBeCloseTo(fresh.metrics.pathLength, 6);
        }
      }
    }
  });

  it('regresses floating-point k1-tie heap ordering bugs on dynamic_warehouse', () => {
    // Seeds 4 and 13 previously triggered suboptimal paths / false no_path when
    // heap exact floats disagreed with EPS-tolerant keyLessThan termination checks.
    for (const seed of [4, 13]) {
      const rng = new SeededRandom(seed);
      const grid = buildPresetGrid('dynamic_warehouse');
      const dstar = new DStarLitePlanner();
      dstar.init(grid, DEFAULT_DSTAR_LITE_CONFIG);
      let snap = dstar.solve();

      for (let op = 0; op < 50; op++) {
        const roll = rng.next();
        if (roll < 0.2 && snap.status === 'found' && snap.path.length >= 2) {
          snap = dstar.advanceRobot();
        } else if (roll < 0.65 && snap.status === 'found' && snap.path.length >= 3) {
          const idx = rng.int(1, Math.min(5, snap.path.length - 2));
          const c = snap.path[idx];
          snap = dstar.applyObstacleChange(c.x, c.y, true);
        } else {
          snap = dstar.applyObstacleChange(
            rng.int(0, grid.width - 1),
            rng.int(0, grid.height - 1),
            rng.next() < 0.5,
          );
        }

        const robot = snap.robotCell!;
        if (robot.x === grid.goal.x && robot.y === grid.goal.y) {
          break;
        }
        const updated = dstar.getGrid();
        const fresh = solveFreshAStar(updated, robot, 8, 'octile', false);
        expect(snap.status, `seed=${seed} op=${op}`).toBe(fresh.status);
        if (snap.status === 'found') {
          expect(validateGridPath(updated, snap.path, false).valid).toBe(true);
          expect(snap.metrics.pathLength, `seed=${seed} op=${op}`).toBeCloseTo(
            fresh.metrics.pathLength,
            6,
          );
        }
      }
    }
  });
});
