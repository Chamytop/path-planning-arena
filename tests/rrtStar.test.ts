import { describe, expect, it } from 'vitest';
import { isSegmentCollisionFree } from '../src/core/environment/collision';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';
import { DEFAULT_RRT_STAR_CONFIG, RRTStarPlanner } from '../src/core/planners/rrtStar';
import { buildPresetGrid, type PresetId } from '../src/core/presets/maps';

function expectAllSegmentsCollisionFree(
  grid: OccupancyGrid,
  path: Array<{ x: number; y: number }>,
  label: string,
): void {
  expect(path.length, `${label} path should have at least 2 points`).toBeGreaterThanOrEqual(2);
  for (let i = 1; i < path.length; i++) {
    expect(
      isSegmentCollisionFree(grid, path[i - 1], path[i], 0.1),
      `${label} segment ${i - 1} -> ${i} should be collision-free`,
    ).toBe(true);
  }
}

describe('RRTStarPlanner', () => {
  it('is deterministic for an identical seed', () => {
    const grid = buildPresetGrid('open_field');
    const config = { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 400, seed: 1234 };

    const p1 = new RRTStarPlanner();
    p1.init(grid, config);
    const s1 = p1.solve();

    const p2 = new RRTStarPlanner();
    p2.init(grid, config);
    const s2 = p2.solve();

    expect(s1.plannerId).toBe('rrt_star');
    expect(s1.status).toBe(s2.status);
    expect(s1.metrics.nodesExpanded).toBe(s2.metrics.nodesExpanded);
    expect(s1.continuousPath).toEqual(s2.continuousPath);
    expect(s1.metrics.pathLength).toBeCloseTo(s2.metrics.pathLength, 10);
    expect(s1.treeEdges?.length).toBe(s2.treeEdges?.length);
  });

  it('diverges across different seeds', () => {
    const grid = buildPresetGrid('open_field');

    const p1 = new RRTStarPlanner();
    p1.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 300, seed: 11 });
    const s1 = p1.solve();

    const p2 = new RRTStarPlanner();
    p2.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 300, seed: 99 });
    const s2 = p2.solve();

    const sameNodes = s1.metrics.nodesExpanded === s2.metrics.nodesExpanded;
    const sameLength = Math.abs(s1.metrics.pathLength - s2.metrics.pathLength) < 1e-6;
    const sameEdges =
      s1.treeEdges?.length === s2.treeEdges?.length &&
      s1.treeEdges?.every(
        (e, i) =>
          Math.abs(e.to.x - (s2.treeEdges?.[i].to.x ?? NaN)) < 1e-9 &&
          Math.abs(e.to.y - (s2.treeEdges?.[i].to.y ?? NaN)) < 1e-9,
      );

    expect(sameNodes && sameLength && sameEdges).toBe(false);
  });

  it('solves open_field, u_trap, and dynamic_warehouse with 100% collision-free continuous segments', () => {
    const presets: PresetId[] = ['open_field', 'u_trap', 'dynamic_warehouse'];

    for (const presetId of presets) {
      const grid = buildPresetGrid(presetId);
      const planner = new RRTStarPlanner();
      planner.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, seed: 42 });
      const snap = planner.solve();

      expect(snap.status, `preset ${presetId}`).toBe('found');
      expect(snap.metrics.collisionFree, `collisionFree ${presetId}`).toBe(true);
      expect(snap.continuousPath).toBeDefined();
      const continuous = snap.continuousPath ?? [];
      expect(continuous[0]).toEqual(grid.start);
      expect(continuous[continuous.length - 1]).toEqual(grid.goal);
      expectAllSegmentsCollisionFree(grid, continuous, presetId);

      // Derived discrete path begins at start and ends at goal
      expect(snap.path[0]).toEqual(grid.start);
      expect(snap.path[snap.path.length - 1]).toEqual(grid.goal);
      expect(snap.treeEdges?.length).toBe(snap.metrics.nodesExpanded - 1);
      expect(snap.metrics.openSetSize).toBe(0);
      expect(snap.narration.kind).toBe('found');
    }
  });

  it('keeps running before maxIterations and improves or maintains solution cost via rewiring', () => {
    const grid = buildPresetGrid('open_field');
    const planner = new RRTStarPlanner();
    const config = { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 800, seed: 42 };
    planner.init(grid, config);

    let firstSolutionLength: number | null = null;
    let firstSolutionStep = -1;
    let rewireEvents = 0;

    let snap = planner.getSnapshot();
    expect(snap.status).toBe('idle');
    expect(snap.narration.kind).toBe('init');

    while (snap.status !== 'found' && snap.status !== 'no_path') {
      snap = planner.step();
      if (snap.narration.kind === 'rrt_rewire') {
        rewireEvents++;
        expect((snap.rewiredEdges ?? []).length).toBeGreaterThan(0);
        expect(snap.narration.rewireCount).toBe(snap.rewiredEdges?.length);
      }

      if (firstSolutionLength === null && (snap.continuousPath?.length ?? 0) > 0) {
        firstSolutionLength = snap.metrics.pathLength;
        firstSolutionStep = snap.narration.stepNumber;
        // Must still be running if iterations < maxIterations
        if (firstSolutionStep < config.maxIterations) {
          expect(snap.status).toBe('running');
        }
      }
    }

    expect(snap.status).toBe('found');
    expect(firstSolutionLength).not.toBeNull();
    expect(rewireEvents).toBeGreaterThan(0);
    expect(snap.metrics.pathLength).toBeLessThanOrEqual((firstSolutionLength as number) + 1e-9);
    expect(planner.getFirstSolutionCost()).not.toBeNull();
    expect(planner.getBestSolutionCost()).toBeCloseTo(snap.metrics.pathLength, 6);
  });

  it('returns no_path on a completely walled-off map', () => {
    const grid = new OccupancyGrid(20, 20);
    grid.setStart(2, 10);
    grid.setGoal(17, 10);
    grid.fillRect(10, 0, 10, 19, true);

    const planner = new RRTStarPlanner();
    planner.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 300, seed: 42 });
    const snap = planner.solve();

    expect(snap.status).toBe('no_path');
    expect(snap.continuousPath).toEqual([]);
    expect(snap.path).toEqual([]);
    expect(snap.metrics.collisionFree).toBe(false);
    expect(snap.narration.kind).toBe('no_path');
  });

  it('returns valid inspectCell data for start, obstacle, goal, and out-of-bounds', () => {
    const grid = buildPresetGrid('open_field');
    const planner = new RRTStarPlanner();
    planner.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 500, seed: 42 });
    const snap = planner.solve();

    expect(snap.status).toBe('found');

    const startInfo = planner.inspectCell(grid.start.x, grid.start.y);
    expect(startInfo).not.toBeNull();
    expect(startInfo?.state).toBe('start');
    expect(startInfo?.g).toBe(0);
    expect(startInfo?.h).toBeCloseTo(
      Math.hypot(grid.goal.x - grid.start.x, grid.goal.y - grid.start.y),
      6,
    );
    expect(startInfo?.f).toBeCloseTo(startInfo?.h ?? NaN, 6);
    expect(startInfo?.parent).toBeNull();

    // (14, 5) is an obstacle in open_field
    const obsInfo = planner.inspectCell(14, 5);
    expect(obsInfo).not.toBeNull();
    expect(obsInfo?.state).toBe('obstacle');
    expect(obsInfo?.g).toBeNull();
    expect(obsInfo?.h).toBeNull();
    expect(obsInfo?.f).toBeNull();
    expect(obsInfo?.parent).toBeNull();

    const goalInfo = planner.inspectCell(grid.goal.x, grid.goal.y);
    expect(goalInfo).not.toBeNull();
    expect(goalInfo?.state).toBe('goal');
    expect(goalInfo?.g).toBeCloseTo(snap.metrics.pathLength, 6);
    expect(goalInfo?.h).toBe(0);
    expect(goalInfo?.f).toBeCloseTo(snap.metrics.pathLength, 6);
    expect(goalInfo?.parent).not.toBeNull();

    expect(planner.inspectCell(-1, 0)).toBeNull();
    expect(planner.inspectCell(grid.width, 0)).toBeNull();
  });

  it('keeps all sampled nodes strictly within continuous grid bounds', () => {
    const grid = buildPresetGrid('open_field');
    const planner = new RRTStarPlanner();
    planner.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, maxIterations: 300, seed: 7 });
    const snap = planner.solve();

    for (const edge of snap.treeEdges ?? []) {
      for (const pt of [edge.from, edge.to]) {
        expect(pt.x).toBeGreaterThanOrEqual(-0.45);
        expect(pt.x).toBeLessThanOrEqual(grid.width - 0.55);
        expect(pt.y).toBeGreaterThanOrEqual(-0.45);
        expect(pt.y).toBeLessThanOrEqual(grid.height - 0.55);
      }
    }
    expect(snap.sampleRadius).toBe(DEFAULT_RRT_STAR_CONFIG.rewireRadius);
  });
});
