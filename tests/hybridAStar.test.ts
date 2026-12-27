import { describe, expect, it } from 'vitest';
import { OccupancyGrid } from '../src/core/environment/occupancyGrid';
import {
  DEFAULT_VEHICLE,
  computeHolonomicHeuristicGrid,
  computeMinTurnRadius,
  degToRad,
  getVehicleCorners,
  isPoseCollisionFree,
  normalizeAngle,
  radToDeg,
  stepBicycle,
} from '../src/core/kinematics/bicycle';
import {
  DEFAULT_HYBRID_ASTAR_CONFIG,
  HybridAStarPlanner,
} from '../src/core/planners/hybridAStar';
import { buildPresetGrid } from '../src/core/presets/maps';

describe('Ackermann bicycle kinematics', () => {
  it('normalizeAngle always returns angles in [-pi, pi)', () => {
    const cases = [
      0,
      Math.PI,
      -Math.PI,
      -Math.PI - 1e-16,
      Math.PI + 1e-12,
      3 * Math.PI,
      -5 * Math.PI,
      7.25 * Math.PI,
      -7.25 * Math.PI,
      1e-15,
      -1e-15,
    ];
    for (const angle of cases) {
      const norm = normalizeAngle(angle);
      expect(norm).toBeGreaterThanOrEqual(-Math.PI);
      expect(norm).toBeLessThan(Math.PI);
      expect(Math.cos(norm)).toBeCloseTo(Math.cos(angle), 10);
      expect(Math.sin(norm)).toBeCloseTo(Math.sin(angle), 10);
    }
    expect(normalizeAngle(Math.PI)).toBe(-Math.PI);
    expect(normalizeAngle(-Math.PI)).toBe(-Math.PI);
  });

  it('converts degrees/radians and computes minimum turning radius', () => {
    expect(degToRad(180)).toBeCloseTo(Math.PI, 12);
    expect(radToDeg(Math.PI / 2)).toBeCloseTo(90, 12);
    const expectedR = DEFAULT_VEHICLE.wheelbase / Math.tan(DEFAULT_VEHICLE.maxSteerRad);
    expect(computeMinTurnRadius(DEFAULT_VEHICLE)).toBeCloseTo(expectedR, 12);
    expect(computeMinTurnRadius({ ...DEFAULT_VEHICLE, maxSteerRad: 0 })).toBe(Infinity);
  });

  it('stepBicycle produces expected arc geometry and respects max curvature', () => {
    const start = { x: 5, y: 5, theta: 0 };
    const stepLen = 1.4;
    const substeps = 6;
    const maxCurvature = 1 / computeMinTurnRadius(DEFAULT_VEHICLE);

    // Straight forward
    const straight = stepBicycle(start, 0, stepLen, DEFAULT_VEHICLE.wheelbase, substeps);
    expect(straight).toHaveLength(substeps);
    expect(straight[substeps - 1].x).toBeCloseTo(start.x + stepLen, 10);
    expect(straight[substeps - 1].y).toBeCloseTo(start.y, 10);
    expect(straight[substeps - 1].theta).toBeCloseTo(0, 10);

    // Straight reverse
    const straightRev = stepBicycle(start, 0, -stepLen, DEFAULT_VEHICLE.wheelbase, substeps);
    expect(straightRev[substeps - 1].x).toBeCloseTo(start.x - stepLen, 10);
    expect(straightRev[substeps - 1].y).toBeCloseTo(start.y, 10);

    // Full left & right turns (forward and reverse)
    const steerAngles = [-DEFAULT_VEHICLE.maxSteerRad, 0.5 * DEFAULT_VEHICLE.maxSteerRad, DEFAULT_VEHICLE.maxSteerRad];
    for (const dir of [1, -1]) {
      for (const steer of steerAngles) {
        const arc = stepBicycle(start, steer, dir * stepLen, DEFAULT_VEHICLE.wheelbase, substeps);
        expect(arc).toHaveLength(substeps);

        let prev = start;
        for (const p of arc) {
          const ds = Math.hypot(p.x - prev.x, p.y - prev.y);
          const dTheta = Math.abs(normalizeAngle(p.theta - prev.theta));
          expect(ds).toBeCloseTo(stepLen / substeps, 10);
          expect(dTheta / ds).toBeLessThanOrEqual(maxCurvature + 1e-6);
          prev = p;
        }

        const totalHeadingChange = normalizeAngle(arc[substeps - 1].theta - start.theta);
        const expectedHeadingChange = (dir * stepLen / DEFAULT_VEHICLE.wheelbase) * Math.tan(steer);
        expect(totalHeadingChange).toBeCloseTo(expectedHeadingChange, 10);
      }
    }
  });

  it('getVehicleCorners centers the footprint around pose in [FL, FR, RR, RL] order', () => {
    const pose = { x: 10, y: 8, theta: 0 };
    const corners = getVehicleCorners(pose, DEFAULT_VEHICLE);
    expect(corners).toHaveLength(4);
    const hl = DEFAULT_VEHICLE.length / 2;
    const hw = DEFAULT_VEHICLE.width / 2;

    expect(corners[0].x).toBeCloseTo(10 + hl, 10);
    expect(corners[0].y).toBeCloseTo(8 + hw, 10);
    expect(corners[1].x).toBeCloseTo(10 + hl, 10);
    expect(corners[1].y).toBeCloseTo(8 - hw, 10);
    expect(corners[2].x).toBeCloseTo(10 - hl, 10);
    expect(corners[2].y).toBeCloseTo(8 - hw, 10);
    expect(corners[3].x).toBeCloseTo(10 - hl, 10);
    expect(corners[3].y).toBeCloseTo(8 + hw, 10);

    // Average of corners equals pose center even when rotated
    const rotCorners = getVehicleCorners({ x: 10, y: 8, theta: degToRad(37) }, DEFAULT_VEHICLE);
    const cx = rotCorners.reduce((s, c) => s + c.x, 0) / 4;
    const cy = rotCorners.reduce((s, c) => s + c.y, 0) / 4;
    expect(cx).toBeCloseTo(10, 10);
    expect(cy).toBeCloseTo(8, 10);
  });

  it('isPoseCollisionFree detects a rotated OBB clipping a nearby obstacle cell', () => {
    const grid = new OccupancyGrid(12, 12);
    // Vehicle length = 1.8 (half = 0.9), width = 1.1 (half = 0.55).
    // At pose (5, 5, theta = 0): x in [4.1, 5.9], y in [4.45, 5.55].
    // Obstacle cell (6, 6) occupies [5.5, 6.5] x [5.5, 6.5].
    // Wait: at theta = 0, front-left corner is (5.9, 5.55) which slightly enters (6,6)!
    // Place obstacle at (6, 6) and shift vehicle slightly to (4.9, 4.9):
    //   theta = 0: front-left corner (5.8, 5.45) -> inside cell (6, 5) NOT (6, 6)
    //   Actually put obstacle at (6, 6) and pose at (5.0, 5.0) with a slightly smaller offset:
    //   Better: put pose at (5.0, 5.0) and obstacle at (6, 6), test theta=0 vs theta=45 deg.
    //   Let's check exact coordinates with pose (5.0, 5.0):
    //     theta = 0: corners at x in [4.1, 5.9], y in [4.45, 5.55] -> (6,6) corner (5.5, 5.5) IS clipped!
    //   Use pose (5.0, 4.8) and obstacle (6, 6):
    //     theta = 0: max x = 5.9, max y = 5.35 < 5.5 -> CLEAR of (6, 6)!
    //     theta = 45°: front corner (hl*cos45 - (-hw)*sin45, hl*sin45 + (-hw)*cos45)
    //                  (0.9*0.7071 + 0.55*0.7071 = 1.025 -> x = 6.025, y = 5.825? No, check front-left:
    //                  u = +0.9, v = +0.55 -> dx = 0.247, dy = 1.025 -> y = 5.825;
    //                  u = +0.9, v = -0.55 -> dx = 1.025, dy = 0.247;
    //                  Wait at theta = 45°, u = +0.9, v = 0 -> dx = 0.636, dy = 0.636 -> (5.636, 5.436)
    //                  At theta = 50°: u = +0.9, v = 0 -> dx = 0.578, dy = 0.689 -> (5.578, 5.489)
    //                  At theta = 55°: u = +0.9, v = 0 -> dx = 0.516, dy = 0.737 -> (5.516, 5.537) -> INSIDE (6, 6)!
    grid.setBlocked(6, 6, true);
    const poseBase = { x: 5.0, y: 4.8, theta: 0 };
    expect(isPoseCollisionFree(grid, poseBase, DEFAULT_VEHICLE)).toBe(true);
    expect(isPoseCollisionFree(grid, { ...poseBase, theta: degToRad(55) }, DEFAULT_VEHICLE)).toBe(false);

    // Boundary clipping check
    expect(isPoseCollisionFree(grid, { x: 0, y: 5, theta: 0 }, DEFAULT_VEHICLE)).toBe(false);
    expect(isPoseCollisionFree(grid, { x: 1, y: 5, theta: 0 }, DEFAULT_VEHICLE)).toBe(true);
  });

  it('computeHolonomicHeuristicGrid computes obstacle-aware 2D distances without corner cutting', () => {
    const grid = new OccupancyGrid(8, 8);
    grid.setStart(1, 1);
    grid.setGoal(6, 1);
    // Vertical wall forcing detour around y = 4
    grid.fillRect(3, 0, 3, 3, true);

    const h = computeHolonomicHeuristicGrid(grid);
    expect(h[grid.index(6, 1)]).toBe(0);
    expect(h[grid.index(3, 2)]).toBe(Infinity);
    // Detour around wall must exceed straight-line distance of 5
    expect(h[grid.index(1, 1)]).toBeGreaterThan(5);
    expect(Number.isFinite(h[grid.index(1, 1)])).toBe(true);
  });
});

describe('HybridAStarPlanner', () => {
  it('solves open_field, u_trap, and dynamic_warehouse quickly with OBB collision-free paths', () => {
    const presets = ['open_field', 'u_trap', 'dynamic_warehouse'] as const;
    const maxCurvature = 1 / computeMinTurnRadius(DEFAULT_HYBRID_ASTAR_CONFIG.vehicle);

    for (const presetId of presets) {
      const grid = buildPresetGrid(presetId);
      const planner = new HybridAStarPlanner();
      planner.init(grid, DEFAULT_HYBRID_ASTAR_CONFIG);

      const t0 = performance.now();
      const snap = planner.solve();
      const wallMs = performance.now() - t0;

      expect(snap.plannerId).toBe('hybrid_astar');
      expect(snap.status).toBe('found');
      expect(wallMs).toBeLessThan(2000);
      expect(snap.metrics.collisionFree).toBe(true);
      expect(snap.posePath).toBeDefined();
      expect(snap.continuousPath).toBeDefined();
      expect(snap.path.length).toBeGreaterThan(1);

      const posePath = snap.posePath!;
      expect(posePath.length).toBe(snap.continuousPath!.length);

      // Verify every single pose in posePath is OBB collision-free
      for (const pose of posePath) {
        expect(isPoseCollisionFree(grid, pose, DEFAULT_HYBRID_ASTAR_CONFIG.vehicle)).toBe(true);
      }

      // Verify curvature constraint between consecutive substep poses
      for (let i = 1; i < posePath.length; i++) {
        const prev = posePath[i - 1];
        const curr = posePath[i];
        const ds = Math.hypot(curr.x - prev.x, curr.y - prev.y);
        if (ds > 1e-6) {
          const dTheta = Math.abs(normalizeAngle(curr.theta - prev.theta));
          expect(dTheta / ds).toBeLessThanOrEqual(maxCurvature + 1e-5);
        }
      }

      // Verify goal position and heading tolerances
      const finalPose = posePath[posePath.length - 1];
      const goal = grid.goal;
      expect(Math.hypot(finalPose.x - goal.x, finalPose.y - goal.y)).toBeLessThanOrEqual(
        DEFAULT_HYBRID_ASTAR_CONFIG.goalPosTolerance + 1e-6,
      );
      expect(
        Math.abs(normalizeAngle(finalPose.theta - degToRad(DEFAULT_HYBRID_ASTAR_CONFIG.goalHeadingDeg))),
      ).toBeLessThanOrEqual(degToRad(DEFAULT_HYBRID_ASTAR_CONFIG.goalHeadingToleranceDeg) + 1e-6);

      // Verify inspectCell returns valid info on start/goal and null out of bounds
      const startInfo = planner.inspectCell(grid.start.x, grid.start.y);
      expect(startInfo?.state).toBe('start');
      expect(startInfo?.g).toBe(0);
      expect(planner.inspectCell(-1, 0)).toBeNull();
    }
  });

  it('respects non-zero goalHeadingDeg within goalHeadingToleranceDeg', () => {
    const grid = new OccupancyGrid(24, 18);
    grid.setStart(4, 9);
    grid.setGoal(16, 9);

    const config = {
      ...DEFAULT_HYBRID_ASTAR_CONFIG,
      startHeadingDeg: 0,
      goalHeadingDeg: 90,
      goalHeadingToleranceDeg: 25,
    };

    const planner = new HybridAStarPlanner();
    planner.init(grid, config);
    const snap = planner.solve();

    expect(snap.status).toBe('found');
    expect(snap.metrics.collisionFree).toBe(true);
    const finalPose = snap.posePath![snap.posePath!.length - 1];
    const headingErrDeg = Math.abs(radToDeg(normalizeAngle(finalPose.theta - degToRad(90))));
    expect(headingErrDeg).toBeLessThanOrEqual(25 + 1e-5);
  });

  it('returns no_path on a completely walled-off map', () => {
    const grid = new OccupancyGrid(16, 12);
    grid.setStart(3, 6);
    grid.setGoal(12, 6);
    grid.fillRect(8, 0, 8, 11, true);

    const planner = new HybridAStarPlanner();
    planner.init(grid, DEFAULT_HYBRID_ASTAR_CONFIG);
    const snap = planner.solve();

    expect(snap.status).toBe('no_path');
    expect(snap.path).toHaveLength(0);
    expect(snap.metrics.collisionFree).toBe(false);
    expect(snap.narration.kind).toBe('no_path');
  });

  it('returns no_path immediately when the start pose collides with an obstacle', () => {
    const grid = new OccupancyGrid(16, 12);
    grid.setStart(4, 6);
    grid.setGoal(12, 6);
    // Block cell directly adjacent to start so vehicle OBB (length 1.8) overlaps it
    grid.setBlocked(5, 6, true);

    const planner = new HybridAStarPlanner();
    planner.init(grid, DEFAULT_HYBRID_ASTAR_CONFIG);
    const snap = planner.step();

    expect(snap.status).toBe('no_path');
    expect(snap.metrics.nodesExpanded).toBe(0);
    expect(snap.narration.kind).toBe('no_path');
  });

  it('emits hybrid_expand narration with headingDeg and reverse on step()', () => {
    const grid = buildPresetGrid('open_field');
    const planner = new HybridAStarPlanner();
    planner.init(grid, DEFAULT_HYBRID_ASTAR_CONFIG);

    const snapInit = planner.getSnapshot();
    expect(snapInit.narration.kind).toBe('init');

    const snapStep = planner.step();
    expect(snapStep.narration.kind).toBe('hybrid_expand');
    expect(typeof snapStep.narration.headingDeg).toBe('number');
    expect(typeof snapStep.narration.reverse).toBe('boolean');
  });

  it('terminates cleanly as no_path when hitting maxIterations on narrow_passage', () => {
    const grid = buildPresetGrid('narrow_passage');
    const planner = new HybridAStarPlanner();
    planner.init(grid, { ...DEFAULT_HYBRID_ASTAR_CONFIG, maxIterations: 300 });

    const snap = planner.solve();
    expect(snap.status).toBe('no_path');
    expect(snap.metrics.nodesExpanded).toBe(300);
    expect(snap.narration.kind).toBe('no_path');
    expect(snap.metrics.collisionFree).toBe(false);
  });

  it('rejects corner-grazing rotated OBB overlaps via exact SAT', () => {
    const grid = buildPresetGrid('u_trap');
    // Previously missed by 5x3 discrete point sampling at obstacle cell (13, 20)
    expect(
      isPoseCollisionFree(
        grid,
        { x: 11.995892860993477, y: 20.815924472598425, theta: 0.5607801876109342 },
        DEFAULT_VEHICLE,
      ),
    ).toBe(false);
  });
});
