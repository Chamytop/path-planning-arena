import { describe, expect, it } from 'vitest';
import { generateRandomMaze } from '../src/core/environment/mazeGenerator';
import { AStarPlanner, DEFAULT_ASTAR_CONFIG } from '../src/core/planners/astar';
import { DEFAULT_HYBRID_ASTAR_CONFIG, HybridAStarPlanner } from '../src/core/planners/hybridAStar';

describe('generateRandomMaze', () => {
  it('is deterministic for the same seed and style, and diverges across seeds', () => {
    const a = generateRandomMaze({ style: 'braided', seed: 101 });
    const b = generateRandomMaze({ style: 'braided', seed: 101 });
    const c = generateRandomMaze({ style: 'braided', seed: 202 });

    expect(a.grid.toJSON()).toEqual(b.grid.toJSON());
    expect(a.grid.toJSON().obstacles).not.toEqual(c.grid.toJSON().obstacles);
  });

  it('always produces solvable mazes across classic, braided, and wide styles', () => {
    const styles = ['classic', 'braided', 'wide'] as const;
    const seeds = [7, 42, 314];

    for (const style of styles) {
      for (const seed of seeds) {
        const { grid } = generateRandomMaze({ style, seed });
        const planner = new AStarPlanner();
        planner.init(grid, DEFAULT_ASTAR_CONFIG);
        const snap = planner.solve();

        expect(snap.status, `${style} seed=${seed}`).toBe('found');
        expect(snap.metrics.collisionFree, `${style} seed=${seed}`).toBe(true);
      }
    }
  });

  it('opens loops in braided style compared to classic for the same seed', () => {
    const classic = generateRandomMaze({ style: 'classic', seed: 42, braidRatio: 0 });
    const braided = generateRandomMaze({ style: 'braided', seed: 42, braidRatio: 0.35 });

    const classicWalls = classic.grid.toJSON().obstacles.length;
    const braidedWalls = braided.grid.toJSON().obstacles.length;
    expect(braidedWalls).toBeLessThan(classicWalls);
  });

  it('generates wide-corridor mazes traversable by Hybrid A* with exact OBB checks', () => {
    const { grid } = generateRandomMaze({ style: 'wide', seed: 42 });
    const planner = new HybridAStarPlanner();
    planner.init(grid, {
      ...DEFAULT_HYBRID_ASTAR_CONFIG,
      maxIterations: 20000,
      goalHeadingToleranceDeg: 180,
    });
    const snap = planner.solve();

    expect(snap.status).toBe('found');
    expect(snap.metrics.collisionFree).toBe(true);
  });
});
