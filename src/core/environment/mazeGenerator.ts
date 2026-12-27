import { OccupancyGrid } from './occupancyGrid';
import { SeededRandom } from '../structures/prng';
import type { GridCell } from '../types';

export type MazeStyle = 'classic' | 'braided' | 'wide';

export interface MazeGeneratorOptions {
  width?: number;
  height?: number;
  cellSizeMeters?: number;
  style?: MazeStyle;
  seed?: number;
  /** Fraction of dead-end walls opened into loops (0..1). Used in `braided` and `wide` styles. */
  braidRatio?: number;
}

export interface GeneratedMazeResult {
  grid: OccupancyGrid;
  style: MazeStyle;
  seed: number;
}

const DEFAULT_WIDTH = 40;
const DEFAULT_HEIGHT = 26;

interface LogicalRoom {
  rx: number;
  ry: number;
}

function shuffleInPlace<T>(items: T[], rng: SeededRandom): void {
  for (let i = items.length - 1; i > 0; i--) {
    const j = rng.int(0, i);
    const tmp = items[i];
    items[i] = items[j];
    items[j] = tmp;
  }
}

function carveRect(
  grid: OccupancyGrid,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
): void {
  grid.fillRect(x0, y0, x1, y1, false);
}

function generateNarrowMaze(
  width: number,
  height: number,
  cellSizeMeters: number,
  rng: SeededRandom,
  braidRatio: number,
): OccupancyGrid {
  const grid = new OccupancyGrid(width, height, cellSizeMeters);
  grid.setStart(1, 1);
  grid.setGoal(Math.max(1, width - 2), Math.max(1, height - 2));

  // Fill entire grid with walls
  grid.fillRect(0, 0, width - 1, height - 1, true);

  const cols = Math.max(1, Math.floor((width - 1) / 2));
  const rows = Math.max(1, Math.floor((height - 1) / 2));
  const visited = new Uint8Array(cols * rows);
  const roomIdx = (rx: number, ry: number) => ry * cols + rx;
  const toCell = (rx: number, ry: number): GridCell => ({
    x: rx * 2 + 1,
    y: ry * 2 + 1,
  });

  // Iterative recursive-backtracker (DFS)
  const stack: LogicalRoom[] = [{ rx: 0, ry: 0 }];
  visited[roomIdx(0, 0)] = 1;
  const startCell = toCell(0, 0);
  grid.setBlocked(startCell.x, startCell.y, false);

  const dirs: ReadonlyArray<readonly [number, number]> = [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ];

  while (stack.length > 0) {
    const curr = stack[stack.length - 1];
    const neighbors: Array<{ rx: number; ry: number; dx: number; dy: number }> = [];

    for (const [dx, dy] of dirs) {
      const nrx = curr.rx + dx;
      const nry = curr.ry + dy;
      if (nrx >= 0 && nry >= 0 && nrx < cols && nry < rows && visited[roomIdx(nrx, nry)] === 0) {
        neighbors.push({ rx: nrx, ry: nry, dx, dy });
      }
    }

    if (neighbors.length === 0) {
      stack.pop();
      continue;
    }

    const pick = neighbors[rng.int(0, neighbors.length - 1)];
    visited[roomIdx(pick.rx, pick.ry)] = 1;

    const c = toCell(curr.rx, curr.ry);
    const n = toCell(pick.rx, pick.ry);
    grid.setBlocked(c.x + pick.dx, c.y + pick.dy, false);
    grid.setBlocked(n.x, n.y, false);

    stack.push({ rx: pick.rx, ry: pick.ry });
  }

  // Optional braiding: open a fraction of dead ends into loops for richer alternate routes
  if (braidRatio > 0) {
    const deadEnds: LogicalRoom[] = [];
    for (let ry = 0; ry < rows; ry++) {
      for (let rx = 0; rx < cols; rx++) {
        const c = toCell(rx, ry);
        let openNeighbors = 0;
        for (const [dx, dy] of dirs) {
          if (!grid.isBlocked(c.x + dx, c.y + dy)) {
            openNeighbors++;
          }
        }
        if (openNeighbors === 1) {
          deadEnds.push({ rx, ry });
        }
      }
    }

    shuffleInPlace(deadEnds, rng);
    const toOpen = Math.floor(deadEnds.length * Math.min(1, braidRatio));
    for (let i = 0; i < toOpen; i++) {
      const room = deadEnds[i];
      const c = toCell(room.rx, room.ry);
      const candidates: Array<{ wx: number; wy: number }> = [];
      for (const [dx, dy] of dirs) {
        const nrx = room.rx + dx;
        const nry = room.ry + dy;
        if (nrx >= 0 && nry >= 0 && nrx < cols && nry < rows) {
          const wx = c.x + dx;
          const wy = c.y + dy;
          if (grid.isBlocked(wx, wy)) {
            candidates.push({ wx, wy });
          }
        }
      }
      if (candidates.length > 0) {
        const wall = candidates[rng.int(0, candidates.length - 1)];
        grid.setBlocked(wall.wx, wall.wy, false);
      }
    }
  }

  // Choose farthest reachable cell via BFS as goal (always guaranteed solvable)
  const start = toCell(0, 0);
  const goal = findFarthestCell(grid, start, toCell(cols - 1, rows - 1));
  grid.setStart(start.x, start.y);
  grid.setGoal(goal.x, goal.y);
  return grid;
}

/**
 * Generates a wide-corridor maze (4x4 free rooms separated by 1-cell walls, step = 5).
 * Gives >= 4.0m corridor width so the Hybrid A* Ackermann vehicle (1.8m x 1.1m, R_min ≈ 2.08m)
 * can turn 90° corners cleanly with exact 2D SAT collision checks.
 */
function generateWideMaze(
  width: number,
  height: number,
  cellSizeMeters: number,
  rng: SeededRandom,
  braidRatio: number,
): OccupancyGrid {
  const grid = new OccupancyGrid(width, height, cellSizeMeters);
  grid.fillRect(0, 0, width - 1, height - 1, true);

  const step = 5;
  const roomSize = 4;
  const cols = Math.max(1, Math.floor((width - 1) / step));
  const rows = Math.max(1, Math.floor((height - 1) / step));
  const visited = new Uint8Array(cols * rows);
  const roomIdx = (rx: number, ry: number) => ry * cols + rx;

  const carveRoom = (rx: number, ry: number) => {
    const x0 = 1 + rx * step;
    const y0 = 1 + ry * step;
    carveRect(grid, x0, y0, x0 + roomSize - 1, y0 + roomSize - 1);
  };

  const carvePassage = (a: LogicalRoom, b: LogicalRoom) => {
    const ax0 = 1 + a.rx * step;
    const ay0 = 1 + a.ry * step;
    if (b.rx > a.rx) {
      // Wall column between rooms
      carveRect(grid, ax0 + roomSize, ay0, ax0 + roomSize, ay0 + roomSize - 1);
    } else if (b.rx < a.rx) {
      carveRect(grid, ax0 - 1, ay0, ax0 - 1, ay0 + roomSize - 1);
    } else if (b.ry > a.ry) {
      // Wall row between rooms
      carveRect(grid, ax0, ay0 + roomSize, ax0 + roomSize - 1, ay0 + roomSize);
    } else if (b.ry < a.ry) {
      carveRect(grid, ax0, ay0 - 1, ax0 + roomSize - 1, ay0 - 1);
    }
  };

  const roomCenter = (rx: number, ry: number): GridCell => ({
    x: 1 + rx * step + 1,
    y: 1 + ry * step + 1,
  });

  // Track room graph edges for braiding
  const adj: Set<number>[] = Array.from({ length: cols * rows }, () => new Set<number>());
  const stack: LogicalRoom[] = [{ rx: 0, ry: 0 }];
  visited[roomIdx(0, 0)] = 1;
  carveRoom(0, 0);

  const dirs: ReadonlyArray<readonly [number, number]> = [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ];

  while (stack.length > 0) {
    const curr = stack[stack.length - 1];
    const neighbors: LogicalRoom[] = [];
    for (const [dx, dy] of dirs) {
      const nrx = curr.rx + dx;
      const nry = curr.ry + dy;
      if (nrx >= 0 && nry >= 0 && nrx < cols && nry < rows && visited[roomIdx(nrx, nry)] === 0) {
        neighbors.push({ rx: nrx, ry: nry });
      }
    }
    if (neighbors.length === 0) {
      stack.pop();
      continue;
    }

    const pick = neighbors[rng.int(0, neighbors.length - 1)];
    visited[roomIdx(pick.rx, pick.ry)] = 1;
    carveRoom(pick.rx, pick.ry);
    carvePassage(curr, pick);
    adj[roomIdx(curr.rx, curr.ry)].add(roomIdx(pick.rx, pick.ry));
    adj[roomIdx(pick.rx, pick.ry)].add(roomIdx(curr.rx, curr.ry));
    stack.push(pick);
  }

  // Braid wide dead ends to create smooth alternate loops
  if (braidRatio > 0) {
    const deadEnds: LogicalRoom[] = [];
    for (let ry = 0; ry < rows; ry++) {
      for (let rx = 0; rx < cols; rx++) {
        if (adj[roomIdx(rx, ry)].size === 1) {
          deadEnds.push({ rx, ry });
        }
      }
    }
    shuffleInPlace(deadEnds, rng);
    const toOpen = Math.floor(deadEnds.length * Math.min(1, braidRatio));
    for (let i = 0; i < toOpen; i++) {
      const room = deadEnds[i];
      const candidates: LogicalRoom[] = [];
      for (const [dx, dy] of dirs) {
        const nrx = room.rx + dx;
        const nry = room.ry + dy;
        if (
          nrx >= 0 &&
          nry >= 0 &&
          nrx < cols &&
          nry < rows &&
          !adj[roomIdx(room.rx, room.ry)].has(roomIdx(nrx, nry))
        ) {
          candidates.push({ rx: nrx, ry: nry });
        }
      }
      if (candidates.length > 0) {
        const target = candidates[rng.int(0, candidates.length - 1)];
        carvePassage(room, target);
        adj[roomIdx(room.rx, room.ry)].add(roomIdx(target.rx, target.ry));
        adj[roomIdx(target.rx, target.ry)].add(roomIdx(room.rx, room.ry));
      }
    }
  }

  // Place start and goal at integer centers of farthest rooms
  const start = roomCenter(0, 0);
  const startRoomIdx = 0;
  const dist = new Int32Array(cols * rows).fill(-1);
  const q: number[] = [startRoomIdx];
  dist[startRoomIdx] = 0;
  let farIdx = roomIdx(cols - 1, rows - 1);
  let maxDist = -1;

  for (let head = 0; head < q.length; head++) {
    const u = q[head];
    if (dist[u] > maxDist) {
      maxDist = dist[u];
      farIdx = u;
    }
    for (const v of adj[u]) {
      if (dist[v] === -1) {
        dist[v] = dist[u] + 1;
        q.push(v);
      }
    }
  }

  const goalRx = farIdx % cols;
  const goalRy = Math.floor(farIdx / cols);
  const goal = roomCenter(goalRx, goalRy);

  grid.setStart(start.x, start.y);
  grid.setGoal(goal.x, goal.y);
  return grid;
}

function findFarthestCell(grid: OccupancyGrid, start: GridCell, fallback: GridCell): GridCell {
  const dist = new Int32Array(grid.cellCount).fill(-1);
  const startIdx = grid.index(start.x, start.y);
  const queue: number[] = [startIdx];
  dist[startIdx] = 0;

  let bestIdx = startIdx;
  let bestScore = -1;

  const dirs: ReadonlyArray<readonly [number, number]> = [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ];

  for (let head = 0; head < queue.length; head++) {
    const idx = queue[head];
    const cell = grid.coords(idx);
    // Favor cells far in BFS distance and toward the right half of the map
    const score = dist[idx] + cell.x * 0.15;
    if (score > bestScore && idx !== startIdx) {
      bestScore = score;
      bestIdx = idx;
    }

    for (const [dx, dy] of dirs) {
      const nx = cell.x + dx;
      const ny = cell.y + dy;
      if (!grid.inBounds(nx, ny) || grid.isBlocked(nx, ny)) {
        continue;
      }
      const nIdx = grid.index(nx, ny);
      if (dist[nIdx] === -1) {
        dist[nIdx] = dist[idx] + 1;
        queue.push(nIdx);
      }
    }
  }

  return bestIdx === startIdx ? fallback : grid.coords(bestIdx);
}

/**
 * Generates a deterministic, guaranteed-solvable random maze.
 * - `classic`: 1-cell corridors created by iterative DFS (perfect maze, single solution).
 * - `braided`: classic maze with dead-end loops opened for alternate routing.
 * - `wide`: 4x4 rooms with 4-cell wide passages compatible with Ackermann Hybrid A* vehicles.
 */
export function generateRandomMaze(options: MazeGeneratorOptions = {}): GeneratedMazeResult {
  const width = options.width ?? DEFAULT_WIDTH;
  const height = options.height ?? DEFAULT_HEIGHT;
  const cellSizeMeters = options.cellSizeMeters ?? 1.0;
  const style: MazeStyle = options.style ?? 'braided';
  const seed = options.seed ?? Math.floor(Math.random() * 999999) + 1;
  const rng = new SeededRandom(seed);

  let grid: OccupancyGrid;
  if (style === 'classic') {
    grid = generateNarrowMaze(width, height, cellSizeMeters, rng, 0);
  } else if (style === 'braided') {
    grid = generateNarrowMaze(width, height, cellSizeMeters, rng, options.braidRatio ?? 0.28);
  } else {
    grid = generateWideMaze(width, height, cellSizeMeters, rng, options.braidRatio ?? 0.25);
  }

  return { grid, style, seed };
}
