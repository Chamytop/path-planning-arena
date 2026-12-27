import type { OccupancyGrid } from '../environment/occupancyGrid';
import { MinHeap } from '../structures/minHeap';
import type { Pose2D, Vec2, VehicleDimensions } from '../types';

const TWO_PI = Math.PI * 2;
const SQRT2 = Math.SQRT2;

const DIRS_8: ReadonlyArray<readonly [number, number, number]> = [
  [1, 0, 1],
  [-1, 0, 1],
  [0, 1, 1],
  [0, -1, 1],
  [1, 1, SQRT2],
  [1, -1, SQRT2],
  [-1, 1, SQRT2],
  [-1, -1, SQRT2],
];

/** Default Ackermann passenger-style vehicle scaled to the unit occupancy grid. */
export const DEFAULT_VEHICLE: VehicleDimensions = {
  length: 1.8,
  width: 1.1,
  wheelbase: 1.3,
  maxSteerRad: (32 * Math.PI) / 180,
};

/** Normalizes any angle in radians into the half-open interval [-Math.PI, Math.PI). */
export function normalizeAngle(theta: number): number {
  let a = (theta + Math.PI) % TWO_PI;
  if (a < 0) {
    a += TWO_PI;
  }
  a -= Math.PI;
  if (a >= Math.PI) {
    a -= TWO_PI;
  }
  return a === 0 ? 0 : a;
}

/** Converts degrees to radians. */
export function degToRad(deg: number): number {
  return (deg * Math.PI) / 180;
}

/** Converts radians to degrees. */
export function radToDeg(rad: number): number {
  return (rad * 180) / Math.PI;
}

/** Returns the minimum turning radius R_min = wheelbase / tan(maxSteerRad). */
export function computeMinTurnRadius(vehicle: VehicleDimensions): number {
  const denom = Math.tan(Math.abs(vehicle.maxSteerRad));
  if (denom < 1e-12) {
    return Infinity;
  }
  return vehicle.wheelbase / denom;
}

/**
 * Integrates the kinematic Ackermann bicycle model over a signed arc length
 * (negative values move in reverse). Returns `substeps` intermediate and final poses
 * excluding the starting pose.
 */
export function stepBicycle(
  pose: Pose2D,
  steerRad: number,
  stepLength: number,
  wheelbase: number,
  substeps = 6,
): Pose2D[] {
  const count = Math.max(1, Math.floor(substeps));
  const ds = stepLength / count;
  const curvature = wheelbase > 1e-12 ? Math.tan(steerRad) / wheelbase : 0;

  let x = pose.x;
  let y = pose.y;
  let theta = pose.theta;
  const samples: Pose2D[] = [];

  for (let i = 0; i < count; i++) {
    x += ds * Math.cos(theta);
    y += ds * Math.sin(theta);
    theta = normalizeAngle(theta + ds * curvature);
    samples.push({ x, y, theta });
  }

  return samples;
}

/**
 * Computes the 4 world-space corners of the vehicle's oriented bounding box (OBB).
 *
 * The vehicle footprint is intentionally centered at `(pose.x, pose.y)` (rather than
 * offset from the rear axle) so start/goal poses visually align directly with the
 * integer `S`/`G` cell markers in the interactive arena.
 *
 * Corner order: `[frontLeft, frontRight, rearRight, rearLeft]` in the vehicle's
 * right-handed body frame (+x forward, +y left).
 */
export function getVehicleCorners(pose: Pose2D, vehicle: VehicleDimensions): Vec2[] {
  const halfL = vehicle.length * 0.5;
  const halfW = vehicle.width * 0.5;
  const cos = Math.cos(pose.theta);
  const sin = Math.sin(pose.theta);

  const toWorld = (lx: number, ly: number): Vec2 => ({
    x: pose.x + lx * cos - ly * sin,
    y: pose.y + lx * sin + ly * cos,
  });

  return [
    toWorld(halfL, halfW),
    toWorld(halfL, -halfW),
    toWorld(-halfL, -halfW),
    toWorld(-halfL, halfW),
  ];
}

/**
 * Checks whether the vehicle's rotated OBB centered at `pose` lies strictly within
 * grid bounds `[ -0.5, width - 0.5 ) x [ -0.5, height - 0.5 )` and avoids all blocked
 * cells using exact 2D Separating Axis Theorem (SAT) OBB-vs-cell intersection.
 */
export function isPoseCollisionFree(
  grid: OccupancyGrid,
  pose: Pose2D,
  vehicle: VehicleDimensions,
): boolean {
  const halfL = vehicle.length * 0.5;
  const halfW = vehicle.width * 0.5;
  const cos = Math.cos(pose.theta);
  const sin = Math.sin(pose.theta);
  const absCos = Math.abs(cos);
  const absSin = Math.abs(sin);

  // Exact world-axis half-extents of the rotated vehicle OBB
  const extX = halfL * absCos + halfW * absSin;
  const extY = halfL * absSin + halfW * absCos;
  const minX = -0.5;
  const maxX = grid.width - 0.5;
  const minY = -0.5;
  const maxY = grid.height - 0.5;

  if (
    pose.x - extX < minX ||
    pose.x + extX >= maxX ||
    pose.y - extY < minY ||
    pose.y + extY >= maxY
  ) {
    return false;
  }

  const cellMinX = Math.max(0, Math.floor(pose.x - extX + 0.5));
  const cellMaxX = Math.min(grid.width - 1, Math.floor(pose.x + extX + 0.5));
  const cellMinY = Math.max(0, Math.floor(pose.y - extY + 0.5));
  const cellMaxY = Math.min(grid.height - 1, Math.floor(pose.y + extY + 0.5));

  const cellHalfProj = 0.5 * (absCos + absSin);
  const limitX = extX + 0.5 - 1e-12;
  const limitY = extY + 0.5 - 1e-12;
  const limitU = halfL + cellHalfProj - 1e-12;
  const limitV = halfW + cellHalfProj - 1e-12;

  for (let cy = cellMinY; cy <= cellMaxY; cy++) {
    const dy = cy - pose.y;
    if (Math.abs(dy) >= limitY) {
      continue;
    }
    for (let cx = cellMinX; cx <= cellMaxX; cx++) {
      if (!grid.isBlocked(cx, cy)) {
        continue;
      }
      const dx = cx - pose.x;
      if (Math.abs(dx) >= limitX) {
        continue;
      }
      // Vehicle forward axis (cos, sin) and left axis (-sin, cos)
      const projU = dx * cos + dy * sin;
      if (Math.abs(projU) >= limitU) {
        continue;
      }
      const projV = -dx * sin + dy * cos;
      if (Math.abs(projV) >= limitV) {
        continue;
      }
      return false;
    }
  }

  return true;
}

interface DijkstraEntry {
  index: number;
  dist: number;
}

/**
 * Computes an obstacle-aware 2D holonomic distance-to-goal heuristic via reverse
 * 8-connected Dijkstra (no corner cutting) starting from `grid.goal`.
 * Unreachable and blocked cells have distance `Infinity`.
 */
export function computeHolonomicHeuristicGrid(grid: OccupancyGrid): Float64Array {
  const dist = new Float64Array(grid.cellCount).fill(Infinity);
  const visited = new Uint8Array(grid.cellCount);
  const heap = new MinHeap<DijkstraEntry>((a, b) => a.dist - b.dist);

  const goal = grid.goal;
  const goalIdx = grid.index(goal.x, goal.y);
  if (grid.isBlocked(goal.x, goal.y)) {
    return dist;
  }

  dist[goalIdx] = 0;
  heap.push({ index: goalIdx, dist: 0 });

  while (!heap.isEmpty()) {
    const curr = heap.pop() as DijkstraEntry;
    if (visited[curr.index] === 1) {
      continue;
    }
    visited[curr.index] = 1;

    const { x, y } = grid.coords(curr.index);

    for (const [dx, dy, moveCost] of DIRS_8) {
      const nx = x + dx;
      const ny = y + dy;
      if (!grid.inBounds(nx, ny) || grid.isBlocked(nx, ny)) {
        continue;
      }
      if (dx !== 0 && dy !== 0) {
        if (grid.isBlocked(x + dx, y) || grid.isBlocked(x, y + dy)) {
          continue;
        }
      }
      const nIdx = grid.index(nx, ny);
      if (visited[nIdx] === 1) {
        continue;
      }
      const nextDist = curr.dist + moveCost;
      if (nextDist + 1e-12 < dist[nIdx]) {
        dist[nIdx] = nextDist;
        heap.push({ index: nIdx, dist: nextDist });
      }
    }
  }

  return dist;
}
