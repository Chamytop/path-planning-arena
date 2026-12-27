import type { GridCell, Vec2 } from '../types';
import type { OccupancyGrid } from './occupancyGrid';

/**
 * Checks whether the straight line segment from `a` to `b` (in cell-center coordinates,
 * where cell (cx, cy) occupies [cx - 0.5, cx + 0.5] x [cy - 0.5, cy + 0.5])
 * stays inside bounds and avoids all obstacle cells via exact Amanatides & Woo DDA
 * traversal (zero sampling tunneling).
 * The optional `_stepSize` parameter is retained for backwards signature compatibility.
 */
export function isSegmentCollisionFree(
  grid: OccupancyGrid,
  a: Vec2,
  b: Vec2,
  _stepSize = 0.1,
): boolean {
  // Shift coordinates by +0.5 so cell (cx, cy) occupies [cx, cx + 1) x [cy, cy + 1).
  const sx = a.x + 0.5;
  const sy = a.y + 0.5;
  const ex = b.x + 0.5;
  const ey = b.y + 0.5;

  let cx = Math.floor(sx);
  let cy = Math.floor(sy);
  const endX = Math.floor(ex);
  const endY = Math.floor(ey);

  if (grid.isBlocked(cx, cy) || grid.isBlocked(endX, endY)) {
    return false;
  }
  if (cx === endX && cy === endY) {
    return true;
  }

  const dx = ex - sx;
  const dy = ey - sy;
  const stepX = dx > 0 ? 1 : dx < 0 ? -1 : 0;
  const stepY = dy > 0 ? 1 : dy < 0 ? -1 : 0;

  const tDeltaX = stepX !== 0 ? Math.abs(1 / dx) : Infinity;
  const tDeltaY = stepY !== 0 ? Math.abs(1 / dy) : Infinity;
  let tMaxX =
    stepX > 0 ? (cx + 1 - sx) / dx : stepX < 0 ? (cx - sx) / dx : Infinity;
  let tMaxY =
    stepY > 0 ? (cy + 1 - sy) / dy : stepY < 0 ? (cy - sy) / dy : Infinity;

  const maxSteps = Math.abs(endX - cx) + Math.abs(endY - cy) + 2;
  const TIE_EPS = 1e-12;

  for (let i = 0; i < maxSteps && (cx !== endX || cy !== endY); i++) {
    if (Math.min(tMaxX, tMaxY) > 1 + TIE_EPS) {
      break;
    }

    if (Math.abs(tMaxX - tMaxY) <= TIE_EPS && stepX !== 0 && stepY !== 0) {
      // Passing through an exact grid corner: reject if either flanking cell is blocked.
      if (grid.isBlocked(cx + stepX, cy) || grid.isBlocked(cx, cy + stepY)) {
        return false;
      }
      cx += stepX;
      cy += stepY;
      tMaxX += tDeltaX;
      tMaxY += tDeltaY;
    } else if (tMaxX < tMaxY) {
      cx += stepX;
      tMaxX += tDeltaX;
    } else {
      cy += stepY;
      tMaxY += tDeltaY;
    }

    if (grid.isBlocked(cx, cy)) {
      return false;
    }
  }

  return true;
}

export interface PathValidationResult {
  valid: boolean;
  reason?: 'empty' | 'out_of_bounds' | 'obstacle' | 'disconnected' | 'corner_cut';
  invalidIndex?: number;
}

/**
 * Independently verifies that a discrete grid path is contiguous, in-bounds,
 * obstacle-free, and respects the corner-cutting policy.
 */
export function validateGridPath(
  grid: OccupancyGrid,
  path: GridCell[],
  allowCornerCutting = false,
): PathValidationResult {
  if (path.length === 0) {
    return { valid: false, reason: 'empty', invalidIndex: 0 };
  }

  for (let i = 0; i < path.length; i++) {
    const cell = path[i];
    if (!grid.inBounds(cell.x, cell.y)) {
      return { valid: false, reason: 'out_of_bounds', invalidIndex: i };
    }
    if (grid.isBlocked(cell.x, cell.y)) {
      return { valid: false, reason: 'obstacle', invalidIndex: i };
    }

    if (i > 0) {
      const prev = path[i - 1];
      const dx = cell.x - prev.x;
      const dy = cell.y - prev.y;
      if (Math.abs(dx) > 1 || Math.abs(dy) > 1 || (dx === 0 && dy === 0)) {
        return { valid: false, reason: 'disconnected', invalidIndex: i };
      }
      if (!allowCornerCutting && Math.abs(dx) === 1 && Math.abs(dy) === 1) {
        if (grid.isBlocked(prev.x + dx, prev.y) || grid.isBlocked(prev.x, prev.y + dy)) {
          return { valid: false, reason: 'corner_cut', invalidIndex: i };
        }
      }
    }
  }

  return { valid: true };
}
