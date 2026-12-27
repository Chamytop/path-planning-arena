import type { GridCell } from '../types';

export interface SerializedOccupancyGrid {
  width: number;
  height: number;
  cellSizeMeters: number;
  start: GridCell;
  goal: GridCell;
  obstacles: number[];
}

/**
 * Compact 2D occupancy grid backed by a Uint8Array (0 = free, 1 = obstacle).
 * Always keeps start and goal cells inside bounds and free of obstacles.
 */
export class OccupancyGrid {
  readonly width: number;
  readonly height: number;
  readonly cellSizeMeters: number;
  private readonly cells: Uint8Array;
  private _start: GridCell;
  private _goal: GridCell;

  constructor(width: number, height: number, cellSizeMeters = 1.0) {
    if (width < 2 || height < 2) {
      throw new Error('OccupancyGrid dimensions must be at least 2x2.');
    }
    this.width = Math.floor(width);
    this.height = Math.floor(height);
    this.cellSizeMeters = cellSizeMeters;
    this.cells = new Uint8Array(this.width * this.height);
    this._start = { x: 2, y: Math.floor(this.height / 2) };
    this._goal = { x: this.width - 3, y: Math.floor(this.height / 2) };
  }

  get start(): GridCell {
    return { x: this._start.x, y: this._start.y };
  }

  get goal(): GridCell {
    return { x: this._goal.x, y: this._goal.y };
  }

  get cellCount(): number {
    return this.cells.length;
  }

  inBounds(x: number, y: number): boolean {
    return x >= 0 && y >= 0 && x < this.width && y < this.height;
  }

  index(x: number, y: number): number {
    return y * this.width + x;
  }

  coords(idx: number): GridCell {
    const x = idx % this.width;
    const y = (idx - x) / this.width;
    return { x, y };
  }

  isStart(x: number, y: number): boolean {
    return x === this._start.x && y === this._start.y;
  }

  isGoal(x: number, y: number): boolean {
    return x === this._goal.x && y === this._goal.y;
  }

  isBlocked(x: number, y: number): boolean {
    if (!this.inBounds(x, y)) {
      return true;
    }
    return this.cells[this.index(x, y)] === 1;
  }

  setBlocked(x: number, y: number, blocked: boolean): boolean {
    if (!this.inBounds(x, y)) {
      return false;
    }
    if (blocked && (this.isStart(x, y) || this.isGoal(x, y))) {
      return false;
    }
    const idx = this.index(x, y);
    const nextVal = blocked ? 1 : 0;
    if (this.cells[idx] === nextVal) {
      return false;
    }
    this.cells[idx] = nextVal;
    return true;
  }

  /**
   * Paints a square brush centered at (cx, cy).
   * radius = 0 -> 1x1, radius = 1 -> 3x3 (or pass size explicitly via setSquareBrush).
   */
  setBrush(cx: number, cy: number, size: number, blocked: boolean): number {
    const clampedSize = Math.max(1, Math.floor(size));
    const startOffset = -Math.floor((clampedSize - 1) / 2);
    let changed = 0;
    for (let dy = 0; dy < clampedSize; dy++) {
      for (let dx = 0; dx < clampedSize; dx++) {
        if (this.setBlocked(cx + startOffset + dx, cy + startOffset + dy, blocked)) {
          changed++;
        }
      }
    }
    return changed;
  }

  setStart(x: number, y: number): boolean {
    if (!this.inBounds(x, y) || this.isGoal(x, y)) {
      return false;
    }
    this._start = { x, y };
    this.cells[this.index(x, y)] = 0;
    return true;
  }

  setGoal(x: number, y: number): boolean {
    if (!this.inBounds(x, y) || this.isStart(x, y)) {
      return false;
    }
    this._goal = { x, y };
    this.cells[this.index(x, y)] = 0;
    return true;
  }

  fillRect(x0: number, y0: number, x1: number, y1: number, blocked = true): void {
    const minX = Math.max(0, Math.min(x0, x1));
    const maxX = Math.min(this.width - 1, Math.max(x0, x1));
    const minY = Math.max(0, Math.min(y0, y1));
    const maxY = Math.min(this.height - 1, Math.max(y0, y1));
    for (let y = minY; y <= maxY; y++) {
      for (let x = minX; x <= maxX; x++) {
        this.setBlocked(x, y, blocked);
      }
    }
  }

  clear(): void {
    this.cells.fill(0);
  }

  clone(): OccupancyGrid {
    const copy = new OccupancyGrid(this.width, this.height, this.cellSizeMeters);
    copy.cells.set(this.cells);
    copy._start = { ...this._start };
    copy._goal = { ...this._goal };
    return copy;
  }

  toJSON(): SerializedOccupancyGrid {
    const obstacles: number[] = [];
    for (let i = 0; i < this.cells.length; i++) {
      if (this.cells[i] === 1) {
        obstacles.push(i);
      }
    }
    return {
      width: this.width,
      height: this.height,
      cellSizeMeters: this.cellSizeMeters,
      start: this.start,
      goal: this.goal,
      obstacles,
    };
  }

  static fromJSON(data: SerializedOccupancyGrid): OccupancyGrid {
    const grid = new OccupancyGrid(data.width, data.height, data.cellSizeMeters);
    grid.setStart(data.start.x, data.start.y);
    grid.setGoal(data.goal.x, data.goal.y);
    for (const idx of data.obstacles) {
      if (idx >= 0 && idx < grid.cells.length) {
        const { x, y } = grid.coords(idx);
        grid.setBlocked(x, y, true);
      }
    }
    return grid;
  }
}
