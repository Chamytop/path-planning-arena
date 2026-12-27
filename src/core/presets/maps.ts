import { OccupancyGrid } from '../environment/occupancyGrid';

export type PresetId =
  | 'open_field'
  | 'u_trap'
  | 'dense_maze'
  | 'narrow_passage'
  | 'dynamic_warehouse';

export interface MapPreset {
  id: PresetId;
  width: number;
  height: number;
  build: () => OccupancyGrid;
}

export const DEFAULT_GRID_WIDTH = 40;
export const DEFAULT_GRID_HEIGHT = 26;

export const MAP_PRESETS: MapPreset[] = [
  {
    id: 'open_field',
    width: DEFAULT_GRID_WIDTH,
    height: DEFAULT_GRID_HEIGHT,
    build: () => {
      const grid = new OccupancyGrid(DEFAULT_GRID_WIDTH, DEFAULT_GRID_HEIGHT, 1.0);
      grid.setStart(4, 13);
      grid.setGoal(35, 12);
      // Sparse pillars so users can observe tie-breaking & heuristic cone cleanly
      grid.fillRect(14, 5, 15, 9, true);
      grid.fillRect(19, 14, 21, 20, true);
      grid.fillRect(27, 7, 28, 12, true);
      return grid;
    },
  },
  {
    id: 'u_trap',
    width: DEFAULT_GRID_WIDTH,
    height: DEFAULT_GRID_HEIGHT,
    build: () => {
      const grid = new OccupancyGrid(DEFAULT_GRID_WIDTH, DEFAULT_GRID_HEIGHT, 1.0);
      grid.setStart(7, 13);
      grid.setGoal(33, 13);
      // Classic U-shaped local minimum (bug trap) facing the start cell
      grid.fillRect(23, 5, 25, 20, true);
      grid.fillRect(13, 5, 25, 6, true);
      grid.fillRect(13, 19, 25, 20, true);
      // Small lip inside entrance
      grid.fillRect(13, 7, 14, 9, true);
      grid.fillRect(13, 16, 14, 18, true);
      return grid;
    },
  },
  {
    id: 'dense_maze',
    width: DEFAULT_GRID_WIDTH,
    height: DEFAULT_GRID_HEIGHT,
    build: () => {
      const grid = new OccupancyGrid(DEFAULT_GRID_WIDTH, DEFAULT_GRID_HEIGHT, 1.0);
      grid.setStart(2, 2);
      grid.setGoal(37, 23);

      // Vertical alternating baffles with guaranteed openings
      const walls: Array<[number, number, number, number]> = [
        [6, 0, 6, 19],
        [11, 6, 11, 25],
        [16, 0, 16, 17],
        [16, 21, 16, 23],
        [21, 3, 21, 25],
        [26, 0, 26, 18],
        [31, 5, 31, 25],
        [35, 0, 35, 19],
        // Cross dividers
        [7, 11, 9, 11],
        [12, 16, 14, 16],
        [17, 7, 19, 7],
        [22, 14, 24, 14],
        [27, 9, 29, 9],
        [32, 15, 33, 15],
      ];

      for (const [x0, y0, x1, y1] of walls) {
        grid.fillRect(x0, y0, x1, y1, true);
      }

      // Carve clean passages in key spots
      grid.setBlocked(6, 20, false);
      grid.setBlocked(11, 5, false);
      grid.setBlocked(16, 18, false);
      grid.setBlocked(16, 19, false);
      grid.setBlocked(21, 2, false);
      grid.setBlocked(26, 19, false);
      grid.setBlocked(31, 4, false);
      grid.setBlocked(35, 20, false);

      return grid;
    },
  },
  {
    id: 'narrow_passage',
    width: DEFAULT_GRID_WIDTH,
    height: DEFAULT_GRID_HEIGHT,
    build: () => {
      const grid = new OccupancyGrid(DEFAULT_GRID_WIDTH, DEFAULT_GRID_HEIGHT, 1.0);
      grid.setStart(5, 19);
      grid.setGoal(34, 6);

      // Thick central divider splitting the arena into two rooms
      grid.fillRect(17, 0, 22, 25, true);
      // Narrow 1-cell winding passage through the center
      grid.fillRect(17, 12, 22, 12, false);
      // Small upper pocket and lower decoy notch
      grid.fillRect(10, 4, 11, 14, true);
      grid.fillRect(28, 11, 29, 21, true);
      return grid;
    },
  },
  {
    id: 'dynamic_warehouse',
    width: DEFAULT_GRID_WIDTH,
    height: DEFAULT_GRID_HEIGHT,
    build: () => {
      const grid = new OccupancyGrid(DEFAULT_GRID_WIDTH, DEFAULT_GRID_HEIGHT, 1.0);
      grid.setStart(2, 22);
      grid.setGoal(37, 3);

      // Structured warehouse shelving aisles
      const shelfCols: Array<[number, number]> = [
        [7, 9],
        [14, 16],
        [21, 23],
        [28, 30],
      ];
      for (const [x0, x1] of shelfCols) {
        grid.fillRect(x0, 3, x1, 9, true);
        grid.fillRect(x0, 14, x1, 20, true);
      }

      // Loading dock bollards
      grid.fillRect(34, 8, 35, 11, true);
      grid.fillRect(34, 17, 35, 19, true);
      return grid;
    },
  },
];

export function buildPresetGrid(presetId: PresetId): OccupancyGrid {
  const preset = MAP_PRESETS.find((item) => item.id === presetId) ?? MAP_PRESETS[0];
  return preset.build();
}
