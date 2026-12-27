import type { OccupancyGrid } from '../core/environment/occupancyGrid';
import { DEFAULT_VEHICLE, getVehicleCorners } from '../core/kinematics/bicycle';
import type {
  GridCell,
  PlannerId,
  PlannerSnapshot,
  Pose2D,
  TreeEdge,
  Vec2,
  VehicleDimensions,
} from '../core/types';

export interface CompareOverlay {
  id: PlannerId;
  label: string;
  color: string;
  path: GridCell[];
  continuousPath?: Vec2[];
  posePath?: Pose2D[];
  visible?: boolean;
}

export interface RenderOptions {
  showHeatmap: boolean;
  showParents: boolean;
  showTree?: boolean;
  showFootprints?: boolean;
  animatedPose?: Pose2D | null;
  startHeadingRad?: number;
  goalHeadingRad?: number;
  hoverCell: GridCell | null;
  compareOverlays?: CompareOverlay[];
}

interface LayoutMetrics {
  width: number;
  height: number;
  cellW: number;
  cellH: number;
}

/**
 * Layered HTML5 Canvas renderer with HiDPI support for crisp interactive visualizations
 * across A*, RRT*, D* Lite, Hybrid A*, and Comparative Overlay modes.
 *
 * Coordinate convention:
 * Integer grid cell `(cx, cy)` has its center at `(cx, cy)` and maps to canvas pixels
 * via `screenX = (pt.x + 0.5) * cellW`, `screenY = (pt.y + 0.5) * cellH`.
 */
export class CanvasRenderer {
  private readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private layout: LayoutMetrics = { width: 800, height: 520, cellW: 20, cellH: 20 };

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const context = canvas.getContext('2d');
    if (!context) {
      throw new Error('Could not initialize 2D canvas context.');
    }
    this.ctx = context;
  }

  resize(grid: OccupancyGrid): void {
    const rect = this.canvas.getBoundingClientRect();
    const cssWidth = Math.max(320, Math.floor(rect.width));
    const cssHeight = Math.max(200, Math.floor(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);

    this.canvas.width = Math.floor(cssWidth * dpr);
    this.canvas.height = Math.floor(cssHeight * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    this.layout = {
      width: cssWidth,
      height: cssHeight,
      cellW: cssWidth / grid.width,
      cellH: cssHeight / grid.height,
    };
  }

  screenToCell(clientX: number, clientY: number, grid: OccupancyGrid): GridCell | null {
    const rect = this.canvas.getBoundingClientRect();
    const relX = clientX - rect.left;
    const relY = clientY - rect.top;
    if (relX < 0 || relY < 0 || relX >= rect.width || relY >= rect.height) {
      return null;
    }
    const x = Math.floor((relX / rect.width) * grid.width);
    const y = Math.floor((relY / rect.height) * grid.height);
    if (!grid.inBounds(x, y)) {
      return null;
    }
    return { x, y };
  }

  render(grid: OccupancyGrid, snapshot: PlannerSnapshot, options: RenderOptions): void {
    const { ctx } = this;
    const { width, height, cellW, cellH } = this.layout;
    const plannerId: PlannerId = snapshot.plannerId ?? 'astar';
    const hasCompare = Array.isArray(options.compareOverlays);
    const showTree = options.showTree !== false;
    const showFootprints = options.showFootprints !== false;

    // 1. Background
    ctx.fillStyle = '#0b1424';
    ctx.fillRect(0, 0, width, height);

    // 2. Closed Set (with optional g-cost heatmap) - skip for RRT* clutter & Compare mode
    if (!hasCompare && plannerId !== 'rrt_star') {
      const maxG = Math.max(1, snapshot.maxG);
      for (const cell of snapshot.closedSet) {
        const idx = grid.index(cell.x, cell.y);
        if (options.showHeatmap && Number.isFinite(snapshot.gCosts[idx])) {
          const ratio = Math.min(1, snapshot.gCosts[idx] / maxG);
          ctx.fillStyle = this.heatmapColor(ratio, plannerId);
        } else {
          ctx.fillStyle =
            plannerId === 'hybrid_astar'
              ? 'rgba(76, 29, 149, 0.34)'
              : plannerId === 'dstar_lite'
                ? 'rgba(124, 45, 18, 0.36)'
                : 'rgba(30, 64, 115, 0.58)';
        }
        ctx.fillRect(cell.x * cellW, cell.y * cellH, cellW, cellH);
      }

      // 3. Open Set (frontier)
      for (const cell of snapshot.openSet) {
        ctx.fillStyle =
          plannerId === 'hybrid_astar'
            ? 'rgba(167, 139, 250, 0.24)'
            : plannerId === 'dstar_lite'
              ? 'rgba(251, 146, 60, 0.26)'
              : 'rgba(56, 189, 248, 0.34)';
        ctx.fillRect(cell.x * cellW + 0.5, cell.y * cellH + 0.5, cellW - 1, cellH - 1);
        ctx.strokeStyle =
          plannerId === 'hybrid_astar'
            ? 'rgba(196, 181, 253, 0.5)'
            : plannerId === 'dstar_lite'
              ? 'rgba(253, 186, 116, 0.55)'
              : 'rgba(125, 211, 252, 0.65)';
        ctx.lineWidth = 1;
        ctx.strokeRect(
          cell.x * cellW + 1,
          cell.y * cellH + 1,
          Math.max(0, cellW - 2),
          Math.max(0, cellH - 2),
        );
      }
    }

    // 4. D* Lite recalculated cells highlight (amber repair wave)
    if (!hasCompare && snapshot.recalculatedCells && snapshot.recalculatedCells.length > 0) {
      for (const cell of snapshot.recalculatedCells) {
        ctx.fillStyle = 'rgba(245, 158, 11, 0.36)';
        ctx.fillRect(cell.x * cellW + 0.5, cell.y * cellH + 0.5, cellW - 1, cellH - 1);
        ctx.strokeStyle = 'rgba(251, 191, 36, 0.72)';
        ctx.lineWidth = 1;
        ctx.strokeRect(
          cell.x * cellW + 1,
          cell.y * cellH + 1,
          Math.max(0, cellW - 2),
          Math.max(0, cellH - 2),
        );
      }
    }

    // 5. Grid lines
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.11)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= grid.width; x++) {
      const px = Math.round(x * cellW) + 0.5;
      ctx.moveTo(px, 0);
      ctx.lineTo(px, height);
    }
    for (let y = 0; y <= grid.height; y++) {
      const py = Math.round(y * cellH) + 0.5;
      ctx.moveTo(0, py);
      ctx.lineTo(width, py);
    }
    ctx.stroke();

    // 6. Obstacles
    for (let y = 0; y < grid.height; y++) {
      for (let x = 0; x < grid.width; x++) {
        if (!grid.isBlocked(x, y)) {
          continue;
        }
        const px = x * cellW;
        const py = y * cellH;
        ctx.fillStyle = '#334155';
        ctx.fillRect(px + 0.5, py + 0.5, cellW - 1, cellH - 1);
        ctx.fillStyle = '#475569';
        ctx.fillRect(px + 1.5, py + 1.5, Math.max(0, cellW - 3), Math.max(0, (cellH - 3) * 0.28));
      }
    }

    // 7. Parent pointers (tree view for discrete grid planners)
    if (!hasCompare && options.showParents && (plannerId === 'astar' || plannerId === 'dstar_lite')) {
      ctx.strokeStyle =
        plannerId === 'dstar_lite' ? 'rgba(253, 186, 116, 0.32)' : 'rgba(226, 232, 240, 0.34)';
      ctx.lineWidth = Math.max(1, Math.min(cellW, cellH) * 0.08);
      ctx.beginPath();
      for (let idx = 0; idx < snapshot.parents.length; idx++) {
        const parentIdx = snapshot.parents[idx];
        if (parentIdx < 0) {
          continue;
        }
        const child = grid.coords(idx);
        const parent = grid.coords(parentIdx);
        const cx = this.toScreenX(child.x, cellW);
        const cy = this.toScreenY(child.y, cellH);
        const px = this.toScreenX(parent.x, cellW);
        const py = this.toScreenY(parent.y, cellH);
        const tx = cx + (px - cx) * 0.72;
        const ty = cy + (py - cy) * 0.72;
        ctx.moveTo(cx, cy);
        ctx.lineTo(tx, ty);
      }
      ctx.stroke();
    }

    // 8. Continuous / Kinematic tree edges (RRT* and Hybrid A*)
    if (!hasCompare && showTree && snapshot.treeEdges && snapshot.treeEdges.length > 0) {
      this.drawTreeEdges(snapshot.treeEdges, plannerId, cellW, cellH);
    }

    // 9. RRT* sample radius dashed circle & sample point
    if (
      !hasCompare &&
      plannerId === 'rrt_star' &&
      snapshot.samplePoint &&
      snapshot.status === 'running'
    ) {
      const sx = this.toScreenX(snapshot.samplePoint.x, cellW);
      const sy = this.toScreenY(snapshot.samplePoint.y, cellH);
      const radius = snapshot.sampleRadius ?? 0;

      ctx.save();
      if (radius > 0) {
        ctx.beginPath();
        ctx.setLineDash([5, 4]);
        ctx.ellipse(sx, sy, radius * cellW, radius * cellH, 0, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(56, 189, 248, 0.06)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.65)';
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Sample point dot
      ctx.beginPath();
      ctx.arc(sx, sy, Math.max(3, Math.min(cellW, cellH) * 0.18), 0, Math.PI * 2);
      ctx.fillStyle = '#38bdf8';
      ctx.fill();
      ctx.strokeStyle = '#e0f2fe';
      ctx.lineWidth = 1.4;
      ctx.stroke();
      ctx.restore();
    }

    // 10. RRT* rewired edges highlight (old dashed coral, new bright lime)
    if (!hasCompare && snapshot.rewiredEdges && snapshot.rewiredEdges.length > 0) {
      ctx.save();
      ctx.lineCap = 'round';
      for (const edge of snapshot.rewiredEdges) {
        // Old edge (removed) - dashed coral #f43f5e
        ctx.beginPath();
        ctx.setLineDash([5, 3]);
        ctx.strokeStyle = '#f43f5e';
        ctx.lineWidth = 2.1;
        ctx.moveTo(this.toScreenX(edge.oldFrom.x, cellW), this.toScreenY(edge.oldFrom.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
        ctx.stroke();

        // New edge (rewired) - bright lime #4ade80
        ctx.beginPath();
        ctx.setLineDash([]);
        ctx.strokeStyle = '#4ade80';
        ctx.lineWidth = 2.5;
        ctx.moveTo(this.toScreenX(edge.newFrom.x, cellW), this.toScreenY(edge.newFrom.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
        ctx.stroke();
      }
      ctx.restore();
    }

    // 11. Newly relaxed neighbors highlight (discrete planners)
    if (!hasCompare && (plannerId === 'astar' || plannerId === 'dstar_lite')) {
      for (const cell of snapshot.relaxedNeighbors) {
        const px = cell.x * cellW;
        const py = cell.y * cellH;
        ctx.strokeStyle = '#fbbf24';
        ctx.lineWidth = 2;
        ctx.strokeRect(px + 1.5, py + 1.5, Math.max(0, cellW - 3), Math.max(0, cellH - 3));
      }
    }

    // 12. Currently expanding cell highlight
    if (!hasCompare && snapshot.current && snapshot.status === 'running') {
      const px = snapshot.current.x * cellW;
      const py = snapshot.current.y * cellH;
      ctx.fillStyle =
        plannerId === 'hybrid_astar'
          ? 'rgba(167, 139, 250, 0.55)'
          : plannerId === 'rrt_star'
            ? 'rgba(74, 222, 128, 0.45)'
            : 'rgba(245, 158, 11, 0.6)';
      ctx.fillRect(px + 1, py + 1, Math.max(0, cellW - 2), Math.max(0, cellH - 2));
      ctx.strokeStyle = '#fef08a';
      ctx.lineWidth = 2;
      ctx.strokeRect(px + 1, py + 1, Math.max(0, cellW - 2), Math.max(0, cellH - 2));
    }

    // 13. Comparative Mode Simultaneous Overlay Paths
    if (hasCompare && options.compareOverlays) {
      this.drawCompareOverlays(options.compareOverlays, cellW, cellH);
    }

    // 14. Active Single-Planner Path & Hybrid A* Vehicle Bodies
    const startHeading = snapshot.startHeadingRad ?? options.startHeadingRad ?? 0;
    const goalHeading = snapshot.goalHeadingRad ?? options.goalHeadingRad ?? 0;
    const vehicleDims = snapshot.vehicleDimensions ?? DEFAULT_VEHICLE;

    if (!hasCompare) {
      if (plannerId === 'hybrid_astar' && showFootprints) {
        // Always preview start/goal vehicle silhouettes so heading constraints are clear
        this.drawVehicleOBB(
          { x: grid.start.x, y: grid.start.y, theta: startHeading },
          vehicleDims,
          cellW,
          cellH,
          'rgba(34, 197, 94, 0.16)',
          'rgba(74, 222, 128, 0.72)',
          '#86efac',
        );
        this.drawVehicleOBB(
          { x: grid.goal.x, y: grid.goal.y, theta: goalHeading },
          vehicleDims,
          cellW,
          cellH,
          'rgba(244, 63, 94, 0.16)',
          'rgba(251, 113, 133, 0.72)',
          '#fda4af',
        );

        // Intermediate pose footprints along solved trajectory
        if (snapshot.posePath && snapshot.posePath.length > 2) {
          const stride = Math.max(4, Math.floor(snapshot.posePath.length / 10));
          for (let i = stride; i < snapshot.posePath.length - 1; i += stride) {
            this.drawVehicleOBB(
              snapshot.posePath[i],
              vehicleDims,
              cellW,
              cellH,
              'rgba(167, 139, 250, 0.12)',
              'rgba(196, 181, 253, 0.48)',
              '#ddd6fe',
            );
          }
        }
      }

      this.drawSinglePlannerPath(snapshot, plannerId, cellW, cellH);

      // Animated vehicle preview for Hybrid A*
      if (plannerId === 'hybrid_astar' && options.animatedPose) {
        this.drawVehicleOBB(
          options.animatedPose,
          vehicleDims,
          cellW,
          cellH,
          'rgba(167, 139, 250, 0.58)',
          '#f5f3ff',
          '#fef08a',
          2.2,
          true,
        );
      }
    }

    // 15. Start & Goal markers (with Hybrid A* heading arrows & D* Lite robot badge)
    const showHybridHeadings =
      (!hasCompare && plannerId === 'hybrid_astar') ||
      (hasCompare &&
        Boolean(options.compareOverlays?.some((o) => o.id === 'hybrid_astar' && o.visible !== false)));

    if (!hasCompare && plannerId === 'dstar_lite' && snapshot.robotCell) {
      const moved =
        snapshot.robotCell.x !== grid.start.x || snapshot.robotCell.y !== grid.start.y;
      if (moved) {
        // Original start dimmed
        this.drawMarker(grid.start, 'rgba(34, 197, 94, 0.42)', '#e2e8f0', 'S', cellW, cellH, 0.34);
        // Active cyan robot badge
        this.drawRobotBadge(snapshot.robotCell, cellW, cellH);
      } else {
        this.drawMarker(grid.start, '#22c55e', '#052e16', 'S', cellW, cellH);
        this.drawRobotRing(snapshot.robotCell, cellW, cellH);
      }
    } else {
      this.drawMarker(grid.start, '#22c55e', '#052e16', 'S', cellW, cellH);
    }

    this.drawMarker(grid.goal, '#f43f5e', '#4c0519', 'G', cellW, cellH);

    if (showHybridHeadings) {
      this.drawHeadingArrow(grid.start, startHeading, '#bbf7d0', '#16a34a', cellW, cellH);
      this.drawHeadingArrow(grid.goal, goalHeading, '#fecdd3', '#e11d48', cellW, cellH);
    }

    // 16. Hover reticle
    if (options.hoverCell) {
      const px = options.hoverCell.x * cellW;
      const py = options.hoverCell.y * cellH;
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.9)';
      ctx.lineWidth = 1.8;
      ctx.strokeRect(px + 1, py + 1, Math.max(0, cellW - 2), Math.max(0, cellH - 2));
    }
  }

  private drawTreeEdges(
    edges: TreeEdge[],
    plannerId: PlannerId,
    cellW: number,
    cellH: number,
  ): void {
    const { ctx } = this;
    ctx.save();
    ctx.lineCap = 'round';

    if (plannerId === 'hybrid_astar') {
      // Forward arcs in translucent violet #a78bfa
      ctx.strokeStyle = 'rgba(167, 139, 250, 0.48)';
      ctx.lineWidth = 1.15;
      ctx.setLineDash([]);
      ctx.beginPath();
      for (const edge of edges) {
        if (edge.reverse) {
          continue;
        }
        ctx.moveTo(this.toScreenX(edge.from.x, cellW), this.toScreenY(edge.from.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
      }
      ctx.stroke();

      // Reverse arcs in dashed amber #fbbf24
      ctx.strokeStyle = 'rgba(251, 191, 36, 0.56)';
      ctx.lineWidth = 1.15;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      for (const edge of edges) {
        if (!edge.reverse) {
          continue;
        }
        ctx.moveTo(this.toScreenX(edge.from.x, cellW), this.toScreenY(edge.from.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
      }
      ctx.stroke();
    } else {
      // RRT* continuous tree edges in subtle emerald & sky blue
      ctx.lineWidth = 1.1;
      ctx.setLineDash([]);
      ctx.strokeStyle = 'rgba(34, 197, 94, 0.36)';
      ctx.beginPath();
      for (let i = 0; i < edges.length; i += 2) {
        const edge = edges[i];
        ctx.moveTo(this.toScreenX(edge.from.x, cellW), this.toScreenY(edge.from.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
      }
      ctx.stroke();

      ctx.strokeStyle = 'rgba(56, 189, 248, 0.30)';
      ctx.beginPath();
      for (let i = 1; i < edges.length; i += 2) {
        const edge = edges[i];
        ctx.moveTo(this.toScreenX(edge.from.x, cellW), this.toScreenY(edge.from.y, cellH));
        ctx.lineTo(this.toScreenX(edge.to.x, cellW), this.toScreenY(edge.to.y, cellH));
      }
      ctx.stroke();
    }

    ctx.restore();
  }

  private drawSinglePlannerPath(
    snapshot: PlannerSnapshot,
    plannerId: PlannerId,
    cellW: number,
    cellH: number,
  ): void {
    const { ctx } = this;
    const useContinuous =
      (plannerId === 'rrt_star' || plannerId === 'hybrid_astar') &&
      snapshot.continuousPath &&
      snapshot.continuousPath.length >= 2;
    const pts: ReadonlyArray<Vec2> = useContinuous
      ? (snapshot.continuousPath as Vec2[])
      : snapshot.path;

    if (pts.length === 0) {
      return;
    }

    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    const baseWidth = Math.max(2.4, Math.min(cellW, cellH) * 0.24);
    const glowWidth = Math.max(5.5, Math.min(cellW, cellH) * 0.54);

    if (plannerId === 'rrt_star') {
      // Golden-emerald continuous path
      ctx.strokeStyle = 'rgba(34, 197, 94, 0.32)';
      ctx.lineWidth = glowWidth;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      const first = pts[0];
      const last = pts[pts.length - 1];
      const grad = ctx.createLinearGradient(
        this.toScreenX(first.x, cellW),
        this.toScreenY(first.y, cellH),
        this.toScreenX(last.x, cellW),
        this.toScreenY(last.y, cellH),
      );
      grad.addColorStop(0, '#facc15');
      grad.addColorStop(1, '#34d399');
      ctx.strokeStyle = grad;
      ctx.lineWidth = baseWidth + 0.4;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.fillStyle = '#fef9c3';
      const dotR = Math.max(1.8, Math.min(cellW, cellH) * 0.12);
      for (const p of pts) {
        ctx.beginPath();
        ctx.arc(this.toScreenX(p.x, cellW), this.toScreenY(p.y, cellH), dotR, 0, Math.PI * 2);
        ctx.fill();
      }
    } else if (plannerId === 'hybrid_astar') {
      // Smooth curved Ackermann trajectory
      ctx.strokeStyle = 'rgba(167, 139, 250, 0.42)';
      ctx.lineWidth = glowWidth;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.strokeStyle = '#ddd6fe';
      ctx.lineWidth = baseWidth + 0.5;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.strokeStyle = '#a78bfa';
      ctx.lineWidth = Math.max(1.2, baseWidth * 0.55);
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();
    } else if (plannerId === 'dstar_lite') {
      ctx.strokeStyle = 'rgba(251, 146, 60, 0.36)';
      ctx.lineWidth = glowWidth;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = baseWidth + 0.3;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.fillStyle = '#ffedd5';
      const dotR = Math.max(1.5, Math.min(cellW, cellH) * 0.10);
      for (const p of pts) {
        ctx.beginPath();
        ctx.arc(this.toScreenX(p.x, cellW), this.toScreenY(p.y, cellH), dotR, 0, Math.PI * 2);
        ctx.fill();
      }
    } else {
      // A* classic yellow path
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
      ctx.lineWidth = glowWidth;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = baseWidth;
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();

      ctx.fillStyle = '#fef9c3';
      const dotR = Math.max(1.5, Math.min(cellW, cellH) * 0.11);
      for (const p of pts) {
        ctx.beginPath();
        ctx.arc(this.toScreenX(p.x, cellW), this.toScreenY(p.y, cellH), dotR, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    ctx.restore();
  }

  private drawCompareOverlays(
    overlays: CompareOverlay[],
    cellW: number,
    cellH: number,
  ): void {
    const { ctx } = this;
    const baseWidth = Math.max(2.6, Math.min(cellW, cellH) * 0.22);

    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    for (const overlay of overlays) {
      if (overlay.visible === false) {
        continue;
      }
      const pts: ReadonlyArray<Vec2> =
        overlay.continuousPath && overlay.continuousPath.length >= 2
          ? overlay.continuousPath
          : overlay.path;
      if (pts.length < 2) {
        continue;
      }

      // Soft outer halo for legibility on dark grid
      ctx.save();
      ctx.globalAlpha = 0.25;
      ctx.strokeStyle = overlay.color;
      ctx.lineWidth = baseWidth * 2.4;
      ctx.setLineDash([]);
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();
      ctx.restore();

      // Core colored line (D* Lite slightly dashed so A* & D* Lite stay distinguishable when identical)
      ctx.strokeStyle = overlay.color;
      ctx.lineWidth = overlay.id === 'astar' ? baseWidth + 0.8 : baseWidth;
      ctx.setLineDash(overlay.id === 'dstar_lite' ? [8, 6] : []);
      this.tracePoints(pts, cellW, cellH);
      ctx.stroke();
    }

    ctx.restore();
  }

  private drawVehicleOBB(
    pose: Pose2D,
    vehicle: VehicleDimensions,
    cellW: number,
    cellH: number,
    fill: string,
    stroke: string,
    headlightColor: string,
    lineWidth = 1.6,
    showHeadingLine = false,
  ): void {
    const { ctx } = this;
    const corners = getVehicleCorners(pose, vehicle);
    // Corner order from bicycle.ts: [frontLeft, frontRight, rearRight, rearLeft]
    ctx.save();
    ctx.beginPath();
    corners.forEach((c, idx) => {
      const sx = this.toScreenX(c.x, cellW);
      const sy = this.toScreenY(c.y, cellH);
      if (idx === 0) {
        ctx.moveTo(sx, sy);
      } else {
        ctx.lineTo(sx, sy);
      }
    });
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.strokeStyle = stroke;
    ctx.lineWidth = lineWidth;
    ctx.stroke();

    // Front bumper highlight edge (corners[0] -> corners[1])
    const flX = this.toScreenX(corners[0].x, cellW);
    const flY = this.toScreenY(corners[0].y, cellH);
    const frX = this.toScreenX(corners[1].x, cellW);
    const frY = this.toScreenY(corners[1].y, cellH);
    ctx.beginPath();
    ctx.strokeStyle = headlightColor;
    ctx.lineWidth = Math.max(2, lineWidth + 0.7);
    ctx.moveTo(flX, flY);
    ctx.lineTo(frX, frY);
    ctx.stroke();

    // Headlight dots
    const dotR = Math.max(1.5, Math.min(cellW, cellH) * 0.11);
    const hl1X = flX + (frX - flX) * 0.22;
    const hl1Y = flY + (frY - flY) * 0.22;
    const hl2X = flX + (frX - flX) * 0.78;
    const hl2Y = flY + (frY - flY) * 0.78;
    ctx.fillStyle = '#fef9c3';
    ctx.beginPath();
    ctx.arc(hl1X, hl1Y, dotR, 0, Math.PI * 2);
    ctx.arc(hl2X, hl2Y, dotR, 0, Math.PI * 2);
    ctx.fill();

    if (showHeadingLine) {
      const cx = this.toScreenX(pose.x, cellW);
      const cy = this.toScreenY(pose.y, cellH);
      const midX = (flX + frX) * 0.5;
      const midY = (flY + frY) * 0.5;
      ctx.beginPath();
      ctx.strokeStyle = '#fef08a';
      ctx.lineWidth = 2;
      ctx.moveTo(cx, cy);
      ctx.lineTo(midX, midY);
      ctx.stroke();
    }

    ctx.restore();
  }

  private drawHeadingArrow(
    cell: GridCell,
    theta: number,
    color: string,
    outlineColor: string,
    cellW: number,
    cellH: number,
  ): void {
    const { ctx } = this;
    const cx = this.toScreenX(cell.x, cellW);
    const cy = this.toScreenY(cell.y, cellH);
    const len = Math.max(14, Math.min(cellW, cellH) * 1.15);
    const tipX = cx + Math.cos(theta) * len;
    const tipY = cy + Math.sin(theta) * len;
    const headLen = Math.max(5.5, len * 0.34);

    ctx.save();
    ctx.lineCap = 'round';
    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    ctx.strokeStyle = color;
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    // Arrowhead
    const angle1 = theta + Math.PI * 0.8;
    const angle2 = theta - Math.PI * 0.8;
    ctx.fillStyle = color;
    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(tipX, tipY);
    ctx.lineTo(tipX + Math.cos(angle1) * headLen, tipY + Math.sin(angle1) * headLen);
    ctx.lineTo(tipX + Math.cos(angle2) * headLen, tipY + Math.sin(angle2) * headLen);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  private drawRobotRing(cell: GridCell, cellW: number, cellH: number): void {
    const { ctx } = this;
    const cx = this.toScreenX(cell.x, cellW);
    const cy = this.toScreenY(cell.y, cellH);
    const r = Math.max(8, Math.min(cellW, cellH) * 0.54);
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 2.2;
    ctx.setLineDash([4, 3]);
    ctx.stroke();
    ctx.restore();
  }

  private drawRobotBadge(cell: GridCell, cellW: number, cellH: number): void {
    const { ctx } = this;
    const cx = this.toScreenX(cell.x, cellW);
    const cy = this.toScreenY(cell.y, cellH);
    const r = Math.max(7, Math.min(cellW, cellH) * 0.46);

    ctx.save();
    // Outer cyan glow
    ctx.beginPath();
    ctx.arc(cx, cy, r + 3, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(34, 211, 238, 0.28)';
    ctx.fill();

    // Solid cyan robot badge
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fillStyle = '#06b6d4';
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = '#ecfeff';
    ctx.stroke();

    ctx.fillStyle = '#083344';
    ctx.font = `800 ${Math.max(9, Math.round(r * 1.15))}px "Segoe UI", sans-serif`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('R', cx, cy + 0.5);
    ctx.restore();
  }

  private tracePoints(pts: ReadonlyArray<Vec2>, cellW: number, cellH: number): void {
    const { ctx } = this;
    ctx.beginPath();
    pts.forEach((pt, i) => {
      const x = this.toScreenX(pt.x, cellW);
      const y = this.toScreenY(pt.y, cellH);
      if (i === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    });
  }

  private drawMarker(
    cell: GridCell,
    fill: string,
    textColor: string,
    label: string,
    cellW: number,
    cellH: number,
    scale = 0.42,
  ): void {
    const { ctx } = this;
    const cx = this.toScreenX(cell.x, cellW);
    const cy = this.toScreenY(cell.y, cellH);
    const radius = Math.max(5.5, Math.min(cellW, cellH) * scale);

    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#ffffff';
    ctx.stroke();

    ctx.fillStyle = textColor;
    ctx.font = `800 ${Math.max(8, Math.round(radius * 1.15))}px "Segoe UI", sans-serif`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, cx, cy + 0.5);
    ctx.restore();
  }

  private heatmapColor(ratio: number, plannerId: PlannerId): string {
    if (plannerId === 'hybrid_astar') {
      const r = Math.round(52 + ratio * 76);
      const g = Math.round(28 + ratio * 44);
      const b = Math.round(122 + (1 - ratio) * 58);
      return `rgba(${r}, ${g}, ${b}, 0.52)`;
    }
    if (plannerId === 'dstar_lite') {
      const r = Math.round(88 + ratio * 90);
      const g = Math.round(42 + ratio * 58);
      const b = Math.round(30 + (1 - ratio) * 48);
      return `rgba(${r}, ${g}, ${b}, 0.56)`;
    }
    // Deep indigo -> teal -> emerald-blue gradient reflecting accumulated cost g(n)
    const r = Math.round(18 + ratio * 38);
    const g = Math.round(48 + ratio * 92);
    const b = Math.round(108 + (1 - ratio) * 48);
    return `rgba(${r}, ${g}, ${b}, 0.72)`;
  }

  private toScreenX(x: number, cellW: number): number {
    return (x + 0.5) * cellW;
  }

  private toScreenY(y: number, cellH: number): number {
    return (y + 0.5) * cellH;
  }
}
