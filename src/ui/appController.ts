import { generateRandomMaze, type MazeStyle } from '../core/environment/mazeGenerator';
import { OccupancyGrid } from '../core/environment/occupancyGrid';
import { degToRad } from '../core/kinematics/bicycle';
import { AStarPlanner, DEFAULT_ASTAR_CONFIG, type AStarConfig } from '../core/planners/astar';
import {
  DEFAULT_DSTAR_LITE_CONFIG,
  DStarLitePlanner,
  type DStarLiteConfig,
} from '../core/planners/dstarLite';
import {
  DEFAULT_HYBRID_ASTAR_CONFIG,
  HybridAStarPlanner,
  type HybridAStarConfig,
} from '../core/planners/hybridAStar';
import type { PathPlanner } from '../core/planners/planner';
import {
  DEFAULT_RRT_STAR_CONFIG,
  RRTStarPlanner,
  type RRTStarConfig,
} from '../core/planners/rrtStar';
import { MAP_PRESETS, buildPresetGrid, type PresetId } from '../core/presets/maps';
import type {
  Connectivity,
  GridCell,
  HeuristicType,
  PlannerId,
  PlannerSnapshot,
  PlannerStatus,
  Pose2D,
} from '../core/types';
import { getTranslations, loadInitialLocale, saveLocale, type Locale } from '../i18n';
import type { ArenaMode } from '../i18n/translations';
import { CanvasRenderer, type CompareOverlay } from './canvasRenderer';

type EditorTool = 'draw' | 'erase' | 'start' | 'goal';

export interface AppControllerOptions {
  embedded?: boolean;
  initialLocale?: Locale;
  onLocaleChange?: (locale: Locale) => void;
  onToggleFullscreen?: () => void;
  isFullscreen?: () => boolean;
}

interface CompareResult {
  id: PlannerId;
  color: string;
  status: PlannerStatus;
  elapsedMs: number;
  nodesExpanded: number;
  pathLength: number;
  smoothnessDeg: number;
  minClearance: number;
  collisionFree: boolean;
  snapshot: PlannerSnapshot;
}

const PLANNER_COLORS: Record<PlannerId, string> = {
  astar: '#facc15',
  rrt_star: '#22c55e',
  dstar_lite: '#fb923c',
  hybrid_astar: '#a78bfa',
};

const DEFAULT_SPEEDS: Record<PlannerId, number> = {
  astar: 45,
  rrt_star: 120,
  dstar_lite: 60,
  hybrid_astar: 100,
};

const MODE_BADGE: Record<ArenaMode, string> = {
  astar: 'A*',
  rrt_star: 'R*',
  dstar_lite: 'D*',
  hybrid_astar: 'H*',
  compare: 'VS',
};

export class AppController {
  private readonly root: HTMLElement;
  private readonly options: AppControllerOptions;
  private locale: Locale;
  private mode: ArenaMode = 'astar';
  private presetId: PresetId = 'u_trap';
  private grid: OccupancyGrid = buildPresetGrid(this.presetId);

  // Separate planner instances & configs per algorithm
  private readonly astarPlanner = new AStarPlanner();
  private readonly rrtPlanner = new RRTStarPlanner();
  private readonly dstarPlanner = new DStarLitePlanner();
  private readonly hybridPlanner = new HybridAStarPlanner();

  private astarConfig: AStarConfig = { ...DEFAULT_ASTAR_CONFIG };
  private rrtConfig: RRTStarConfig = { ...DEFAULT_RRT_STAR_CONFIG };
  private dstarConfig: DStarLiteConfig = { ...DEFAULT_DSTAR_LITE_CONFIG };
  private hybridConfig: HybridAStarConfig = {
    ...DEFAULT_HYBRID_ASTAR_CONFIG,
    vehicle: { ...DEFAULT_HYBRID_ASTAR_CONFIG.vehicle },
  };

  private snapshot!: PlannerSnapshot;

  // View & editor state
  private tool: EditorTool = 'draw';
  private brushSize = 1;
  private showHeatmap = true;
  private showParents = true;
  private showTree = true;
  private showFootprints = true;
  private dstarLiveEdit = true;
  private stepsPerSec = DEFAULT_SPEEDS.astar;
  private mazeStyle: MazeStyle = 'braided';
  private customMazeInfo: { style: MazeStyle; seed: number } | null = null;

  // Compare state
  private compareResults: CompareResult[] = [];
  private compareStale = true;
  private compareVisibility: Record<PlannerId, boolean> = {
    astar: true,
    rrt_star: true,
    dstar_lite: true,
    hybrid_astar: true,
  };

  // Playback & animation state
  private isPlaying = false;
  private rafId: number | null = null;
  private lastFrameTime = 0;
  private stepAccumulator = 0;

  private autoWalkTimer: number | null = null;
  private vehicleAnimRafId: number | null = null;
  private vehicleAnimIndex = 0;
  private animatedPose: Pose2D | null = null;

  private isPointerDown = false;
  private hoverCell: GridCell | null = null;

  private renderer!: CanvasRenderer;
  private canvasEl!: HTMLCanvasElement;
  private readonly handleWindowResize = () => {
    this.renderer.resize(this.grid);
    this.draw();
  };

  constructor(root: HTMLElement, options: AppControllerOptions = {}) {
    this.root = root;
    this.options = options;
    this.locale = options.initialLocale ?? loadInitialLocale();
    document.documentElement.lang = this.locale === 'pt' ? 'pt-BR' : 'en';
    this.initActivePlanner();
    window.addEventListener('resize', this.handleWindowResize);
    this.renderShell();
    this.bindEvents();
    this.renderer.resize(this.grid);
    this.updateAllUI();
    this.draw();
  }

  public setLocale(locale: Locale): void {
    if (locale === this.locale) {
      return;
    }
    this.locale = locale;
    document.documentElement.lang = locale === 'pt' ? 'pt-BR' : 'en';
    saveLocale(locale);
    this.refreshShellKeepingState();
  }

  public selectMode(mode: ArenaMode, autoSolve = false): void {
    this.stopAllAnimations();
    this.mode = mode;
    if (mode !== 'compare') {
      this.stepsPerSec = DEFAULT_SPEEDS[mode];
      this.initActivePlanner();
      if (autoSolve) {
        this.snapshot = this.getActivePlanner().solve();
      }
    } else if (autoSolve || this.compareResults.length === 0 || this.compareStale) {
      this.runComparison();
    }
    this.refreshShellKeepingState();
  }

  public resize(): void {
    this.renderer.resize(this.grid);
    this.draw();
  }

  public syncFullscreenButton(): void {
    const btn = this.root.querySelector('#btn-arena-fullscreen') as HTMLButtonElement | null;
    if (!btn || !this.options.isFullscreen) {
      return;
    }
    const active = this.options.isFullscreen();
    btn.textContent =
      this.locale === 'pt'
        ? active
          ? '⤡ Sair'
          : '⤢ Tela Cheia'
        : active
          ? '⤡ Exit'
          : '⤢ Fullscreen';
    btn.setAttribute('aria-pressed', String(active));
  }

  private getActivePlanner(): PathPlanner<unknown> {
    switch (this.mode) {
      case 'rrt_star':
        return this.rrtPlanner;
      case 'dstar_lite':
        return this.dstarPlanner;
      case 'hybrid_astar':
        return this.hybridPlanner;
      case 'astar':
      case 'compare':
      default:
        return this.astarPlanner;
    }
  }

  private getPlannerName(id: PlannerId): string {
    const t = getTranslations(this.locale);
    switch (id) {
      case 'astar':
        return t.algorithms.astar;
      case 'rrt_star':
        return t.algorithms.rrtStar;
      case 'dstar_lite':
        return t.algorithms.dstarLite;
      case 'hybrid_astar':
        return t.algorithms.hybridAStar;
    }
  }

  private initActivePlanner(): void {
    this.stopVehicleAnimation();
    switch (this.mode) {
      case 'astar':
        this.astarPlanner.init(this.grid, this.astarConfig);
        this.snapshot = this.astarPlanner.getSnapshot();
        break;
      case 'rrt_star':
        this.rrtPlanner.init(this.grid, this.rrtConfig);
        this.snapshot = this.rrtPlanner.getSnapshot();
        break;
      case 'dstar_lite':
        this.dstarPlanner.init(this.grid, this.dstarConfig);
        this.snapshot = this.dstarPlanner.getSnapshot();
        break;
      case 'hybrid_astar':
        this.hybridPlanner.init(this.grid, this.hybridConfig);
        this.snapshot = this.hybridPlanner.getSnapshot();
        break;
      case 'compare':
        this.astarPlanner.init(this.grid, this.astarConfig);
        this.snapshot = this.astarPlanner.getSnapshot();
        break;
    }
  }

  private renderShell(): void {
    const t = getTranslations(this.locale);
    const presetOptions = MAP_PRESETS.map(
      (p) =>
        `<option value="${p.id}" ${p.id === this.presetId ? 'selected' : ''}>${t.presets[p.id].name}</option>`,
    ).join('');

    const isCompare = this.mode === 'compare';
    const isDstarLiveActive =
      this.mode === 'dstar_lite' &&
      this.dstarLiveEdit &&
      (this.snapshot.status === 'found' || this.snapshot.status === 'no_path');

    const isEmbedded = Boolean(this.options.embedded);
    const isFs = this.options.isFullscreen?.() ?? false;
    const fsLabel =
      this.locale === 'pt'
        ? isFs
          ? '⤡ Sair'
          : '⤢ Tela Cheia'
        : isFs
          ? '⤡ Exit'
          : '⤢ Fullscreen';

    this.root.innerHTML = `
      <div class="app-shell${isEmbedded ? ' embedded' : ''}">
        <header class="topbar${isEmbedded ? ' topbar-embedded' : ''}">
          ${
            isEmbedded
              ? ''
              : `
          <div class="topbar-head">
            <div class="brand">
              <div class="brand-mark">${MODE_BADGE[this.mode]}</div>
              <div class="brand-text">
                <h1>${t.appTitle}</h1>
                <p>${t.appSubtitle}</p>
              </div>
            </div>

            <div class="lang-toggle" role="group" aria-label="Language">
              <button class="lang-btn ${this.locale === 'pt' ? 'active' : ''}" data-lang="pt" type="button">PT</button>
              <button class="lang-btn ${this.locale === 'en' ? 'active' : ''}" data-lang="en" type="button">EN</button>
            </div>
          </div>
          `
          }

          <div class="topbar-controls">
            <div class="algo-pills" role="tablist">
              <button class="algo-pill ${this.mode === 'astar' ? 'active' : ''}" data-mode="astar" type="button">
                <i class="algo-dot" style="background:${PLANNER_COLORS.astar};"></i>${t.algorithms.astar}
              </button>
              <button class="algo-pill ${this.mode === 'rrt_star' ? 'active' : ''}" data-mode="rrt_star" type="button">
                <i class="algo-dot" style="background:${PLANNER_COLORS.rrt_star};"></i>${t.algorithms.rrtStar}
              </button>
              <button class="algo-pill ${this.mode === 'dstar_lite' ? 'active' : ''}" data-mode="dstar_lite" type="button">
                <i class="algo-dot" style="background:${PLANNER_COLORS.dstar_lite};"></i>${t.algorithms.dstarLite}
              </button>
              <button class="algo-pill ${this.mode === 'hybrid_astar' ? 'active' : ''}" data-mode="hybrid_astar" type="button">
                <i class="algo-dot" style="background:${PLANNER_COLORS.hybrid_astar};"></i>${t.algorithms.hybridAStar}
              </button>
              <button class="algo-pill ${this.mode === 'compare' ? 'active' : ''}" data-mode="compare" type="button">
                ${t.algorithms.compare}
              </button>
            </div>

            <div class="topbar-right-tools">
              <label class="inline-field">
                <span>${t.presetLabel}</span>
                <select id="preset-select">${presetOptions}</select>
              </label>
              ${
                this.options.onToggleFullscreen
                  ? `<button class="btn fs-btn" id="btn-arena-fullscreen" type="button" aria-pressed="${isFs}">${fsLabel}</button>`
                  : ''
              }
            </div>
          </div>
        </header>

        <div class="workspace">
          <main class="main-stage">
            <section class="panel canvas-panel">
              <div class="stage-header">
                <span class="preset-desc" id="preset-desc">${t.presets[this.presetId].desc}</span>
                <div class="stage-header-right">
                  <span class="live-badge" id="live-badge" style="display:${isDstarLiveActive ? 'inline-flex' : 'none'};">● LIVE</span>
                  <span class="status-badge" id="status-badge">${t.status[this.snapshot.status]}</span>
                </div>
              </div>

              <div class="canvas-wrap">
                <canvas id="grid-canvas"></canvas>
              </div>

              ${this.renderPlaybackBar()}

              <div class="legend" id="legend-bar">
                ${this.renderLegendItems()}
              </div>
            </section>

            ${isCompare ? this.renderCompareTablePanel() : ''}

            <section class="inspector-row">
              <div class="panel">
                <h2 class="panel-title">
                  <span>${t.narration.title}</span>
                  <span class="mono" id="narration-step">${t.narration.stepLabel} #0</span>
                </h2>
                <p class="narration-text" id="narration-text"></p>
              </div>

              <div class="panel">
                <h2 class="panel-title">
                  <span>${t.inspector.title}</span>
                  <span class="mono" id="inspector-coords">—</span>
                </h2>
                <div id="inspector-body"></div>
              </div>
            </section>
          </main>

          <aside class="sidebar">
            <section class="panel">
              <h2 class="panel-title">${t.editor.title}</h2>
              <div class="tool-grid">
                <button class="tool-btn ${this.tool === 'draw' ? 'active' : ''}" data-tool="draw" type="button">${t.editor.draw}</button>
                <button class="tool-btn ${this.tool === 'erase' ? 'active' : ''}" data-tool="erase" type="button">${t.editor.erase}</button>
                <button class="tool-btn ${this.tool === 'start' ? 'active' : ''}" data-tool="start" type="button">${t.editor.moveStart}</button>
                <button class="tool-btn ${this.tool === 'goal' ? 'active' : ''}" data-tool="goal" type="button">${t.editor.moveGoal}</button>
              </div>
              <div class="brush-row">
                <span class="inline-field">${t.editor.brush}:</span>
                <div class="brush-btns">
                  ${[1, 2, 3]
                    .map(
                      (s) =>
                        `<button class="mini-btn ${this.brushSize === s ? 'active' : ''}" data-brush="${s}" type="button">${s}×${s}</button>`,
                    )
                    .join('')}
                </div>
                <button class="btn btn-danger" id="btn-clear" type="button" style="padding:4px 8px;font-size:11px;">${t.editor.clearWalls}</button>
              </div>
              ${
                this.mode === 'dstar_lite'
                  ? `
                    <div class="live-mode-card ${this.dstarLiveEdit ? 'live-mode-active' : ''}" id="live-mode-card">
                      <label class="check-row" style="margin-bottom:2px;">
                        <input id="chk-dstar-live" type="checkbox" ${this.dstarLiveEdit ? 'checked' : ''} />
                        <span>${t.editor.liveDynamicMode}</span>
                      </label>
                      <p class="tiny-hint" style="margin:0;">${t.editor.liveDynamicHint}</p>
                    </div>
                  `
                  : `<p class="tiny-hint">${t.editor.hint}</p>`
              }
              <div class="maze-gen-box">
                <div class="maze-gen-title">${t.editor.mazeTitle}</div>
                <div class="maze-gen-controls">
                  <select id="maze-style-select" aria-label="${t.editor.mazeStyle}">
                    <option value="classic" ${this.mazeStyle === 'classic' ? 'selected' : ''}>${t.editor.mazeStyles.classic}</option>
                    <option value="braided" ${this.mazeStyle === 'braided' ? 'selected' : ''}>${t.editor.mazeStyles.braided}</option>
                    <option value="wide" ${this.mazeStyle === 'wide' ? 'selected' : ''}>${t.editor.mazeStyles.wide}</option>
                  </select>
                  <button class="btn btn-primary maze-gen-btn" id="btn-generate-maze" type="button">${t.editor.generateMaze}</button>
                </div>
              </div>
            </section>

            <section class="panel">
              ${this.renderSidebarParams()}
            </section>

            ${
              !isCompare
                ? `
                  <section class="panel">
                    <h2 class="panel-title">${t.metrics.title}</h2>
                    <div class="metrics-grid" id="metrics-grid"></div>
                  </section>
                `
                : ''
            }

            ${this.renderGuideCard()}
          </aside>
        </div>
      </div>
    `;

    this.canvasEl = this.root.querySelector('#grid-canvas') as HTMLCanvasElement;
    this.renderer = new CanvasRenderer(this.canvasEl);
  }

  private renderPlaybackBar(): string {
    const t = getTranslations(this.locale);
    if (this.mode === 'compare') {
      return `
        <div class="playback-bar">
          <div class="btn-group">
            <button class="btn btn-primary" id="btn-compare-run" type="button">${t.playback.runComparison}</button>
            <button class="btn" id="btn-export-json" type="button" ${this.compareResults.length === 0 ? 'disabled' : ''}>${t.compare.exportJson}</button>
            <button class="btn" id="btn-export-csv" type="button" ${this.compareResults.length === 0 ? 'disabled' : ''}>${t.compare.exportCsv}</button>
          </div>
          <span class="tiny-hint" style="margin:0;">${t.params.compareSeedNote}</span>
        </div>
      `;
    }

    const canAnimateVehicle =
      this.mode === 'hybrid_astar' &&
      Boolean(this.snapshot.posePath && this.snapshot.posePath.length >= 2);

    return `
      <div class="playback-bar">
        <div class="btn-group">
          <button class="btn btn-primary" id="btn-play" type="button">${this.isPlaying ? t.playback.pause : t.playback.play}</button>
          <button class="btn" id="btn-step" type="button">${t.playback.step}</button>
          <button class="btn" id="btn-instant" type="button">${t.playback.instant}</button>
          <button class="btn" id="btn-reset" type="button">${t.playback.reset}</button>
          ${
            this.mode === 'hybrid_astar'
              ? `<button class="btn btn-violet" id="btn-animate-vehicle" type="button" ${canAnimateVehicle ? '' : 'disabled'}>${this.vehicleAnimRafId !== null ? t.playback.stopVehicle : t.playback.animateVehicle}</button>`
              : ''
          }
        </div>

        <label class="speed-control">
          <span>${t.playback.speed}:</span>
          <input id="speed-slider" type="range" min="1" max="300" value="${this.stepsPerSec}" />
          <span class="mono" id="speed-value">${this.stepsPerSec} ${t.playback.stepsPerSec}</span>
        </label>
      </div>
    `;
  }

  private renderLegendItems(): string {
    const t = getTranslations(this.locale);
    const commonStartGoal = `
      <span class="legend-item"><i class="swatch swatch-circle" style="background:#22c55e;"></i>${t.legend.start}</span>
      <span class="legend-item"><i class="swatch swatch-circle" style="background:#f43f5e;"></i>${t.legend.goal}</span>
      <span class="legend-item"><i class="swatch" style="background:#334155;"></i>${t.legend.obstacle}</span>
    `;

    switch (this.mode) {
      case 'rrt_star':
        return `
          ${commonStartGoal}
          <span class="legend-item"><i class="swatch swatch-line" style="background:#22c55e;"></i>${t.legend.rrtTree}</span>
          <span class="legend-item"><i class="swatch swatch-circle" style="background:rgba(56,189,248,0.45);border-color:#38bdf8;"></i>${t.legend.rrtSample}</span>
          <span class="legend-item"><i class="swatch swatch-dashed" style="color:#f43f5e;"></i>${t.legend.rrtRewireOld}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:#4ade80;"></i>${t.legend.rrtRewireNew}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:linear-gradient(90deg,#facc15,#34d399);"></i>${t.legend.rrtPath}</span>
        `;
      case 'dstar_lite':
        return `
          ${commonStartGoal}
          <span class="legend-item"><i class="swatch swatch-circle" style="background:#06b6d4;border-color:#ecfeff;"></i>${t.legend.dstarRobot}</span>
          <span class="legend-item"><i class="swatch" style="background:rgba(251,146,60,0.35);border-color:#fdba74;"></i>${t.legend.open}</span>
          <span class="legend-item"><i class="swatch" style="background:#7c2d12;"></i>${t.legend.closed}</span>
          <span class="legend-item"><i class="swatch" style="background:rgba(245,158,11,0.5);border-color:#fbbf24;"></i>${t.legend.dstarRecalc}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:#fb923c;"></i>${t.legend.path}</span>
        `;
      case 'hybrid_astar':
        return `
          ${commonStartGoal}
          <span class="legend-item"><i class="swatch swatch-line" style="background:#a78bfa;"></i>${t.legend.hybridForward}</span>
          <span class="legend-item"><i class="swatch swatch-dashed" style="color:#fbbf24;"></i>${t.legend.hybridReverse}</span>
          <span class="legend-item"><i class="swatch" style="background:rgba(167,139,250,0.3);border-color:#c4b5fd;"></i>${t.legend.hybridVehicle}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:#bbf7d0;"></i>${t.legend.hybridHeading}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:#ddd6fe;"></i>${t.legend.path}</span>
        `;
      case 'compare':
        return `
          ${commonStartGoal}
          <span class="legend-item"><i class="swatch swatch-line" style="background:${PLANNER_COLORS.astar};"></i>${t.legend.compareAstar}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:${PLANNER_COLORS.rrt_star};"></i>${t.legend.compareRrt}</span>
          <span class="legend-item"><i class="swatch swatch-dashed" style="color:${PLANNER_COLORS.dstar_lite};"></i>${t.legend.compareDstar}</span>
          <span class="legend-item"><i class="swatch swatch-line" style="background:${PLANNER_COLORS.hybrid_astar};"></i>${t.legend.compareHybrid}</span>
        `;
      case 'astar':
      default:
        return `
          ${commonStartGoal}
          <span class="legend-item"><i class="swatch" style="background:rgba(56,189,248,0.45);border-color:#7dd3fc;"></i>${t.legend.open}</span>
          <span class="legend-item"><i class="swatch" style="background:#1e568c;"></i>${t.legend.closed}</span>
          <span class="legend-item"><i class="swatch" style="background:#f59e0b;"></i>${t.legend.current}</span>
          <span class="legend-item"><i class="swatch" style="background:transparent;border:2px solid #fbbf24;"></i>${t.legend.relaxed}</span>
          <span class="legend-item"><i class="swatch" style="background:#facc15;"></i>${t.legend.path}</span>
        `;
    }
  }

  private renderSidebarParams(): string {
    const t = getTranslations(this.locale);

    switch (this.mode) {
      case 'astar':
        return `
          <h2 class="panel-title">${t.params.titleAstar}</h2>
          <div class="field">
            <div class="field-label"><span>${t.params.heuristic}</span></div>
            <select id="heuristic-select">
              <option value="octile" ${this.astarConfig.heuristic === 'octile' ? 'selected' : ''}>${t.params.heuristics.octile}</option>
              <option value="euclidean" ${this.astarConfig.heuristic === 'euclidean' ? 'selected' : ''}>${t.params.heuristics.euclidean}</option>
              <option value="manhattan" ${this.astarConfig.heuristic === 'manhattan' ? 'selected' : ''}>${t.params.heuristics.manhattan}</option>
            </select>
          </div>
          <div class="field">
            <div class="field-label"><span>${t.params.connectivity}</span></div>
            <div class="seg-control">
              <button class="tool-btn ${this.astarConfig.connectivity === 4 ? 'active' : ''}" data-conn="4" type="button">${t.params.conn4}</button>
              <button class="tool-btn ${this.astarConfig.connectivity === 8 ? 'active' : ''}" data-conn="8" type="button">${t.params.conn8}</button>
            </div>
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.weight}</span>
              <strong class="mono" id="weight-value">${this.astarConfig.weight.toFixed(1)}</strong>
            </div>
            <input id="weight-slider" type="range" min="1" max="3" step="0.1" value="${this.astarConfig.weight}" />
            <div class="field-hint" id="weight-hint"></div>
          </div>
          <label class="check-row">
            <input id="chk-corner" type="checkbox" ${this.astarConfig.allowCornerCutting ? 'checked' : ''} />
            <span>${t.params.allowCornerCutting}</span>
          </label>
          <label class="check-row">
            <input id="chk-heatmap" type="checkbox" ${this.showHeatmap ? 'checked' : ''} />
            <span>${t.params.showHeatmap}</span>
          </label>
          <label class="check-row" style="margin-bottom:0;">
            <input id="chk-parents" type="checkbox" ${this.showParents ? 'checked' : ''} />
            <span>${t.params.showParents}</span>
          </label>
        `;

      case 'rrt_star':
        return `
          <h2 class="panel-title">${t.params.titleRrtStar}</h2>
          <div class="field">
            <div class="field-label">
              <span>${t.params.stepSize}</span>
              <strong class="mono" id="rrt-step-val">${this.rrtConfig.stepSize.toFixed(1)}</strong>
            </div>
            <input id="rrt-step-slider" type="range" min="0.5" max="5.0" step="0.1" value="${this.rrtConfig.stepSize}" />
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.rewireRadius}</span>
              <strong class="mono" id="rrt-rewire-val">${this.rrtConfig.rewireRadius.toFixed(1)}</strong>
            </div>
            <input id="rrt-rewire-slider" type="range" min="1.0" max="10.0" step="0.2" value="${this.rrtConfig.rewireRadius}" />
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.goalBias}</span>
              <strong class="mono" id="rrt-bias-val">${Math.round(this.rrtConfig.goalBias * 100)}%</strong>
            </div>
            <input id="rrt-bias-slider" type="range" min="0" max="0.5" step="0.02" value="${this.rrtConfig.goalBias}" />
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.maxIterations}</span>
              <strong class="mono" id="rrt-iter-val">${this.rrtConfig.maxIterations}</strong>
            </div>
            <input id="rrt-iter-slider" type="range" min="100" max="3000" step="100" value="${this.rrtConfig.maxIterations}" />
          </div>
          <div class="field">
            <div class="field-label"><span>${t.params.seed}</span></div>
            <div class="seed-row">
              <input id="rrt-seed-input" type="number" step="1" min="0" max="999999" value="${this.rrtConfig.seed}" />
              <button class="btn btn-success" id="btn-new-seed" type="button" style="padding:5px 9px;font-size:11.5px;">${t.params.newSeed}</button>
            </div>
          </div>
          <label class="check-row" style="margin-bottom:0;">
            <input id="chk-show-tree" type="checkbox" ${this.showTree ? 'checked' : ''} />
            <span>${t.params.showTree}</span>
          </label>
        `;

      case 'dstar_lite':
        return `
          <h2 class="panel-title">${t.params.titleDstarLite}</h2>
          <div class="field">
            <div class="field-label"><span>${t.params.heuristic}</span></div>
            <select id="dstar-heuristic-select">
              <option value="octile" ${this.dstarConfig.heuristic === 'octile' ? 'selected' : ''}>${t.params.heuristics.octile}</option>
              <option value="euclidean" ${this.dstarConfig.heuristic === 'euclidean' ? 'selected' : ''}>${t.params.heuristics.euclidean}</option>
              <option value="manhattan" ${this.dstarConfig.heuristic === 'manhattan' ? 'selected' : ''}>${t.params.heuristics.manhattan}</option>
            </select>
          </div>
          <div class="field">
            <div class="field-label"><span>${t.params.connectivity}</span></div>
            <div class="seg-control">
              <button class="tool-btn ${this.dstarConfig.connectivity === 4 ? 'active' : ''}" data-dstar-conn="4" type="button">${t.params.conn4}</button>
              <button class="tool-btn ${this.dstarConfig.connectivity === 8 ? 'active' : ''}" data-dstar-conn="8" type="button">${t.params.conn8}</button>
            </div>
          </div>
          <label class="check-row">
            <input id="chk-dstar-corner" type="checkbox" ${this.dstarConfig.allowCornerCutting ? 'checked' : ''} />
            <span>${t.params.allowCornerCutting}</span>
          </label>
          <label class="check-row">
            <input id="chk-heatmap" type="checkbox" ${this.showHeatmap ? 'checked' : ''} />
            <span>${t.params.showHeatmap}</span>
          </label>
          <label class="check-row">
            <input id="chk-parents" type="checkbox" ${this.showParents ? 'checked' : ''} />
            <span>${t.params.showParents}</span>
          </label>

          <div class="field" style="margin-top:8px;">
            <div class="field-label"><span>${t.params.robotControlsTitle}</span></div>
            <div class="dstar-actions">
              <button class="btn btn-orange" id="btn-dstar-advance" type="button">${t.playback.advanceRobot}</button>
              <button class="btn" id="btn-dstar-autowalk" type="button">${this.autoWalkTimer !== null ? t.playback.stopWalk : t.playback.autoWalk}</button>
            </div>
            <p class="tiny-hint" id="dstar-walk-hint" style="margin:0;">${t.params.dstarNeedsSolve}</p>
          </div>

          <div class="scoreboard" id="dstar-scoreboard"></div>
        `;

      case 'hybrid_astar':
        return `
          <h2 class="panel-title">${t.params.titleHybridAStar}</h2>
          <div class="field">
            <div class="field-label">
              <span>${t.params.startHeading}</span>
              <strong class="mono" id="hyb-start-val">${this.hybridConfig.startHeadingDeg}°</strong>
            </div>
            <input id="hyb-start-slider" type="range" min="-180" max="180" step="5" value="${this.hybridConfig.startHeadingDeg}" />
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.goalHeading}</span>
              <strong class="mono" id="hyb-goal-val">${this.hybridConfig.goalHeadingDeg}°</strong>
            </div>
            <input id="hyb-goal-slider" type="range" min="-180" max="180" step="5" value="${this.hybridConfig.goalHeadingDeg}" />
          </div>
          <label class="check-row">
            <input id="chk-hyb-reverse" type="checkbox" ${this.hybridConfig.allowReverse ? 'checked' : ''} />
            <span>${t.params.allowReverse}</span>
          </label>
          <div class="field">
            <div class="field-label">
              <span>${t.params.reversePenalty}</span>
              <strong class="mono" id="hyb-revpen-val">${this.hybridConfig.reversePenalty.toFixed(1)}</strong>
            </div>
            <input id="hyb-revpen-slider" type="range" min="1.0" max="5.0" step="0.2" value="${this.hybridConfig.reversePenalty}" />
          </div>
          <div class="field">
            <div class="field-label">
              <span>${t.params.stepLength}</span>
              <strong class="mono" id="hyb-step-val">${this.hybridConfig.stepLength.toFixed(1)}</strong>
            </div>
            <input id="hyb-step-slider" type="range" min="0.6" max="2.5" step="0.1" value="${this.hybridConfig.stepLength}" />
          </div>
          <label class="check-row">
            <input id="chk-show-tree" type="checkbox" ${this.showTree ? 'checked' : ''} />
            <span>${t.params.showTreeArcs}</span>
          </label>
          <label class="check-row">
            <input id="chk-show-footprints" type="checkbox" ${this.showFootprints ? 'checked' : ''} />
            <span>${t.params.showFootprints}</span>
          </label>
          <label class="check-row" style="margin-bottom:0;">
            <input id="chk-heatmap" type="checkbox" ${this.showHeatmap ? 'checked' : ''} />
            <span>${t.params.showHeatmap}</span>
          </label>
        `;

      case 'compare':
        return `
          <h2 class="panel-title">${t.params.titleCompare}</h2>
          <p class="tiny-hint" style="margin:0 0 8px;">${t.params.compareDesc}</p>
          <div class="field">
            <div class="field-label"><span>${t.params.compareOverlaysTitle}</span></div>
            <div class="compare-overlay-list">
              ${(['astar', 'rrt_star', 'dstar_lite', 'hybrid_astar'] as PlannerId[])
                .map(
                  (id) => `
                    <label class="overlay-chip">
                      <input type="checkbox" data-overlay="${id}" ${this.compareVisibility[id] ? 'checked' : ''} />
                      <i class="algo-dot" style="background:${PLANNER_COLORS[id]};"></i>
                      <span>${this.getPlannerName(id)}</span>
                    </label>
                  `,
                )
                .join('')}
            </div>
          </div>
          <button class="btn btn-primary" id="btn-compare-run-side" type="button" style="width:100%;">${t.playback.runComparison}</button>
          <p class="tiny-hint">${t.params.compareSeedNote}</p>
          <div class="stale-hint" id="compare-stale-hint" style="display:${this.compareStale && this.compareResults.length > 0 ? 'block' : 'none'};">${t.params.compareStaleHint}</div>
        `;
    }
  }

  private renderCompareTablePanel(): string {
    const t = getTranslations(this.locale);
    return `
      <section class="panel compare-panel">
        <div class="compare-header">
          <h2 class="panel-title" style="margin:0;">${t.compare.title}</h2>
          <div class="compare-actions">
            <button class="btn" id="btn-export-json-tbl" type="button" style="padding:4px 9px;font-size:11.5px;" ${this.compareResults.length === 0 ? 'disabled' : ''}>${t.compare.exportJson}</button>
            <button class="btn" id="btn-export-csv-tbl" type="button" style="padding:4px 9px;font-size:11.5px;" ${this.compareResults.length === 0 ? 'disabled' : ''}>${t.compare.exportCsv}</button>
          </div>
        </div>
        <div class="compare-table-wrap" id="compare-table-wrap"></div>
      </section>
    `;
  }

  private renderGuideCard(): string {
    const t = getTranslations(this.locale);
    const guide = t.guides[this.mode];
    return `
      <section class="panel">
        <h2 class="panel-title">${guide.title}</h2>
        <div class="formula-box">${guide.formula}</div>
        <p class="tiny-hint" style="margin:0 0 5px;text-align:center;">${guide.formulaCaption}</p>
        <ul class="guide-list">
          ${guide.bullets.map((b) => `<li>${b}</li>`).join('')}
        </ul>
        <div class="tip-box">
          <strong>${guide.tryTipTitle}</strong>
          ${guide.tryTipBody}
        </div>
      </section>
    `;
  }

  private bindEvents(): void {
    // Language toggle
    this.root.querySelectorAll<HTMLButtonElement>('[data-lang]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const nextLang = btn.dataset.lang as Locale;
        if (nextLang !== this.locale) {
          this.locale = nextLang;
          document.documentElement.lang = nextLang === 'pt' ? 'pt-BR' : 'en';
          saveLocale(nextLang);
          this.options.onLocaleChange?.(nextLang);
          this.refreshShellKeepingState();
        }
      });
    });

    // Fullscreen toggle (when embedded in landing page)
    this.root.querySelector('#btn-arena-fullscreen')?.addEventListener('click', () => {
      this.options.onToggleFullscreen?.();
    });

    // Algorithm mode tabs
    this.root.querySelectorAll<HTMLButtonElement>('[data-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const nextMode = btn.dataset.mode as ArenaMode;
        if (nextMode === this.mode) {
          return;
        }
        this.stopAllAnimations();
        this.mode = nextMode;
        if (nextMode !== 'compare') {
          this.stepsPerSec = DEFAULT_SPEEDS[nextMode];
          this.initActivePlanner();
        } else if (this.compareResults.length === 0 || this.compareStale) {
          this.runComparison();
        }
        this.refreshShellKeepingState();
      });
    });

    // Preset selector
    const presetSelect = this.root.querySelector('#preset-select') as HTMLSelectElement | null;
    presetSelect?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.presetId = presetSelect.value as PresetId;
      this.customMazeInfo = null;
      this.grid = buildPresetGrid(this.presetId);
      this.compareStale = true;
      if (this.mode === 'compare') {
        this.runComparison();
      } else {
        this.initActivePlanner();
      }
      this.updateAllUI();
      this.draw();
    });

    // Playback buttons
    this.root.querySelector('#btn-play')?.addEventListener('click', () => {
      if (this.isPlaying) {
        this.stopPlayback();
      } else {
        this.startPlayback();
      }
    });

    this.root.querySelector('#btn-step')?.addEventListener('click', () => {
      this.stopPlayback();
      this.stopAutoWalk();
      this.stopVehicleAnimation();
      this.snapshot = this.getActivePlanner().step();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelector('#btn-instant')?.addEventListener('click', () => {
      this.stopPlayback();
      this.stopAutoWalk();
      this.stopVehicleAnimation();
      const planner = this.getActivePlanner();
      if (this.snapshot.status === 'found' || this.snapshot.status === 'no_path') {
        this.initActivePlanner();
      }
      this.snapshot = planner.solve();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelector('#btn-reset')?.addEventListener('click', () => {
      this.stopAllAnimations();
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelector('#btn-animate-vehicle')?.addEventListener('click', () => {
      if (this.vehicleAnimRafId !== null) {
        this.stopVehicleAnimation();
      } else {
        this.startVehicleAnimation();
      }
      this.updatePlaybackButtons();
      this.draw();
    });

    const speedSlider = this.root.querySelector('#speed-slider') as HTMLInputElement | null;
    speedSlider?.addEventListener('input', () => {
      this.stepsPerSec = Number(speedSlider.value);
      const t = getTranslations(this.locale);
      const speedVal = this.root.querySelector('#speed-value');
      if (speedVal) {
        speedVal.textContent = `${this.stepsPerSec} ${t.playback.stepsPerSec}`;
      }
    });

    // Compare actions
    this.root.querySelector('#btn-compare-run')?.addEventListener('click', () => {
      this.runComparison();
      this.updateAllUI();
      this.draw();
    });
    this.root.querySelector('#btn-compare-run-side')?.addEventListener('click', () => {
      this.runComparison();
      this.updateAllUI();
      this.draw();
    });
    this.root.querySelector('#btn-export-json')?.addEventListener('click', () => this.exportJSON());
    this.root.querySelector('#btn-export-csv')?.addEventListener('click', () => this.exportCSV());
    this.root.querySelector('#btn-export-json-tbl')?.addEventListener('click', () => this.exportJSON());
    this.root.querySelector('#btn-export-csv-tbl')?.addEventListener('click', () => this.exportCSV());

    this.root.querySelectorAll<HTMLInputElement>('[data-overlay]').forEach((chk) => {
      chk.addEventListener('change', () => {
        const id = chk.dataset.overlay as PlannerId;
        this.compareVisibility[id] = chk.checked;
        this.draw();
      });
    });

    // Editor tools
    this.root.querySelectorAll<HTMLButtonElement>('[data-tool]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.tool = btn.dataset.tool as EditorTool;
        this.root.querySelectorAll('[data-tool]').forEach((el) => el.classList.remove('active'));
        btn.classList.add('active');
      });
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-brush]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.brushSize = Number(btn.dataset.brush);
        this.root.querySelectorAll('[data-brush]').forEach((el) => el.classList.remove('active'));
        btn.classList.add('active');
      });
    });

    this.root.querySelector('#btn-clear')?.addEventListener('click', () => {
      this.stopAllAnimations();
      this.customMazeInfo = null;
      this.grid.clear();
      this.compareStale = true;
      if (this.mode === 'compare') {
        this.astarPlanner.init(this.grid, this.astarConfig);
      } else {
        this.initActivePlanner();
      }
      this.updateAllUI();
      this.draw();
    });

    // Random maze generator controls
    const mazeStyleSelect = this.root.querySelector('#maze-style-select') as HTMLSelectElement | null;
    mazeStyleSelect?.addEventListener('change', () => {
      this.mazeStyle = mazeStyleSelect.value as MazeStyle;
    });

    this.root.querySelector('#btn-generate-maze')?.addEventListener('click', () => {
      this.stopAllAnimations();
      const seed = Math.floor(Math.random() * 999999) + 1;
      const result = generateRandomMaze({
        width: this.grid.width,
        height: this.grid.height,
        cellSizeMeters: this.grid.cellSizeMeters,
        style: this.mazeStyle,
        seed,
      });
      this.grid = result.grid;
      this.customMazeInfo = { style: result.style, seed: result.seed };
      this.compareStale = true;
      if (this.mode === 'compare') {
        this.runComparison();
      } else {
        this.initActivePlanner();
      }
      this.updateAllUI();
      this.draw();
    });

    // A* controls
    const heuristicSelect = this.root.querySelector('#heuristic-select') as HTMLSelectElement | null;
    heuristicSelect?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.astarConfig.heuristic = heuristicSelect.value as HeuristicType;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-conn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.stopAllAnimations();
        this.astarConfig.connectivity = Number(btn.dataset.conn) as Connectivity;
        this.root.querySelectorAll('[data-conn]').forEach((el) => el.classList.remove('active'));
        btn.classList.add('active');
        this.compareStale = true;
        this.initActivePlanner();
        this.updateAllUI();
        this.draw();
      });
    });

    const weightSlider = this.root.querySelector('#weight-slider') as HTMLInputElement | null;
    weightSlider?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.astarConfig.weight = Number(weightSlider.value);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const chkCorner = this.root.querySelector('#chk-corner') as HTMLInputElement | null;
    chkCorner?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.astarConfig.allowCornerCutting = chkCorner.checked;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    // Shared display toggles
    const chkHeatmap = this.root.querySelector('#chk-heatmap') as HTMLInputElement | null;
    chkHeatmap?.addEventListener('change', () => {
      this.showHeatmap = chkHeatmap.checked;
      this.draw();
    });

    const chkParents = this.root.querySelector('#chk-parents') as HTMLInputElement | null;
    chkParents?.addEventListener('change', () => {
      this.showParents = chkParents.checked;
      this.draw();
    });

    const chkShowTree = this.root.querySelector('#chk-show-tree') as HTMLInputElement | null;
    chkShowTree?.addEventListener('change', () => {
      this.showTree = chkShowTree.checked;
      this.draw();
    });

    const chkShowFootprints = this.root.querySelector('#chk-show-footprints') as HTMLInputElement | null;
    chkShowFootprints?.addEventListener('change', () => {
      this.showFootprints = chkShowFootprints.checked;
      this.draw();
    });

    // RRT* controls
    const rrtStep = this.root.querySelector('#rrt-step-slider') as HTMLInputElement | null;
    rrtStep?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.rrtConfig.stepSize = Number(rrtStep.value);
      const val = this.root.querySelector('#rrt-step-val');
      if (val) val.textContent = this.rrtConfig.stepSize.toFixed(1);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const rrtRewire = this.root.querySelector('#rrt-rewire-slider') as HTMLInputElement | null;
    rrtRewire?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.rrtConfig.rewireRadius = Number(rrtRewire.value);
      const val = this.root.querySelector('#rrt-rewire-val');
      if (val) val.textContent = this.rrtConfig.rewireRadius.toFixed(1);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const rrtBias = this.root.querySelector('#rrt-bias-slider') as HTMLInputElement | null;
    rrtBias?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.rrtConfig.goalBias = Number(rrtBias.value);
      const val = this.root.querySelector('#rrt-bias-val');
      if (val) val.textContent = `${Math.round(this.rrtConfig.goalBias * 100)}%`;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const rrtIter = this.root.querySelector('#rrt-iter-slider') as HTMLInputElement | null;
    rrtIter?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.rrtConfig.maxIterations = Number(rrtIter.value);
      const val = this.root.querySelector('#rrt-iter-val');
      if (val) val.textContent = String(this.rrtConfig.maxIterations);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const rrtSeedInput = this.root.querySelector('#rrt-seed-input') as HTMLInputElement | null;
    rrtSeedInput?.addEventListener('change', () => {
      const parsed = Math.max(0, Math.floor(Number(rrtSeedInput.value) || 0));
      this.rrtConfig.seed = parsed;
      rrtSeedInput.value = String(parsed);
      this.stopAllAnimations();
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelector('#btn-new-seed')?.addEventListener('click', () => {
      const nextSeed = Math.floor(Math.random() * 99999) + 1;
      this.rrtConfig.seed = nextSeed;
      if (rrtSeedInput) {
        rrtSeedInput.value = String(nextSeed);
      }
      this.stopAllAnimations();
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    // D* Lite controls
    const dstarHeur = this.root.querySelector('#dstar-heuristic-select') as HTMLSelectElement | null;
    dstarHeur?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.dstarConfig.heuristic = dstarHeur.value as HeuristicType;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-dstar-conn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.stopAllAnimations();
        this.dstarConfig.connectivity = Number(btn.dataset.dstarConn) as Connectivity;
        this.root.querySelectorAll('[data-dstar-conn]').forEach((el) => el.classList.remove('active'));
        btn.classList.add('active');
        this.compareStale = true;
        this.initActivePlanner();
        this.updateAllUI();
        this.draw();
      });
    });

    const dstarCorner = this.root.querySelector('#chk-dstar-corner') as HTMLInputElement | null;
    dstarCorner?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.dstarConfig.allowCornerCutting = dstarCorner.checked;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const dstarLive = this.root.querySelector('#chk-dstar-live') as HTMLInputElement | null;
    dstarLive?.addEventListener('change', () => {
      this.dstarLiveEdit = dstarLive.checked;
      this.updateDstarControls();
    });

    this.root.querySelector('#btn-dstar-advance')?.addEventListener('click', () => {
      if (this.mode !== 'dstar_lite') return;
      this.stopPlayback();
      this.snapshot = this.dstarPlanner.advanceRobot();
      this.updateAllUI();
      this.draw();
    });

    this.root.querySelector('#btn-dstar-autowalk')?.addEventListener('click', () => {
      if (this.autoWalkTimer !== null) {
        this.stopAutoWalk();
      } else {
        this.startAutoWalk();
      }
      this.updateDstarControls();
    });

    // Hybrid A* controls
    const hybStart = this.root.querySelector('#hyb-start-slider') as HTMLInputElement | null;
    hybStart?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.hybridConfig.startHeadingDeg = Number(hybStart.value);
      const val = this.root.querySelector('#hyb-start-val');
      if (val) val.textContent = `${this.hybridConfig.startHeadingDeg}°`;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const hybGoal = this.root.querySelector('#hyb-goal-slider') as HTMLInputElement | null;
    hybGoal?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.hybridConfig.goalHeadingDeg = Number(hybGoal.value);
      const val = this.root.querySelector('#hyb-goal-val');
      if (val) val.textContent = `${this.hybridConfig.goalHeadingDeg}°`;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const hybReverse = this.root.querySelector('#chk-hyb-reverse') as HTMLInputElement | null;
    hybReverse?.addEventListener('change', () => {
      this.stopAllAnimations();
      this.hybridConfig.allowReverse = hybReverse.checked;
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const hybRevPen = this.root.querySelector('#hyb-revpen-slider') as HTMLInputElement | null;
    hybRevPen?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.hybridConfig.reversePenalty = Number(hybRevPen.value);
      const val = this.root.querySelector('#hyb-revpen-val');
      if (val) val.textContent = this.hybridConfig.reversePenalty.toFixed(1);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    const hybStep = this.root.querySelector('#hyb-step-slider') as HTMLInputElement | null;
    hybStep?.addEventListener('input', () => {
      this.stopAllAnimations();
      this.hybridConfig.stepLength = Number(hybStep.value);
      const val = this.root.querySelector('#hyb-step-val');
      if (val) val.textContent = this.hybridConfig.stepLength.toFixed(1);
      this.compareStale = true;
      this.initActivePlanner();
      this.updateAllUI();
      this.draw();
    });

    // Canvas pointer interactions
    this.canvasEl.addEventListener('pointerdown', (e) => {
      this.isPointerDown = true;
      this.canvasEl.setPointerCapture(e.pointerId);
      const cell = this.renderer.screenToCell(e.clientX, e.clientY, this.grid);
      if (cell) {
        this.hoverCell = cell;
        this.applyTool(cell);
      }
    });

    this.canvasEl.addEventListener('pointermove', (e) => {
      const cell = this.renderer.screenToCell(e.clientX, e.clientY, this.grid);
      this.hoverCell = cell;
      if (this.isPointerDown && cell) {
        this.applyTool(cell);
      } else {
        this.updateInspector();
        this.draw();
      }
    });

    const releasePointer = () => {
      this.isPointerDown = false;
    };
    this.canvasEl.addEventListener('pointerup', releasePointer);
    this.canvasEl.addEventListener('pointercancel', releasePointer);
    this.canvasEl.addEventListener('pointerleave', () => {
      this.hoverCell = null;
      this.updateInspector();
      this.draw();
    });
  }

  private refreshShellKeepingState(): void {
    this.renderShell();
    this.bindEvents();
    this.renderer.resize(this.grid);
    this.updateAllUI();
    this.draw();
  }

  private applyTool(cell: GridCell): void {
    const canLiveDstarEdit =
      this.mode === 'dstar_lite' &&
      this.dstarLiveEdit &&
      (this.tool === 'draw' || this.tool === 'erase') &&
      (this.snapshot.status === 'found' || this.snapshot.status === 'no_path');

    if (canLiveDstarEdit) {
      const blocked = this.tool === 'draw';
      const clampedSize = Math.max(1, Math.floor(this.brushSize));
      const startOffset = -Math.floor((clampedSize - 1) / 2);
      let anyChanged = false;

      for (let dy = 0; dy < clampedSize; dy++) {
        for (let dx = 0; dx < clampedSize; dx++) {
          const bx = cell.x + startOffset + dx;
          const by = cell.y + startOffset + dy;
          if (!this.grid.inBounds(bx, by)) {
            continue;
          }
          if (this.grid.isBlocked(bx, by) === blocked) {
            continue;
          }
          const robot = this.snapshot.robotCell;
          if (
            blocked &&
            (this.grid.isStart(bx, by) ||
              (robot && bx === robot.x && by === robot.y) ||
              this.grid.isGoal(bx, by))
          ) {
            continue;
          }
          this.snapshot = this.dstarPlanner.applyObstacleChange(bx, by, blocked);
          anyChanged = true;
        }
      }

      if (anyChanged) {
        this.grid = this.dstarPlanner.getGrid();
        this.compareStale = true;
        if (this.snapshot.status !== 'found') {
          this.stopAutoWalk();
        }
        this.updateAllUI();
        this.draw();
      } else {
        this.updateInspector();
        this.draw();
      }
      return;
    }

    let changed = false;
    switch (this.tool) {
      case 'draw':
        changed = this.grid.setBrush(cell.x, cell.y, this.brushSize, true) > 0;
        break;
      case 'erase':
        changed = this.grid.setBrush(cell.x, cell.y, this.brushSize, false) > 0;
        break;
      case 'start':
        changed = this.grid.setStart(cell.x, cell.y);
        break;
      case 'goal':
        changed = this.grid.setGoal(cell.x, cell.y);
        break;
    }

    if (changed) {
      this.stopAllAnimations();
      this.compareStale = true;
      if (this.mode === 'compare') {
        this.astarPlanner.init(this.grid, this.astarConfig);
      } else {
        this.initActivePlanner();
      }
      this.updateAllUI();
      this.draw();
    } else {
      this.updateInspector();
      this.draw();
    }
  }

  private runComparison(): void {
    this.stopAllAnimations();
    const gridCopy = () => this.grid.clone();

    this.astarPlanner.init(gridCopy(), this.astarConfig);
    const astarSnap = this.astarPlanner.solve();

    const rrt = new RRTStarPlanner();
    rrt.init(gridCopy(), { ...this.rrtConfig, seed: 42 });
    const rrtSnap = rrt.solve();

    const dstar = new DStarLitePlanner();
    dstar.init(gridCopy(), this.dstarConfig);
    const dstarSnap = dstar.solve();

    const hybrid = new HybridAStarPlanner();
    hybrid.init(gridCopy(), this.hybridConfig);
    const hybridSnap = hybrid.solve();

    const pack = (id: PlannerId, snap: PlannerSnapshot): CompareResult => ({
      id,
      color: PLANNER_COLORS[id],
      status: snap.status,
      elapsedMs: snap.metrics.elapsedMs,
      nodesExpanded: snap.metrics.nodesExpanded,
      pathLength: snap.metrics.pathLength,
      smoothnessDeg: snap.metrics.smoothnessDeg,
      minClearance: snap.metrics.minClearance,
      collisionFree: snap.metrics.collisionFree,
      snapshot: snap,
    });

    this.compareResults = [
      pack('astar', astarSnap),
      pack('rrt_star', rrtSnap),
      pack('dstar_lite', dstarSnap),
      pack('hybrid_astar', hybridSnap),
    ];
    this.compareStale = false;
    this.snapshot = astarSnap;
    this.updateExportButtons();
  }

  private buildCompareOverlays(): CompareOverlay[] {
    return this.compareResults.map((res) => ({
      id: res.id,
      label: this.getPlannerName(res.id),
      color: res.color,
      path: res.snapshot.path,
      continuousPath: res.snapshot.continuousPath,
      posePath: res.snapshot.posePath,
      visible: this.compareVisibility[res.id],
    }));
  }

  private exportJSON(): void {
    if (this.compareResults.length === 0) return;
    const payload = {
      exportedAt: new Date().toISOString(),
      preset: this.presetId,
      gridSize: { width: this.grid.width, height: this.grid.height },
      rrtDeterministicSeed: 42,
      results: this.compareResults.map((r) => ({
        algorithm: r.id,
        status: r.status,
        elapsedMs: Number(r.elapsedMs.toFixed(4)),
        nodesExpanded: r.nodesExpanded,
        pathLengthMeters: Number(r.pathLength.toFixed(4)),
        smoothnessDeg: Number(r.smoothnessDeg.toFixed(2)),
        minClearanceMeters: Number.isFinite(r.minClearance)
          ? Number(r.minClearance.toFixed(4))
          : null,
        collisionFree: r.collisionFree,
      })),
    };
    this.downloadBlob(
      JSON.stringify(payload, null, 2),
      `path-planning-compare-${this.presetId}.json`,
      'application/json;charset=utf-8',
    );
  }

  private exportCSV(): void {
    if (this.compareResults.length === 0) return;
    const header = [
      'algorithm',
      'status',
      'time_ms',
      'nodes',
      'length_m',
      'smoothness_deg',
      'clearance_m',
      'collision_free',
    ];
    const rows = this.compareResults.map((r) => [
      r.id,
      r.status,
      r.elapsedMs.toFixed(3),
      String(r.nodesExpanded),
      r.pathLength.toFixed(3),
      r.smoothnessDeg.toFixed(1),
      Number.isFinite(r.minClearance) ? r.minClearance.toFixed(3) : '',
      r.collisionFree ? 'true' : 'false',
    ]);
    const csv = [header.join(','), ...rows.map((row) => row.join(','))].join('\n');
    this.downloadBlob(
      csv,
      `path-planning-compare-${this.presetId}.csv`,
      'text/csv;charset=utf-8',
    );
  }

  private downloadBlob(content: string, filename: string, mime: string): void {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }

  private startPlayback(): void {
    this.stopAutoWalk();
    this.stopVehicleAnimation();
    const planner = this.getActivePlanner();
    if (this.snapshot.status === 'found' || this.snapshot.status === 'no_path') {
      this.initActivePlanner();
    }
    this.isPlaying = true;
    this.lastFrameTime = performance.now();
    this.stepAccumulator = 0;
    this.updatePlaybackButtons();

    const tick = (now: number) => {
      if (!this.isPlaying) {
        return;
      }
      const dtSec = Math.min(0.1, (now - this.lastFrameTime) / 1000);
      this.lastFrameTime = now;
      this.stepAccumulator += dtSec * this.stepsPerSec;

      const stepsToRun = Math.floor(this.stepAccumulator);
      if (stepsToRun > 0) {
        this.stepAccumulator -= stepsToRun;
        // Cap per-frame work so UI stays smooth even at 300 steps/s
        const batch = Math.min(stepsToRun, 40);
        for (let i = 0; i < batch; i++) {
          this.snapshot = planner.step();
          if (this.snapshot.status === 'found' || this.snapshot.status === 'no_path') {
            this.isPlaying = false;
            break;
          }
        }
        this.updateAllUI();
        this.draw();
      }

      if (this.isPlaying) {
        this.rafId = window.requestAnimationFrame(tick);
      } else {
        this.updatePlaybackButtons();
      }
    };

    this.rafId = window.requestAnimationFrame(tick);
  }

  private stopPlayback(): void {
    this.isPlaying = false;
    if (this.rafId !== null) {
      window.cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    this.updatePlaybackButtons();
  }

  private startAutoWalk(): void {
    if (this.mode !== 'dstar_lite' || this.snapshot.status !== 'found' || this.snapshot.path.length < 2) {
      return;
    }
    this.stopPlayback();
    this.stopAutoWalk();
    this.autoWalkTimer = window.setInterval(() => {
      if (
        this.mode !== 'dstar_lite' ||
        this.snapshot.status !== 'found' ||
        this.snapshot.path.length < 2
      ) {
        this.stopAutoWalk();
        this.updateDstarControls();
        return;
      }
      this.snapshot = this.dstarPlanner.advanceRobot();
      this.updateAllUI();
      this.draw();
    }, 240);
  }

  private stopAutoWalk(): void {
    if (this.autoWalkTimer !== null) {
      window.clearInterval(this.autoWalkTimer);
      this.autoWalkTimer = null;
    }
  }

  private startVehicleAnimation(): void {
    const poses = this.snapshot.posePath;
    if (!poses || poses.length < 2) {
      return;
    }
    this.stopPlayback();
    this.stopVehicleAnimation();
    this.vehicleAnimIndex = 0;
    let lastTick = performance.now();
    const frameIntervalMs = 45;

    const animate = (now: number) => {
      if (this.mode !== 'hybrid_astar' || !this.snapshot.posePath || this.snapshot.posePath.length < 2) {
        this.stopVehicleAnimation();
        return;
      }
      if (now - lastTick >= frameIntervalMs) {
        lastTick = now;
        this.animatedPose = this.snapshot.posePath[this.vehicleAnimIndex];
        this.vehicleAnimIndex++;
        this.draw();
        if (this.vehicleAnimIndex >= this.snapshot.posePath.length) {
          this.vehicleAnimRafId = null;
          this.updatePlaybackButtons();
          return;
        }
      }
      this.vehicleAnimRafId = window.requestAnimationFrame(animate);
    };

    this.animatedPose = poses[0];
    this.vehicleAnimRafId = window.requestAnimationFrame(animate);
  }

  private stopVehicleAnimation(): void {
    if (this.vehicleAnimRafId !== null) {
      window.cancelAnimationFrame(this.vehicleAnimRafId);
      this.vehicleAnimRafId = null;
    }
    this.animatedPose = null;
  }

  private stopAllAnimations(): void {
    this.stopPlayback();
    this.stopAutoWalk();
    this.stopVehicleAnimation();
  }

  private updatePlaybackButtons(): void {
    const t = getTranslations(this.locale);
    const playBtn = this.root.querySelector('#btn-play') as HTMLButtonElement | null;
    if (playBtn) {
      playBtn.textContent = this.isPlaying ? t.playback.pause : t.playback.play;
    }
    const animBtn = this.root.querySelector('#btn-animate-vehicle') as HTMLButtonElement | null;
    if (animBtn) {
      const canAnim =
        this.mode === 'hybrid_astar' &&
        Boolean(this.snapshot.posePath && this.snapshot.posePath.length >= 2);
      animBtn.disabled = !canAnim;
      animBtn.textContent =
        this.vehicleAnimRafId !== null ? t.playback.stopVehicle : t.playback.animateVehicle;
    }
  }

  private updateExportButtons(): void {
    const disabled = this.compareResults.length === 0;
    ['#btn-export-json', '#btn-export-csv', '#btn-export-json-tbl', '#btn-export-csv-tbl'].forEach(
      (sel) => {
        const el = this.root.querySelector(sel) as HTMLButtonElement | null;
        if (el) el.disabled = disabled;
      },
    );
  }

  private updateAllUI(): void {
    const t = getTranslations(this.locale);
    this.updatePlaybackButtons();
    this.updateExportButtons();

    const presetDesc = this.root.querySelector('#preset-desc');
    if (presetDesc) {
      if (this.customMazeInfo) {
        const styleName = t.editor.mazeStyles[this.customMazeInfo.style];
        presetDesc.textContent = t.editor.randomMazeDesc(styleName, this.customMazeInfo.seed);
      } else {
        presetDesc.textContent = t.presets[this.presetId].desc;
      }
    }

    const badge = this.root.querySelector('#status-badge');
    if (badge) {
      if (this.mode === 'compare') {
        const foundCount = this.compareResults.filter((r) => r.status === 'found').length;
        badge.textContent =
          this.compareResults.length > 0 ? `${foundCount}/4 ${t.status.found}` : t.status.idle;
        badge.className = `status-badge ${foundCount > 0 ? 'found' : this.compareResults.length > 0 ? 'no_path' : 'idle'}`;
      } else {
        badge.textContent = t.status[this.snapshot.status];
        badge.className = `status-badge ${this.snapshot.status}`;
      }
    }

    const weightVal = this.root.querySelector('#weight-value');
    if (weightVal) {
      weightVal.textContent = this.astarConfig.weight.toFixed(1);
    }

    const weightHint = this.root.querySelector('#weight-hint');
    if (weightHint) {
      weightHint.textContent =
        this.astarConfig.weight <= 1.0 + 1e-9
          ? t.params.weightHintOptimal
          : t.params.weightHintGreedy;
    }

    const staleHint = this.root.querySelector('#compare-stale-hint') as HTMLElement | null;
    if (staleHint) {
      staleHint.style.display =
        this.compareStale && this.compareResults.length > 0 ? 'block' : 'none';
    }

    this.updateDstarControls();
    this.updateNarration();
    this.updateMetrics();
    this.updateCompareTable();
    this.updateInspector();
  }

  private updateDstarControls(): void {
    if (this.mode !== 'dstar_lite') {
      return;
    }
    const t = getTranslations(this.locale);
    const solved = this.snapshot.status === 'found' || this.snapshot.status === 'no_path';
    const canWalk = this.snapshot.status === 'found' && this.snapshot.path.length >= 2;
    const isLiveActive = this.dstarLiveEdit && solved;

    const liveCard = this.root.querySelector('#live-mode-card');
    liveCard?.classList.toggle('live-mode-active', isLiveActive);

    const liveBadge = this.root.querySelector('#live-badge') as HTMLElement | null;
    if (liveBadge) {
      liveBadge.style.display = isLiveActive ? 'inline-flex' : 'none';
    }

    const advBtn = this.root.querySelector('#btn-dstar-advance') as HTMLButtonElement | null;
    if (advBtn) {
      advBtn.disabled = !canWalk;
    }
    const walkBtn = this.root.querySelector('#btn-dstar-autowalk') as HTMLButtonElement | null;
    if (walkBtn) {
      walkBtn.disabled = !canWalk && this.autoWalkTimer === null;
      walkBtn.textContent =
        this.autoWalkTimer !== null ? t.playback.stopWalk : t.playback.autoWalk;
    }
    const walkHint = this.root.querySelector('#dstar-walk-hint') as HTMLElement | null;
    if (walkHint) {
      walkHint.style.display = solved ? 'none' : 'block';
    }

    const board = this.root.querySelector('#dstar-scoreboard');
    if (!board) return;
    const stats = this.snapshot.dstarStats;
    const replanCount = stats?.replanCount ?? 0;
    const lastReplanNodes = stats?.lastReplanNodes ?? 0;
    const baselineNodes = stats?.lastAStarBaselineNodes ?? 0;
    const lastReplanMs = stats?.lastReplanMs ?? 0;

    let savedBadge = '';
    if (replanCount > 0 && baselineNodes > 0) {
      const pct = Math.round(((baselineNodes - lastReplanNodes) / baselineNodes) * 100);
      if (pct > 0) {
        savedBadge = `<span class="scoreboard-badge">-${pct}% ${t.params.savedLabel}</span>`;
      }
    }

    board.innerHTML = `
      <div class="scoreboard-title">
        <span>${t.params.scoreboardTitle}</span>
        ${savedBadge}
      </div>
      <div class="scoreboard-grid">
        <div class="score-cell"><span>${t.params.replanCount}</span><strong>${replanCount}</strong></div>
        <div class="score-cell"><span>${t.params.lastReplanMs}</span><strong>${lastReplanMs.toFixed(2)} ms</strong></div>
        <div class="score-cell"><span>${t.params.lastReplanNodes}</span><strong style="color:#fdba74;">${lastReplanNodes}</strong></div>
        <div class="score-cell"><span>${t.params.baselineAStarNodes}</span><strong style="color:#fde047;">${baselineNodes}</strong></div>
      </div>
    `;
  }

  private updateNarration(): void {
    const t = getTranslations(this.locale);
    const stepEl = this.root.querySelector('#narration-step');
    const textEl = this.root.querySelector('#narration-text');
    if (!stepEl || !textEl) {
      return;
    }

    if (this.mode === 'compare') {
      stepEl.textContent = t.algorithms.compare;
      const found = this.compareResults.filter((r) => r.status === 'found');
      if (this.compareResults.length === 0) {
        textEl.textContent = t.narration.compareIdleText;
      } else if (found.length === 0) {
        textEl.textContent = t.narration.noPathText(0);
      } else {
        const fastest = found.reduce((a, b) => (a.elapsedMs < b.elapsedMs ? a : b));
        const shortest = found.reduce((a, b) => (a.pathLength < b.pathLength ? a : b));
        textEl.textContent = t.narration.compareSummaryText(
          found.length,
          this.getPlannerName(fastest.id),
          fastest.elapsedMs.toFixed(2),
          this.getPlannerName(shortest.id),
          shortest.pathLength.toFixed(2),
        );
      }
      return;
    }

    const n = this.snapshot.narration;
    stepEl.textContent = `${t.narration.stepLabel} #${n.stepNumber}`;

    switch (n.kind) {
      case 'init':
        if (this.mode === 'rrt_star' && n.current) {
          textEl.textContent = t.narration.initRrtText(
            n.current.cell.x,
            n.current.cell.y,
            this.rrtConfig.seed,
          );
        } else if (this.mode === 'dstar_lite' && n.current) {
          textEl.textContent = t.narration.initDstarText(
            n.current.cell.x,
            n.current.cell.y,
            n.current.h.toFixed(2),
          );
        } else if (this.mode === 'hybrid_astar' && n.current) {
          textEl.textContent = t.narration.initHybridText(
            n.current.cell.x,
            n.current.cell.y,
            (n.headingDeg ?? this.hybridConfig.startHeadingDeg).toFixed(0),
            n.current.h.toFixed(2),
          );
        } else if (n.current) {
          textEl.textContent = t.narration.initText(
            n.current.cell.x,
            n.current.cell.y,
            n.current.h.toFixed(2),
            n.current.f.toFixed(2),
          );
        }
        break;
      case 'expand':
        if (n.current) {
          const improved = n.updatedNeighbors.filter((u) => u.improved).length;
          textEl.textContent = t.narration.expandText(
            n.current.cell.x,
            n.current.cell.y,
            n.current.g.toFixed(2),
            n.current.h.toFixed(2),
            n.current.f.toFixed(2),
            n.updatedNeighbors.length,
            improved,
          );
        }
        break;
      case 'rrt_sample': {
        const sp = n.samplePoint;
        textEl.textContent = t.narration.rrtSampleText(
          n.stepNumber,
          sp ? sp.x.toFixed(1) : '—',
          sp ? sp.y.toFixed(1) : '—',
          n.current !== null,
        );
        break;
      }
      case 'rrt_rewire': {
        const bestLen =
          this.snapshot.metrics.pathLength > 0
            ? this.snapshot.metrics.pathLength.toFixed(2)
            : '';
        textEl.textContent = t.narration.rrtRewireText(
          n.stepNumber,
          n.rewireCount ?? 0,
          bestLen,
        );
        break;
      }
      case 'dstar_replan': {
        const replanMs = this.snapshot.dstarStats?.lastReplanMs ?? 0;
        textEl.textContent = t.narration.dstarReplanText(
          n.replanNodes ?? 0,
          n.baselineAStarNodes ?? 0,
          replanMs.toFixed(2),
          n.pathLengthCells,
        );
        break;
      }
      case 'hybrid_expand':
        if (n.current) {
          textEl.textContent = t.narration.hybridExpandText(
            n.current.cell.x,
            n.current.cell.y,
            (n.headingDeg ?? 0).toFixed(0),
            Boolean(n.reverse),
            n.current.g.toFixed(2),
            n.current.f.toFixed(2),
            n.updatedNeighbors.length,
          );
        }
        break;
      case 'found':
        textEl.textContent = t.narration.foundText(
          n.stepNumber,
          n.pathLengthCells,
          this.snapshot.metrics.pathLength.toFixed(2),
        );
        break;
      case 'no_path':
        textEl.textContent = t.narration.noPathText(n.stepNumber);
        break;
    }
  }

  private updateMetrics(): void {
    const t = getTranslations(this.locale);
    const gridEl = this.root.querySelector('#metrics-grid');
    if (!gridEl) {
      return;
    }
    const m = this.snapshot.metrics;
    const hasPath =
      this.snapshot.path.length > 0 ||
      Boolean(this.snapshot.continuousPath && this.snapshot.continuousPath.length >= 2);
    const clearanceText =
      hasPath && Number.isFinite(m.minClearance)
        ? `${m.minClearance.toFixed(2)} m`
        : hasPath
          ? '∞'
          : '—';

    gridEl.innerHTML = `
      <div class="metric-card">
        <span class="label">${t.metrics.time}</span>
        <span class="value">${m.elapsedMs.toFixed(2)} ms</span>
      </div>
      <div class="metric-card">
        <span class="label">${t.metrics.expanded}</span>
        <span class="value">${m.nodesExpanded}</span>
      </div>
      <div class="metric-card">
        <span class="label">${t.metrics.openSet}</span>
        <span class="value">${m.openSetSize}</span>
      </div>
      <div class="metric-card">
        <span class="label">${t.metrics.length}</span>
        <span class="value">${hasPath ? `${m.pathLength.toFixed(2)} m` : '—'}</span>
      </div>
      <div class="metric-card">
        <span class="label">${t.metrics.smoothness}</span>
        <span class="value">${hasPath ? `${m.smoothnessDeg.toFixed(0)}° (${m.turnCount})` : '—'}</span>
      </div>
      <div class="metric-card">
        <span class="label">${t.metrics.clearance}</span>
        <span class="value">${clearanceText}</span>
      </div>
      <div class="metric-card ${hasPath ? (m.collisionFree ? 'good' : 'warn') : ''}" style="grid-column: span 2;">
        <span class="label">${t.metrics.validation}</span>
        <span class="value">${hasPath ? (m.collisionFree ? `✓ ${t.metrics.valid}` : `⚠ ${t.metrics.invalid}`) : '—'}</span>
      </div>
    `;
  }

  private updateCompareTable(): void {
    const wrap = this.root.querySelector('#compare-table-wrap');
    if (!wrap) return;
    const t = getTranslations(this.locale);

    if (this.compareResults.length === 0) {
      wrap.innerHTML = `<p class="tiny-hint" style="padding:12px;margin:0;text-align:center;">${t.compare.emptyState}</p>`;
      return;
    }

    const rowsHtml = this.compareResults
      .map((r) => {
        const hasPath = r.status === 'found';
        const clearance =
          hasPath && Number.isFinite(r.minClearance)
            ? r.minClearance.toFixed(2)
            : hasPath
              ? '∞'
              : '—';
        return `
          <tr>
            <td>
              <span class="compare-algo-cell">
                <i class="algo-dot" style="background:${r.color};"></i>
                ${this.getPlannerName(r.id)}
              </span>
            </td>
            <td><span class="status-badge ${r.status}" style="font-size:10px;padding:2px 7px;">${t.status[r.status]}</span></td>
            <td class="mono">${r.elapsedMs.toFixed(2)}</td>
            <td class="mono">${r.nodesExpanded}</td>
            <td class="mono">${hasPath ? r.pathLength.toFixed(2) : '—'}</td>
            <td class="mono">${hasPath ? r.smoothnessDeg.toFixed(0) : '—'}</td>
            <td class="mono">${clearance}</td>
            <td>${hasPath ? (r.collisionFree ? `<span class="badge-ok">✓ ${t.compare.yes}</span>` : `<span class="badge-fail">✗ ${t.compare.no}</span>`) : '—'}</td>
          </tr>
        `;
      })
      .join('');

    wrap.innerHTML = `
      <table class="compare-table">
        <thead>
          <tr>
            <th>${t.compare.cols.algorithm}</th>
            <th>${t.compare.cols.status}</th>
            <th>${t.compare.cols.timeMs}</th>
            <th>${t.compare.cols.nodes}</th>
            <th>${t.compare.cols.lengthM}</th>
            <th>${t.compare.cols.smoothnessDeg}</th>
            <th>${t.compare.cols.clearanceM}</th>
            <th>${t.compare.cols.collisionFree}</th>
          </tr>
        </thead>
        <tbody>${rowsHtml}</tbody>
      </table>
    `;
  }

  private updateInspector(): void {
    const t = getTranslations(this.locale);
    const coordsEl = this.root.querySelector('#inspector-coords');
    const bodyEl = this.root.querySelector('#inspector-body');
    if (!coordsEl || !bodyEl) {
      return;
    }

    if (!this.hoverCell) {
      coordsEl.textContent = '—';
      bodyEl.innerHTML = `<p class="tiny-hint" style="margin:0;">${t.inspector.hoverPrompt}</p>`;
      return;
    }

    const info = this.getActivePlanner().inspectCell(this.hoverCell.x, this.hoverCell.y);
    if (!info) {
      return;
    }

    coordsEl.textContent = `(${info.x}, ${info.y})`;
    const fmt = (v: number | null) => (v === null ? '—' : v.toFixed(2));
    const parentStr = info.parent ? `(${info.parent.x}, ${info.parent.y})` : t.inspector.none;

    bodyEl.innerHTML = `
      <div class="inspector-meta">
        <span>${t.inspector.state}: <strong>${t.inspector.states[info.state]}</strong></span>
        <span>${t.inspector.parent}: <strong class="mono">${parentStr}</strong></span>
      </div>
      <div class="inspector-grid">
        <div class="inspector-chip"><span>g</span><strong>${fmt(info.g)}</strong></div>
        <div class="inspector-chip"><span>h</span><strong>${fmt(info.h)}</strong></div>
        <div class="inspector-chip"><span>f</span><strong>${fmt(info.f)}</strong></div>
      </div>
    `;
  }

  private draw(): void {
    this.renderer.render(this.grid, this.snapshot, {
      showHeatmap: this.showHeatmap,
      showParents: this.showParents,
      showTree: this.showTree,
      showFootprints: this.showFootprints,
      animatedPose: this.mode === 'hybrid_astar' ? this.animatedPose : null,
      startHeadingRad: degToRad(this.hybridConfig.startHeadingDeg),
      goalHeadingRad: degToRad(this.hybridConfig.goalHeadingDeg),
      hoverCell: this.hoverCell,
      compareOverlays: this.mode === 'compare' ? this.buildCompareOverlays() : undefined,
    });
  }
}
