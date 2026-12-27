import rawBenchmarks from '../../benchmarks/results.json';
import type { PresetId } from '../core/presets/maps';
import { loadInitialLocale, saveLocale, type Locale } from '../i18n';
import type { ArenaMode } from '../i18n/translations';
import { AppController } from './appController';
import { HeroCanvas } from './heroCanvas';

interface BenchmarkScenarioRow {
  preset: string;
  planner: string;
  status: string;
  timeMs: number;
  nodesExpanded: number;
  pathLengthM: number | null;
  smoothnessDeg: number | null;
  turnCount: number;
  minClearanceM: number | null;
  collisionFree: boolean;
}

interface DynamicReplanRow {
  preset: string;
  stepsAdvanced: number;
  robotCellBeforeBlock: { x: number; y: number };
  blockedCell: { x: number; y: number };
  statusAfterReplan: string;
  replanMs: number;
  dstarReplanNodes: number;
  astarBaselineNodes: number;
  nodeReductionPct: number;
  pathLengthAfterM: number | null;
  collisionFreeAfter: boolean;
}

interface BenchmarkFile {
  generatedAt: string;
  nodeVersion: string;
  scenarios: BenchmarkScenarioRow[];
  dynamicReplans: DynamicReplanRow[];
}

const BENCHMARKS = rawBenchmarks as BenchmarkFile;

const PRESET_ORDER: PresetId[] = [
  'open_field',
  'u_trap',
  'dense_maze',
  'narrow_passage',
  'dynamic_warehouse',
];

const PLANNER_META: ReadonlyArray<{
  key: 'astar' | 'rrt_star' | 'dstar_lite' | 'hybrid_astar';
  benchmarkName: string;
  color: string;
  badge: string;
  formula: string;
}> = [
  {
    key: 'astar',
    benchmarkName: 'A*',
    color: '#facc15',
    badge: 'A*',
    formula: 'f(n) = g(n) + w · h(n)',
  },
  {
    key: 'rrt_star',
    benchmarkName: 'RRT*',
    color: '#22c55e',
    badge: 'R*',
    formula: 'c(v) = min c(u) + d(u, v)',
  },
  {
    key: 'dstar_lite',
    benchmarkName: 'D* Lite',
    color: '#fb923c',
    badge: 'D*',
    formula: 'k = [min(g, rhs) + h + km, min(g, rhs)]',
  },
  {
    key: 'hybrid_astar',
    benchmarkName: 'Hybrid A*',
    color: '#a78bfa',
    badge: 'H*',
    formula: 'θ′ = θ + (Δs / L) · tan(δ)',
  },
];

const DSTAR_MAZE_SAVINGS =
  BENCHMARKS.dynamicReplans.find((d) => d.preset === 'dense_maze')?.nodeReductionPct ?? 0;
const DYNAMIC_ALGO_COUNT = String(PLANNER_META.length);

interface LandingCopy {
  nav: {
    arena: string;
    algorithms: string;
    benchmarks: string;
    architecture: string;
    openArena: string;
  };
  hero: {
    eyebrow: string;
    titleLine1: string;
    titleLine2: string;
    subtitle: string;
    ctaPrimary: string;
    ctaCompare: string;
    ctaGithub: string;
    stats: Array<{ value: string; label: string }>;
  };
  arenaSection: {
    eyebrow: string;
    title: string;
    subtitle: string;
  };
  algorithmsSection: {
    eyebrow: string;
    title: string;
    subtitle: string;
    tryBtn: string;
    cards: Record<
      'astar' | 'rrt_star' | 'dstar_lite' | 'hybrid_astar',
      {
        name: string;
        tag: string;
        summary: string;
        highlights: string[];
      }
    >;
  };
  benchmarksSection: {
    eyebrow: string;
    title: string;
    subtitle: string;
    generatedLabel: string;
    timeLabel: string;
    nodesLabel: string;
    lengthLabel: string;
    statusFound: string;
    statusNoPath: string;
    dynamicTitle: string;
    dynamicSubtitle: string;
    dstarCol: string;
    astarCol: string;
    savingsCol: string;
    replanTimeCol: string;
    presetNames: Record<PresetId, string>;
  };
  architectureSection: {
    eyebrow: string;
    title: string;
    subtitle: string;
    layer1: string;
    layer2: string;
    layer3: string;
    layer4: string;
    pillars: Array<{ badge: string; title: string; body: string }>;
  };
  footer: {
    tagline: string;
    githubLink: string;
    license: string;
    builtWith: string;
  };
}

const COPY: Record<Locale, LandingCopy> = {
  pt: {
    nav: {
      arena: 'Arena',
      algorithms: 'Algoritmos',
      benchmarks: 'Benchmarks',
      architecture: 'Arquitetura',
      openArena: 'Testar Agora',
    },
    hero: {
      eyebrow: 'Simulador & Portfólio de Robótica • Zero Hardware',
      titleLine1: 'Path Planning',
      titleLine2: 'Arena',
      subtitle:
        'Explore, compare e inspecione visualmente A*, RRT*, D* Lite e Hybrid A* com cinemática Ackermann, geometria exata (SAT 2D & Amanatides–Woo DDA) e benchmarks reproduzíveis no navegador.',
      ctaPrimary: 'Abrir Arena Interativa',
      ctaCompare: 'Comparar os 4 Algoritmos',
      ctaGithub: 'Ver no GitHub',
      stats: [
        { value: DYNAMIC_ALGO_COUNT, label: 'Algoritmos Clássicos' },
        { value: `${DSTAR_MAZE_SAVINGS.toFixed(1)}%`, label: 'Economia D* Lite (Labirinto)' },
        { value: '0', label: 'Hardware Necessário' },
      ],
    },
    arenaSection: {
      eyebrow: 'Simulação em Tempo Real',
      title: 'Arena Interativa',
      subtitle:
        'Desenhe obstáculos, acompanhe passo a passo com o narrador ao vivo, inspecione g/h/f no hover ou compare os 4 planejadores lado a lado com exportação JSON e CSV.',
    },
    algorithmsSection: {
      eyebrow: 'Motores de Planejamento',
      title: 'Quatro Abordagens, Um Único Ambiente',
      subtitle:
        'Todos os algoritmos compartilham a mesma interface PathPlanner e convenção geométrica de centro de célula para comparações justas e transparentes.',
      tryBtn: 'Testar na Arena →',
      cards: {
        astar: {
          name: 'A* (A-Star)',
          tag: 'Determinístico • Grade 2D',
          summary: 'Referência clássica com heurísticas admissíveis e modo Weighted A* para ilustrar o trade-off entre velocidade e otimalidade.',
          highlights: ['Conectividade 4 ou 8 direções', 'Octile, Euclidiana e Manhattan', 'Heatmap de custo g(n) e setas de pai'],
        },
        rrt_star: {
          name: 'RRT*',
          tag: 'Amostragem • Contínuo',
          summary: 'Expande uma árvore aleatória semeada no espaço contínuo e reconecta vizinhos (rewiring) para convergir a rotas mais curtas.',
          highlights: ['PRNG determinístico com seed fixa', 'Visualização de arestas rewired', 'Travessia DDA exata sem tunelamento'],
        },
        dstar_lite: {
          name: 'D* Lite',
          tag: 'Incremental • Dinâmico',
          summary: 'Busca reversa (objetivo → robô) que repara localmente o caminho quando obstáculos surgem durante a marcha.',
          highlights: ['Edição de obstáculos ao vivo', 'Chave quantizada (zero erro 1-ULP)', 'Placar direto vs. A* do zero'],
        },
        hybrid_astar: {
          name: 'Hybrid A*',
          tag: 'Ackermann • Não-Holonômico',
          summary: 'Planeja trajetórias dirigíveis (x, y, θ) respeitando raio mínimo de giro, marcha ré e colisão exata da carroceria.',
          highlights: ['Modelo de bicicleta (frente e ré)', 'Checagem OBB via 2D SAT exato', 'Heurística Dijkstra 2D reversa'],
        },
      },
    },
    benchmarksSection: {
      eyebrow: 'Dados Reais • Node.js',
      title: 'Painel de Benchmarks',
      subtitle:
        'Métricas lidas diretamente de benchmarks/results.json — compare desempenho computacional, nós explorados e comprimento real em cada cenário.',
      generatedLabel: 'Gerado em',
      timeLabel: 'Tempo de CPU (ms)',
      nodesLabel: 'Nós / Amostras',
      lengthLabel: 'Comprimento (m)',
      statusFound: 'Encontrado',
      statusNoPath: 'Sem caminho',
      dynamicTitle: 'Replanejamento Dinâmico — D* Lite vs. A* do Zero',
      dynamicSubtitle: 'Robô avança 3 células e recebe um novo obstáculo diretamente na frente do caminho.',
      dstarCol: 'D* Lite',
      astarCol: 'A* do Zero',
      savingsCol: 'Economia',
      replanTimeCol: 'Replan (ms)',
      presetNames: {
        open_field: 'Campo Aberto',
        u_trap: 'U-Trap',
        dense_maze: 'Labirinto Denso',
        narrow_passage: 'Passagem Estreita',
        dynamic_warehouse: 'Armazém Dinâmico',
      },
    },
    architectureSection: {
      eyebrow: 'Engenharia & Rigor',
      title: 'Arquitetura Desacoplada e Geometria Exata',
      subtitle:
        'Núcleo algorítmico 100% puro em TypeScript (zero imports de DOM), pronto para navegador, testes unitários no Node e CI/CD no GitHub Actions.',
      layer1: 'Camada 1 — Ambiente, Colisão & Cinemática (OccupancyGrid, DDA, SAT 2D, Bicycle)',
      layer2: 'Camada 2 — Planejadores Puros (A*, RRT*, D* Lite, Hybrid A*)',
      layer3: 'Camada 3 — Telemetria, Métricas & Benchmarks (JSON / CSV)',
      layer4: 'Camada 4 — Interface Interativa, Canvas HiDPI & i18n (PT-BR / EN)',
      pillars: [
        {
          badge: 'SAT 2D',
          title: 'Colisão OBB Exata',
          body: 'O Hybrid A* valida toda a carroceria rotacionada contra obstáculos via Separating Axis Theorem — zero falsos livres em quinas.',
        },
        {
          badge: 'DDA',
          title: 'Sem Tunelamento',
          body: 'O RRT* usa travessia de grade Amanatides & Woo exata em todos os segmentos contínuos, impedindo cortes ilegais de vértice.',
        },
        {
          badge: '1e9 Q',
          title: 'D* Lite Estável',
          body: 'Chaves lexicográficas quantizadas em ponto fixo eliminam falhas de 1-ULP entre heap e terminação, validadas em 5.000 ops de stress.',
        },
        {
          badge: 'CI/CD',
          title: 'Pronto para GitHub',
          body: 'Pipeline automático com typecheck, testes Vitest, build Vite e deploy contínuo no GitHub Pages com licença MIT.',
        },
      ],
    },
    footer: {
      tagline: 'Path Planning Arena — Projeto open-source para portfólio de robótica.',
      githubLink: 'GitHub',
      license: 'Licença MIT',
      builtWith: 'TypeScript • Vite • HTML5 Canvas • Vitest',
    },
  },
  en: {
    nav: {
      arena: 'Arena',
      algorithms: 'Algorithms',
      benchmarks: 'Benchmarks',
      architecture: 'Architecture',
      openArena: 'Try Live',
    },
    hero: {
      eyebrow: 'Robotics Portfolio Showcase • Zero Hardware',
      titleLine1: 'Path Planning',
      titleLine2: 'Arena',
      subtitle:
        'Explore, compare, and visually inspect A*, RRT*, D* Lite, and Hybrid A* with Ackermann kinematics, exact geometry (2D SAT & Amanatides–Woo DDA), and reproducible benchmarks right in the browser.',
      ctaPrimary: 'Open Interactive Arena',
      ctaCompare: 'Compare All 4 Planners',
      ctaGithub: 'View on GitHub',
      stats: [
        { value: DYNAMIC_ALGO_COUNT, label: 'Classic Algorithms' },
        { value: `${DSTAR_MAZE_SAVINGS.toFixed(1)}%`, label: 'D* Lite Savings (Maze)' },
        { value: '0', label: 'Hardware Required' },
      ],
    },
    arenaSection: {
      eyebrow: 'Real-Time Simulation',
      title: 'Interactive Arena',
      subtitle:
        'Paint obstacles, step through expansions with the live narrator, inspect g/h/f on hover, or overlay all 4 planners side by side with JSON & CSV export.',
    },
    algorithmsSection: {
      eyebrow: 'Planning Engines',
      title: 'Four Paradigms, One Unified Arena',
      subtitle:
        'Every planner implements the same PathPlanner interface and cell-center coordinate convention for fair, transparent comparisons.',
      tryBtn: 'Try in Arena →',
      cards: {
        astar: {
          name: 'A* (A-Star)',
          tag: 'Deterministic • 2D Grid',
          summary: 'Classic baseline with admissible heuristics and Weighted A* mode illustrating the speed vs. optimality trade-off.',
          highlights: ['4-way or 8-way connectivity', 'Octile, Euclidean & Manhattan', 'g(n) cost heatmap & parent arrows'],
        },
        rrt_star: {
          name: 'RRT*',
          tag: 'Sampling • Continuous',
          summary: 'Grows a seeded random tree in continuous space and rewires neighbors to converge toward shorter trajectories.',
          highlights: ['Deterministic seeded PRNG', 'Live rewired edge visualization', 'Exact DDA collision checking'],
        },
        dstar_lite: {
          name: 'D* Lite',
          tag: 'Incremental • Dynamic',
          summary: 'Backward search (goal → robot) that locally repairs the shortest path as obstacles appear mid-navigation.',
          highlights: ['Live mid-run obstacle editing', 'Quantized keys (no 1-ULP drift)', 'Scoreboard vs. full A* replan'],
        },
        hybrid_astar: {
          name: 'Hybrid A*',
          tag: 'Ackermann • Non-Holonomic',
          summary: 'Generates drivable (x, y, θ) trajectories honoring minimum turning radius, reverse gear, and exact vehicle footprint collision.',
          highlights: ['Forward & reverse bicycle model', 'Exact 2D SAT OBB collision check', 'Reverse 2D Dijkstra heuristic'],
        },
      },
    },
    benchmarksSection: {
      eyebrow: 'Real Data • Node.js',
      title: 'Benchmark Dashboard',
      subtitle:
        'Metrics loaded directly from benchmarks/results.json — compare CPU time, explored nodes, and actual path length on every scenario.',
      generatedLabel: 'Generated',
      timeLabel: 'CPU Time (ms)',
      nodesLabel: 'Nodes / Samples',
      lengthLabel: 'Length (m)',
      statusFound: 'Found',
      statusNoPath: 'No path',
      dynamicTitle: 'Dynamic Replanning — D* Lite vs. Fresh A*',
      dynamicSubtitle: 'Robot advances 3 steps, then a new obstacle blocks the cell directly ahead.',
      dstarCol: 'D* Lite',
      astarCol: 'Fresh A*',
      savingsCol: 'Savings',
      replanTimeCol: 'Replan (ms)',
      presetNames: {
        open_field: 'Open Field',
        u_trap: 'U-Trap',
        dense_maze: 'Dense Maze',
        narrow_passage: 'Narrow Passage',
        dynamic_warehouse: 'Dynamic Warehouse',
      },
    },
    architectureSection: {
      eyebrow: 'Engineering & Rigor',
      title: 'Decoupled Architecture & Exact Geometry',
      subtitle:
        '100% pure TypeScript core (zero DOM imports), shared across the browser app, Node unit tests, CLI benchmarks, and GitHub Actions CI/CD.',
      layer1: 'Layer 1 — Environment, Collision & Kinematics (OccupancyGrid, DDA, 2D SAT, Bicycle)',
      layer2: 'Layer 2 — Pure Planners (A*, RRT*, D* Lite, Hybrid A*)',
      layer3: 'Layer 3 — Telemetry, Metrics & Benchmarks (JSON / CSV)',
      layer4: 'Layer 4 — Interactive UI, HiDPI Canvas & i18n (PT-BR / EN)',
      pillars: [
        {
          badge: '2D SAT',
          title: 'Exact OBB Collision',
          body: 'Hybrid A* validates the entire rotated vehicle body against obstacles using the Separating Axis Theorem — zero missed corner overlaps.',
        },
        {
          badge: 'DDA',
          title: 'Zero Tunneling',
          body: 'RRT* uses exact Amanatides & Woo grid traversal on every continuous segment, eliminating fixed-step sampling gaps.',
        },
        {
          badge: '1e9 Q',
          title: 'Stable D* Lite',
          body: 'Fixed-point quantized priority keys eliminate 1-ULP heap/termination drift, stress-tested across 5,000 dynamic operations.',
        },
        {
          badge: 'CI/CD',
          title: 'GitHub Ready',
          body: 'Automated pipeline running typecheck, Vitest suite, Vite build, and continuous GitHub Pages deployment under MIT license.',
        },
      ],
    },
    footer: {
      tagline: 'Path Planning Arena — Open-source robotics portfolio showcase.',
      githubLink: 'GitHub',
      license: 'MIT License',
      builtWith: 'TypeScript • Vite • HTML5 Canvas • Vitest',
    },
  },
};

export class LandingPage {
  private readonly root: HTMLElement;
  private locale: Locale = loadInitialLocale();
  private selectedPreset: PresetId = 'u_trap';
  private isArenaFullscreen = false;

  private heroCanvas: HeroCanvas | null = null;
  private appController!: AppController;
  private arenaShellEl!: HTMLElement;

  constructor(root: HTMLElement) {
    this.root = root;
    document.documentElement.lang = this.locale === 'pt' ? 'pt-BR' : 'en';
    this.mountSkeleton();
    this.renderLocalizedSections();

    const arenaMount = this.root.querySelector('#arena-mount') as HTMLElement;
    this.arenaShellEl = this.root.querySelector('#arena-shell') as HTMLElement;

    this.appController = new AppController(arenaMount, {
      embedded: true,
      initialLocale: this.locale,
      onLocaleChange: (next) => this.setLocale(next),
      onToggleFullscreen: () => this.toggleFullscreen(),
      isFullscreen: () => this.isArenaFullscreen,
    });

    const heroCanvasEl = this.root.querySelector('#hero-canvas') as HTMLCanvasElement;
    const heroEl = this.root.querySelector('#hero-section') as HTMLElement;
    this.heroCanvas = new HeroCanvas(heroCanvasEl, heroEl);

    window.addEventListener('keydown', this.handleKeydown);
  }

  private readonly handleKeydown = (event: KeyboardEvent): void => {
    if (event.key === 'Escape' && this.isArenaFullscreen) {
      this.toggleFullscreen();
    }
  };

  private mountSkeleton(): void {
    this.root.innerHTML = `
      <div class="lp-root">
        <header class="lp-nav" id="lp-nav"></header>

        <section class="lp-hero" id="hero-section">
          <canvas class="lp-hero-canvas" id="hero-canvas" aria-hidden="true"></canvas>
          <div class="lp-hero-vignette" aria-hidden="true"></div>
          <div class="lp-container lp-hero-inner" id="lp-hero-copy"></div>
        </section>

        <section class="lp-section lp-arena-section" id="arena">
          <div class="lp-container">
            <div class="lp-section-head" id="lp-arena-head"></div>
            <div class="lp-arena-shell" id="arena-shell">
              <div id="arena-mount"></div>
            </div>
          </div>
        </section>

        <section class="lp-section" id="algorithms">
          <div class="lp-container" id="lp-algorithms"></div>
        </section>

        <section class="lp-section lp-section-alt" id="benchmarks">
          <div class="lp-container" id="lp-benchmarks"></div>
        </section>

        <section class="lp-section" id="architecture">
          <div class="lp-container" id="lp-architecture"></div>
        </section>

        <footer class="lp-footer" id="lp-footer"></footer>
      </div>
    `;
  }

  private setLocale(next: Locale): void {
    if (next === this.locale) {
      return;
    }
    this.locale = next;
    saveLocale(next);
    document.documentElement.lang = next === 'pt' ? 'pt-BR' : 'en';
    this.renderLocalizedSections();
    this.appController.setLocale(next);
    this.appController.syncFullscreenButton();
  }

  private toggleFullscreen(): void {
    this.isArenaFullscreen = !this.isArenaFullscreen;
    this.arenaShellEl.classList.toggle('arena-fullscreen', this.isArenaFullscreen);
    document.body.classList.toggle('lp-no-scroll', this.isArenaFullscreen);
    this.appController.syncFullscreenButton();
    window.requestAnimationFrame(() => {
      this.appController.resize();
    });
  }

  private jumpToArena(mode: ArenaMode, autoSolve: boolean): void {
    this.appController.selectMode(mode, autoSolve);
    const section = this.root.querySelector('#arena');
    section?.scrollIntoView({ behavior: 'smooth', block: 'start' });
  }

  private renderLocalizedSections(): void {
    const c = COPY[this.locale];

    // 1. Navbar
    const nav = this.root.querySelector('#lp-nav') as HTMLElement;
    nav.innerHTML = `
      <div class="lp-container lp-nav-inner">
        <a class="lp-brand" href="#hero-section">
          <span class="lp-brand-mark">PA</span>
          <span class="lp-brand-name">Path Planning Arena</span>
        </a>

        <nav class="lp-nav-links" aria-label="Sections">
          <a href="#arena">${c.nav.arena}</a>
          <a href="#algorithms">${c.nav.algorithms}</a>
          <a href="#benchmarks">${c.nav.benchmarks}</a>
          <a href="#architecture">${c.nav.architecture}</a>
        </nav>

        <div class="lp-nav-actions">
          <div class="lp-lang" role="group" aria-label="Language">
            <button type="button" class="lp-lang-btn ${this.locale === 'pt' ? 'active' : ''}" data-lp-lang="pt">PT</button>
            <button type="button" class="lp-lang-btn ${this.locale === 'en' ? 'active' : ''}" data-lp-lang="en">EN</button>
          </div>
          <a class="lp-btn lp-btn-primary lp-btn-sm" href="#arena">${c.nav.openArena}</a>
        </div>
      </div>
    `;

    nav.querySelectorAll<HTMLButtonElement>('[data-lp-lang]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setLocale(btn.dataset.lpLang as Locale);
      });
    });

    // 2. Hero Copy & Stats
    const heroCopy = this.root.querySelector('#lp-hero-copy') as HTMLElement;
    heroCopy.innerHTML = `
      <div class="lp-eyebrow">${c.hero.eyebrow}</div>
      <h1 class="lp-hero-title">
        ${c.hero.titleLine1}
        <span class="lp-hero-accent">${c.hero.titleLine2}</span>
      </h1>
      <p class="lp-hero-subtitle">${c.hero.subtitle}</p>

      <div class="lp-hero-cta">
        <button type="button" class="lp-btn lp-btn-primary" id="hero-cta-arena">${c.hero.ctaPrimary}</button>
        <button type="button" class="lp-btn lp-btn-ghost" id="hero-cta-compare">${c.hero.ctaCompare}</button>
        <a class="lp-btn lp-btn-outline" href="https://github.com/Chamytop/path-planning-arena" target="_blank" rel="noopener noreferrer">${c.hero.ctaGithub}</a>
      </div>

      <div class="lp-stats-grid">
        ${c.hero.stats
          .map(
            (s) => `
          <div class="lp-stat-card">
            <span class="lp-stat-val">${s.value}</span>
            <span class="lp-stat-label">${s.label}</span>
          </div>`,
          )
          .join('')}
      </div>
    `;

    heroCopy.querySelector('#hero-cta-arena')?.addEventListener('click', () => {
      this.root.querySelector('#arena')?.scrollIntoView({ behavior: 'smooth', block: 'start' });
    });
    heroCopy.querySelector('#hero-cta-compare')?.addEventListener('click', () => {
      this.jumpToArena('compare', true);
    });

    // 3. Arena Section Header
    const arenaHead = this.root.querySelector('#lp-arena-head') as HTMLElement;
    arenaHead.innerHTML = `
      <span class="lp-section-eyebrow">${c.arenaSection.eyebrow}</span>
      <h2>${c.arenaSection.title}</h2>
      <p>${c.arenaSection.subtitle}</p>
    `;

    // 4. Algorithm Showcase Cards
    const algoContainer = this.root.querySelector('#lp-algorithms') as HTMLElement;
    algoContainer.innerHTML = `
      <div class="lp-section-head">
        <span class="lp-section-eyebrow">${c.algorithmsSection.eyebrow}</span>
        <h2>${c.algorithmsSection.title}</h2>
        <p>${c.algorithmsSection.subtitle}</p>
      </div>
      <div class="lp-algo-grid">
        ${PLANNER_META.map((meta) => {
          const info = c.algorithmsSection.cards[meta.key];
          return `
            <article class="lp-algo-card" style="--card-accent:${meta.color};">
              <div class="lp-algo-card-top">
                <span class="lp-algo-badge">${meta.badge}</span>
                <span class="lp-algo-tag">${info.tag}</span>
              </div>
              <h3>${info.name}</h3>
              <p class="lp-algo-desc">${info.summary}</p>
              <code class="lp-algo-formula">${meta.formula}</code>
              <ul class="lp-algo-list">
                ${info.highlights.map((h) => `<li>${h}</li>`).join('')}
              </ul>
              <button type="button" class="lp-algo-cta" data-try-mode="${meta.key}">
                ${c.algorithmsSection.tryBtn}
              </button>
            </article>
          `;
        }).join('')}
      </div>
    `;

    algoContainer.querySelectorAll<HTMLButtonElement>('[data-try-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.jumpToArena(btn.dataset.tryMode as ArenaMode, true);
      });
    });

    // 5. Benchmarks Dashboard
    this.renderBenchmarks();

    // 6. Architecture & Rigor
    const archContainer = this.root.querySelector('#lp-architecture') as HTMLElement;
    archContainer.innerHTML = `
      <div class="lp-section-head">
        <span class="lp-section-eyebrow">${c.architectureSection.eyebrow}</span>
        <h2>${c.architectureSection.title}</h2>
        <p>${c.architectureSection.subtitle}</p>
      </div>

      <div class="lp-arch-diagram">
        <div class="lp-arch-layer lp-arch-l4">${c.architectureSection.layer4}</div>
        <div class="lp-arch-arrow">⇅</div>
        <div class="lp-arch-layer lp-arch-l3">${c.architectureSection.layer3}</div>
        <div class="lp-arch-arrow">⇅</div>
        <div class="lp-arch-layer lp-arch-l2">${c.architectureSection.layer2}</div>
        <div class="lp-arch-arrow">⇅</div>
        <div class="lp-arch-layer lp-arch-l1">${c.architectureSection.layer1}</div>
      </div>

      <div class="lp-pillar-grid">
        ${c.architectureSection.pillars
          .map(
            (p) => `
          <div class="lp-pillar-card">
            <span class="lp-pillar-badge">${p.badge}</span>
            <h3>${p.title}</h3>
            <p>${p.body}</p>
          </div>`,
          )
          .join('')}
      </div>
    `;

    // 7. Footer
    const footer = this.root.querySelector('#lp-footer') as HTMLElement;
    footer.innerHTML = `
      <div class="lp-container lp-footer-inner">
        <div>
          <strong>${c.footer.tagline}</strong>
          <div class="lp-footer-meta">${c.footer.builtWith} • ${c.footer.license} • © 2026 Chamytop</div>
        </div>
        <div class="lp-footer-links">
          <a href="https://github.com/Chamytop/path-planning-arena" target="_blank" rel="noopener noreferrer">${c.footer.githubLink}</a>
          <div class="lp-lang" role="group" aria-label="Language">
            <button type="button" class="lp-lang-btn ${this.locale === 'pt' ? 'active' : ''}" data-footer-lang="pt">PT</button>
            <button type="button" class="lp-lang-btn ${this.locale === 'en' ? 'active' : ''}" data-footer-lang="en">EN</button>
          </div>
        </div>
      </div>
    `;

    footer.querySelectorAll<HTMLButtonElement>('[data-footer-lang]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setLocale(btn.dataset.footerLang as Locale);
      });
    });
  }

  private renderBenchmarks(): void {
    const c = COPY[this.locale].benchmarksSection;
    const container = this.root.querySelector('#lp-benchmarks') as HTMLElement;
    const rows = BENCHMARKS.scenarios.filter((r) => r.preset === this.selectedPreset);

    const maxTime = Math.max(1, ...rows.map((r) => r.timeMs));
    const maxNodes = Math.max(1, ...rows.map((r) => r.nodesExpanded));
    const foundLengths = rows.map((r) => r.pathLengthM ?? 0).filter((v) => v > 0);
    const maxLen = Math.max(1, ...foundLengths);
    const generatedDate = BENCHMARKS.generatedAt.slice(0, 10);

    const colorFor = (name: string) =>
      PLANNER_META.find((m) => m.benchmarkName === name)?.color ?? '#38bdf8';

    container.innerHTML = `
      <div class="lp-section-head">
        <span class="lp-section-eyebrow">${c.eyebrow}</span>
        <h2>${c.title}</h2>
        <p>${c.subtitle}</p>
        <div class="lp-bench-meta">${c.generatedLabel}: <code>${generatedDate}</code> • Node <code>${BENCHMARKS.nodeVersion}</code></div>
      </div>

      <div class="lp-preset-pills" role="tablist">
        ${PRESET_ORDER.map(
          (id) => `
          <button type="button" class="lp-preset-pill ${id === this.selectedPreset ? 'active' : ''}" data-bench-preset="${id}">
            ${c.presetNames[id]}
          </button>`,
        ).join('')}
      </div>

      <div class="lp-bench-grid">
        <div class="lp-bench-card">
          <h3>${c.timeLabel}</h3>
          ${rows
            .map((r) => {
              const pct = Math.max(3, (r.timeMs / maxTime) * 100);
              return `
                <div class="lp-bar-row">
                  <div class="lp-bar-label">
                    <span class="lp-bar-name"><i style="background:${colorFor(r.planner)};"></i>${r.planner}</span>
                    <span class="lp-bar-val">${r.timeMs.toFixed(2)} ms</span>
                  </div>
                  <div class="lp-bar-track">
                    <div class="lp-bar-fill" style="width:${pct.toFixed(1)}%;background:${colorFor(r.planner)};"></div>
                  </div>
                </div>`;
            })
            .join('')}
        </div>

        <div class="lp-bench-card">
          <h3>${c.nodesLabel}</h3>
          ${rows
            .map((r) => {
              const pct = Math.max(3, (r.nodesExpanded / maxNodes) * 100);
              return `
                <div class="lp-bar-row">
                  <div class="lp-bar-label">
                    <span class="lp-bar-name"><i style="background:${colorFor(r.planner)};"></i>${r.planner}</span>
                    <span class="lp-bar-val">${r.nodesExpanded}</span>
                  </div>
                  <div class="lp-bar-track">
                    <div class="lp-bar-fill" style="width:${pct.toFixed(1)}%;background:${colorFor(r.planner)};"></div>
                  </div>
                </div>`;
            })
            .join('')}
        </div>

        <div class="lp-bench-card">
          <h3>${c.lengthLabel}</h3>
          ${rows
            .map((r) => {
              const ok = r.status === 'found' && r.pathLengthM !== null;
              const pct = ok ? Math.max(6, ((r.pathLengthM as number) / maxLen) * 100) : 0;
              return `
                <div class="lp-bar-row">
                  <div class="lp-bar-label">
                    <span class="lp-bar-name"><i style="background:${colorFor(r.planner)};"></i>${r.planner}</span>
                    <span class="lp-bar-val ${ok ? '' : 'is-miss'}">${ok ? `${(r.pathLengthM as number).toFixed(2)} m` : c.statusNoPath}</span>
                  </div>
                  <div class="lp-bar-track">
                    ${ok ? `<div class="lp-bar-fill" style="width:${pct.toFixed(1)}%;background:${colorFor(r.planner)};"></div>` : ''}
                  </div>
                </div>`;
            })
            .join('')}
        </div>
      </div>

      <div class="lp-dynamic-box">
        <div class="lp-dynamic-head">
          <div>
            <h3>${c.dynamicTitle}</h3>
            <p>${c.dynamicSubtitle}</p>
          </div>
          <span class="lp-dynamic-badge">D* Lite</span>
        </div>
        <div class="lp-dynamic-table-wrap">
          <table class="lp-dynamic-table">
            <thead>
              <tr>
                <th>Preset</th>
                <th>${c.dstarCol}</th>
                <th>${c.astarCol}</th>
                <th>${c.savingsCol}</th>
                <th>${c.replanTimeCol}</th>
              </tr>
            </thead>
            <tbody>
              ${BENCHMARKS.dynamicReplans
                .map((d) => {
                  const presetName = c.presetNames[d.preset as PresetId] ?? d.preset;
                  const good = d.nodeReductionPct >= 0;
                  return `
                    <tr>
                      <td><strong>${presetName}</strong> <span class="lp-cell-dim">(${d.blockedCell.x}, ${d.blockedCell.y})</span></td>
                      <td class="mono">${d.dstarReplanNodes}</td>
                      <td class="mono">${d.astarBaselineNodes}</td>
                      <td class="mono ${good ? 'lp-good' : 'lp-warn'}">${good ? '+' : ''}${d.nodeReductionPct.toFixed(1)}%</td>
                      <td class="mono">${d.replanMs.toFixed(2)} ms</td>
                    </tr>`;
                })
                .join('')}
            </tbody>
          </table>
        </div>
      </div>
    `;

    container.querySelectorAll<HTMLButtonElement>('[data-bench-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.selectedPreset = btn.dataset.benchPreset as PresetId;
        this.renderBenchmarks();
      });
    });
  }

  public destroy(): void {
    this.heroCanvas?.destroy();
    window.removeEventListener('keydown', this.handleKeydown);
  }
}
