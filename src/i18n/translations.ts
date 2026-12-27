import type { PresetId } from '../core/presets/maps';
import type { CellSearchState, HeuristicType, PlannerId, PlannerStatus } from '../core/types';

export type Locale = 'pt' | 'en';
export type ArenaMode = PlannerId | 'compare';

export interface AlgorithmGuide {
  title: string;
  formula: string;
  formulaCaption: string;
  bullets: [string, string, string];
  tryTipTitle: string;
  tryTipBody: string;
}

export interface Translations {
  appTitle: string;
  appSubtitle: string;
  algorithms: {
    astar: string;
    rrtStar: string;
    dstarLite: string;
    hybridAStar: string;
    compare: string;
  };
  presetLabel: string;
  presets: Record<PresetId, { name: string; desc: string }>;
  playback: {
    play: string;
    pause: string;
    step: string;
    instant: string;
    reset: string;
    speed: string;
    stepsPerSec: string;
    advanceRobot: string;
    autoWalk: string;
    stopWalk: string;
    runComparison: string;
    animateVehicle: string;
    stopVehicle: string;
  };
  status: Record<PlannerStatus, string>;
  editor: {
    title: string;
    draw: string;
    erase: string;
    moveStart: string;
    moveGoal: string;
    brush: string;
    clearWalls: string;
    hint: string;
    liveDynamicMode: string;
    liveDynamicHint: string;
    liveDynamicActive: string;
    mazeTitle: string;
    mazeStyle: string;
    mazeStyles: {
      classic: string;
      braided: string;
      wide: string;
    };
    generateMaze: string;
    randomMazeDesc: (styleName: string, seed: number) => string;
  };
  params: {
    titleAstar: string;
    titleRrtStar: string;
    titleDstarLite: string;
    titleHybridAStar: string;
    titleCompare: string;
    heuristic: string;
    heuristics: Record<HeuristicType, string>;
    connectivity: string;
    conn4: string;
    conn8: string;
    weight: string;
    weightHintOptimal: string;
    weightHintGreedy: string;
    allowCornerCutting: string;
    showHeatmap: string;
    showParents: string;
    stepSize: string;
    rewireRadius: string;
    goalBias: string;
    maxIterations: string;
    seed: string;
    newSeed: string;
    showTree: string;
    startHeading: string;
    goalHeading: string;
    allowReverse: string;
    reversePenalty: string;
    stepLength: string;
    showTreeArcs: string;
    showFootprints: string;
    robotControlsTitle: string;
    scoreboardTitle: string;
    replanCount: string;
    lastReplanNodes: string;
    baselineAStarNodes: string;
    lastReplanMs: string;
    savedLabel: string;
    dstarNeedsSolve: string;
    compareDesc: string;
    compareSeedNote: string;
    compareStaleHint: string;
    compareOverlaysTitle: string;
  };
  metrics: {
    title: string;
    time: string;
    replanTime: string;
    expanded: string;
    openSet: string;
    length: string;
    smoothness: string;
    clearance: string;
    validation: string;
    valid: string;
    invalid: string;
    turns: string;
  };
  legend: {
    start: string;
    goal: string;
    obstacle: string;
    open: string;
    closed: string;
    current: string;
    relaxed: string;
    path: string;
    rrtTree: string;
    rrtSample: string;
    rrtRewireOld: string;
    rrtRewireNew: string;
    rrtPath: string;
    dstarRecalc: string;
    dstarRobot: string;
    hybridForward: string;
    hybridReverse: string;
    hybridVehicle: string;
    hybridHeading: string;
    compareAstar: string;
    compareRrt: string;
    compareDstar: string;
    compareHybrid: string;
  };
  narration: {
    title: string;
    stepLabel: string;
    initText: (x: number, y: number, h: string, f: string) => string;
    initRrtText: (x: number, y: number, seed: number) => string;
    initDstarText: (x: number, y: number, h: string) => string;
    initHybridText: (x: number, y: number, heading: string, h: string) => string;
    expandText: (x: number, y: number, g: string, h: string, f: string, count: number, improved: number) => string;
    foundText: (steps: number, cells: number, length: string) => string;
    noPathText: (steps: number) => string;
    rrtSampleText: (step: number, sx: string, sy: string, hasNode: boolean) => string;
    rrtRewireText: (step: number, count: number, bestLen: string) => string;
    dstarReplanText: (replanNodes: number, baselineNodes: number, replanMs: string, pathCells: number) => string;
    hybridExpandText: (x: number, y: number, heading: string, reverse: boolean, g: string, f: string, count: number) => string;
    compareIdleText: string;
    compareSummaryText: (foundCount: number, fastestName: string, fastestMs: string, shortestName: string, shortestLen: string) => string;
  };
  inspector: {
    title: string;
    hoverPrompt: string;
    cell: string;
    state: string;
    parent: string;
    none: string;
    states: Record<CellSearchState, string>;
  };
  compare: {
    title: string;
    emptyState: string;
    exportJson: string;
    exportCsv: string;
    yes: string;
    no: string;
    cols: {
      algorithm: string;
      status: string;
      timeMs: string;
      nodes: string;
      lengthM: string;
      smoothnessDeg: string;
      clearanceM: string;
      collisionFree: string;
    };
  };
  guides: Record<ArenaMode, AlgorithmGuide>;
}

export const TRANSLATIONS: Record<Locale, Translations> = {
  pt: {
    appTitle: 'Path Planning Arena',
    appSubtitle: 'Visualizador interativo de algoritmos de planejamento de trajetória',
    algorithms: {
      astar: 'A*',
      rrtStar: 'RRT*',
      dstarLite: 'D* Lite',
      hybridAStar: 'Hybrid A*',
      compare: 'Comparar',
    },
    presetLabel: 'Cenário',
    presets: {
      open_field: {
        name: 'Campo Aberto',
        desc: 'Obstáculos esparsos — ideal para observar o cone da heurística, amostragem e curvas.',
      },
      u_trap: {
        name: 'U-Trap (Bug Trap)',
        desc: 'Armadilha de mínimo local — compare A* (w=1 vs w=2), RRT* e Hybrid A*.',
      },
      dense_maze: {
        name: 'Labirinto Denso',
        desc: 'Múltiplos corredores — testa eficiência da fila de prioridade e exploração.',
      },
      narrow_passage: {
        name: 'Passagem Estreita',
        desc: 'Duas salas ligadas por gargalo estreito — desafio clássico para RRT* e veículos.',
      },
      dynamic_warehouse: {
        name: 'Armazém Dinâmico',
        desc: 'Prateleiras regulares — excelente para testar replanejamento incremental no D* Lite.',
      },
    },
    playback: {
      play: 'Executar',
      pause: 'Pausar',
      step: 'Passo +1',
      instant: 'Instantâneo',
      reset: 'Resetar',
      speed: 'Velocidade',
      stepsPerSec: 'passos/s',
      advanceRobot: 'Avançar Robô (+1)',
      autoWalk: 'Caminhar Auto',
      stopWalk: 'Parar Robô',
      runComparison: 'Executar Comparação',
      animateVehicle: 'Animar Veículo',
      stopVehicle: 'Parar Veículo',
    },
    status: {
      idle: 'Pronto',
      running: 'Explorando',
      found: 'Caminho encontrado',
      no_path: 'Sem solução',
    },
    editor: {
      title: 'Editor de Mapa',
      draw: 'Parede',
      erase: 'Borracha',
      moveStart: 'Mover Início',
      moveGoal: 'Mover Fim',
      brush: 'Pincel',
      clearWalls: 'Limpar mapa',
      hint: 'Clique e arraste no canvas para editar.',
      liveDynamicMode: 'Modo dinâmico ao vivo (D* Lite)',
      liveDynamicHint: 'Com o caminho resolvido, pintar/apagar paredes repara a rota sem resetar o robô.',
      liveDynamicActive: 'Ativo: desenhando obstáculos dinâmicos ao vivo',
      mazeTitle: 'Gerador de Labirintos',
      mazeStyle: 'Estilo',
      mazeStyles: {
        classic: 'Clássico (1 cél.)',
        braided: 'Com Loops (Braided)',
        wide: 'Corredores Largos (Hybrid A*)',
      },
      generateMaze: 'Gerar Labirinto',
      randomMazeDesc: (styleName, seed) =>
        `Labirinto aleatório (${styleName} • seed ${seed}) — clique novamente para gerar outro.`,
    },
    params: {
      titleAstar: 'Parâmetros do A*',
      titleRrtStar: 'Parâmetros do RRT*',
      titleDstarLite: 'Parâmetros do D* Lite',
      titleHybridAStar: 'Parâmetros do Hybrid A*',
      titleCompare: 'Modo Comparativo',
      heuristic: 'Heurística h(n)',
      heuristics: {
        octile: 'Octile (exata 8-way)',
        euclidean: 'Euclidiana',
        manhattan: 'Manhattan (4-way)',
      },
      connectivity: 'Vizinhança',
      conn4: '4 direções',
      conn8: '8 direções',
      weight: 'Peso w (Weighted A*)',
      weightHintOptimal: 'w = 1.0 → ótimo garantido (heurística admissível)',
      weightHintGreedy: 'w > 1.0 → mais rápido/guloso, pode perder otimalidade',
      allowCornerCutting: 'Permitir corte de quina diagonal',
      showHeatmap: 'Mapa de calor por custo g(n)',
      showParents: 'Mostrar setas para o nó pai',
      stepSize: 'Tamanho do passo (stepSize)',
      rewireRadius: 'Raio de rewiring',
      goalBias: 'Viés ao objetivo (goalBias)',
      maxIterations: 'Máx. iterações',
      seed: 'Seed (PRNG)',
      newSeed: 'Nova seed',
      showTree: 'Mostrar árvore contínua',
      startHeading: 'Orientação inicial (S)',
      goalHeading: 'Orientação final (G)',
      allowReverse: 'Permitir marcha à ré',
      reversePenalty: 'Penalidade de ré',
      stepLength: 'Comprimento do arco',
      showTreeArcs: 'Mostrar arcos cinemáticos',
      showFootprints: 'Mostrar footprints do veículo',
      robotControlsTitle: 'Controle do Robô',
      scoreboardTitle: 'Placar D* Lite vs A*',
      replanCount: 'Replanejamentos',
      lastReplanNodes: 'Nós D* Lite (último)',
      baselineAStarNodes: 'Nós A* (baseline)',
      lastReplanMs: 'Tempo replan.',
      savedLabel: 'economia vs A*',
      dstarNeedsSolve: 'Resolva o mapa primeiro (Executar ou Instantâneo) para avançar o robô ou testar obstáculos dinâmicos.',
      compareDesc: 'Executa os 4 algoritmos no mesmo cenário usando suas configurações atuais e sobrepõe as trajetórias.',
      compareSeedNote: 'RRT* usa seed determinística 42 na comparação.',
      compareStaleHint: 'O mapa foi editado — clique em "Executar Comparação" para atualizar os resultados.',
      compareOverlaysTitle: 'Camadas no Canvas',
    },
    metrics: {
      title: 'Métricas em Tempo Real',
      time: 'Tempo de CPU',
      replanTime: 'Último replan.',
      expanded: 'Nós expandidos',
      openSet: 'Fronteira / Rest.',
      length: 'Comprimento',
      smoothness: 'Variação angular',
      clearance: 'Clearance mín.',
      validation: 'Colisão',
      valid: 'Livre',
      invalid: 'Inválido',
      turns: 'curvas',
    },
    legend: {
      start: 'Início (S)',
      goal: 'Objetivo (G)',
      obstacle: 'Obstáculo',
      open: 'Open Set',
      closed: 'Closed Set',
      current: 'Expandindo',
      relaxed: 'Atualizado',
      path: 'Caminho',
      rrtTree: 'Árvore RRT*',
      rrtSample: 'Amostra / Raio',
      rrtRewireOld: 'Aresta removida',
      rrtRewireNew: 'Rewiring (nova)',
      rrtPath: 'Melhor rota',
      dstarRecalc: 'Recalculado',
      dstarRobot: 'Robô (R)',
      hybridForward: 'Arco frente',
      hybridReverse: 'Arco ré',
      hybridVehicle: 'Corpo (OBB)',
      hybridHeading: 'Heading S/G',
      compareAstar: 'A*',
      compareRrt: 'RRT*',
      compareDstar: 'D* Lite',
      compareHybrid: 'Hybrid A*',
    },
    narration: {
      title: 'Narrador de Passos',
      stepLabel: 'Passo',
      initText: (x, y, h, f) =>
        `Busca inicializada em (${x}, ${y}) com g = 0.00, h = ${h} e f = ${f}. Clique em "Passo +1" ou "Executar" para acompanhar o A*.`,
      initRrtText: (x, y, seed) =>
        `Árvore RRT* inicializada em (${x}, ${y}) com seed = ${seed}. Cada iteração amostra um ponto contínuo, expande o nó mais próximo e faz rewiring.`,
      initDstarText: (x, y, h) =>
        `D* Lite inicializado de trás para frente a partir do objetivo (${x}, ${y}), com chave inicial k1 = ${h}. Resolva e depois adicione paredes ao vivo!`,
      initHybridText: (x, y, heading, h) =>
        `Hybrid A* inicializado em (${x}, ${y}) com heading ${heading}° e heurística holonômica h = ${h}. Os arcos respeitam o modelo Ackermann.`,
      expandText: (x, y, g, h, f, count, improved) =>
        `Expandindo (${x}, ${y}) — menor f na fronteira: g = ${g}, h = ${h}, f = ${f}. ${count} vizinho(s) avaliado(s)${improved > 0 ? ` (${improved} com rota melhorada)` : ''}.`,
      foundText: (steps, cells, length) =>
        `Objetivo alcançado em ${steps} expansões/iterações! Trajetória com ${cells} pontos (comprimento ${length} m).`,
      noPathText: (steps) =>
        `Busca encerrada após ${steps} passos — não foi encontrado caminho livre até o objetivo.`,
      rrtSampleText: (step, sx, sy, hasNode) =>
        `Iteração #${step}: amostra aleatória em (${sx}, ${sy}). ${hasNode ? 'Novo nó inserido no espaço livre e conectado ao pai de menor custo.' : 'Amostra bloqueada ou sem conexão livre.'}`,
      rrtRewireText: (step, count, bestLen) =>
        `Iteração #${step}: REWIRING! ${count} aresta(s) redirecionada(s) pelo novo nó para reduzir o custo acumulado.${bestLen ? ` Melhor rota atual: ${bestLen} m.` : ''}`,
      dstarReplanText: (replanNodes, baselineNodes, replanMs, pathCells) =>
        `Replanejamento incremental concluído em ${replanMs} ms! O D* Lite recalculou ${replanNodes} nó(s) contra ${baselineNodes} do A* do zero (${pathCells > 0 ? `nova rota: ${pathCells} células` : 'sem rota livre'}).`,
      hybridExpandText: (x, y, heading, reverse, g, f, count) =>
        `Expandindo estado (${x}, ${y}, ${heading}°) [${reverse ? 'RÉ' : 'FRENTE'}] — g = ${g}, f = ${f}. ${count} primitiva(s) cinemática(s) livre(s) adicionada(s).`,
      compareIdleText: 'Clique em "Executar Comparação" para rodar A*, RRT*, D* Lite e Hybrid A* lado a lado no cenário atual.',
      compareSummaryText: (foundCount, fastestName, fastestMs, shortestName, shortestLen) =>
        `Comparação concluída: ${foundCount}/4 encontraram caminho. Mais rápido: ${fastestName} (${fastestMs} ms). Mais curto: ${shortestName} (${shortestLen} m).`,
    },
    inspector: {
      title: 'Inspetor de Célula (Hover)',
      hoverPrompt: 'Passe o mouse sobre o mapa para ver g, h, f e pai.',
      cell: 'Célula',
      state: 'Estado',
      parent: 'Pai',
      none: '—',
      states: {
        unvisited: 'Não visitada',
        open: 'Na fronteira (Open)',
        closed: 'Expandida (Closed)',
        start: 'Início',
        goal: 'Objetivo',
        obstacle: 'Obstáculo',
        path: 'Caminho final',
      },
    },
    compare: {
      title: 'Tabela Comparativa',
      emptyState: 'Execute a comparação para visualizar métricas de todos os algoritmos.',
      exportJson: 'Exportar JSON',
      exportCsv: 'Exportar CSV',
      yes: 'Sim',
      no: 'Não',
      cols: {
        algorithm: 'Algoritmo',
        status: 'Status',
        timeMs: 'Tempo (ms)',
        nodes: 'Nós',
        lengthM: 'Compr. (m)',
        smoothnessDeg: 'Suav. (°)',
        clearanceM: 'Clearance (m)',
        collisionFree: 'Livre colisão',
      },
    },
    guides: {
      astar: {
        title: 'Como funciona o A*',
        formula: 'f(n) = g(n) + w · h(n)',
        formulaCaption: 'Prioridade da fila (menor f sai primeiro)',
        bullets: [
          'g(n): custo real acumulado desde o início até n.',
          'h(n): estimativa heurística da distância até o objetivo.',
          'w: peso da heurística (w = 1 garante caminho ótimo).',
        ],
        tryTipTitle: 'Experimento rápido',
        tryTipBody:
          'Selecione "U-Trap" e compare w = 1.0 vs. w = 2.0 observando quantos nós são expandidos e se o caminho muda.',
      },
      rrt_star: {
        title: 'Como funciona o RRT*',
        formula: 'c*(x) = min_{v ∈ B_r(x)} [c(v) + d(v, x)]',
        formulaCaption: 'Escolha do melhor pai + rewiring local',
        bullets: [
          'Amostra pontos contínuos no espaço livre com viés ao objetivo.',
          'Conecta o novo nó ao vizinho de menor custo dentro do raio.',
          'Rewiring: redireciona vizinhos próximos para encurtar rotas.',
        ],
        tryTipTitle: 'Experimento rápido',
        tryTipBody:
          'Aumente o raio de rewiring ou o número de iterações e veja a rota contínua ficar mais suave e curta.',
      },
      dstar_lite: {
        title: 'Como funciona o D* Lite',
        formula: 'k(s) = [min(g, rhs) + h + km, min(g, rhs)]',
        formulaCaption: 'Busca reversa (Objetivo → Robô) incremental',
        bullets: [
          'Mantém custos g(s) e rhs(s) para detectar inconsistências.',
          'Quando o robô avança, km evita recalcular toda a fila.',
          'Obstáculos novos reparam apenas a região afetada do grafo.',
        ],
        tryTipTitle: 'Experimento rápido',
        tryTipBody:
          'No "Armazém Dinâmico", clique em Instantâneo, avance o robô e bloqueie o corredor à frente com "Modo dinâmico ao vivo"!',
      },
      hybrid_astar: {
        title: 'Como funciona o Hybrid A*',
        formula: 's = (x, y, θ) ∈ SE(2)',
        formulaCaption: 'Busca A* em grade 3D com cinemática Ackermann',
        bullets: [
          'Expande arcos contínuos para frente e ré respeitando esterço.',
          'Verifica colisão usando a caixa orientada (OBB) do veículo.',
          'Usa heurística 2D holonômica ciente de obstáculos para guiar.',
        ],
        tryTipTitle: 'Experimento rápido',
        tryTipBody:
          'Altere o heading inicial/final para ±90° ou 180° e veja o veículo realizar manobras com ré!',
      },
      compare: {
        title: 'Guia da Comparação',
        formula: 'Grade Discrete vs SE(2) vs Sampling',
        formulaCaption: 'Mesmo mapa, 4 paradigmas de planejamento',
        bullets: [
          'A* e D* Lite acham o ótimo discreto (8 direções).',
          'RRT* opera no espaço contínuo (assintoticamente ótimo).',
          'Hybrid A* produz trajetórias viáveis para carros (Ackermann).',
        ],
        tryTipTitle: 'Dica',
        tryTipBody:
          'Exporte os resultados em CSV ou JSON para documentar benchmarks e comparar suavidade, clearance e tempo.',
      },
    },
  },
  en: {
    appTitle: 'Path Planning Arena',
    appSubtitle: 'Interactive visualizer for robotics path planning algorithms',
    algorithms: {
      astar: 'A*',
      rrtStar: 'RRT*',
      dstarLite: 'D* Lite',
      hybridAStar: 'Hybrid A*',
      compare: 'Compare',
    },
    presetLabel: 'Scenario',
    presets: {
      open_field: {
        name: 'Open Field',
        desc: 'Sparse obstacles — great for observing heuristic cones, sampling, and smooth curves.',
      },
      u_trap: {
        name: 'U-Trap (Bug Trap)',
        desc: 'Local minimum trap — compare A* (w=1 vs w=2), RRT*, and Hybrid A*.',
      },
      dense_maze: {
        name: 'Dense Maze',
        desc: 'Multi-corridor maze — stresses priority queue efficiency and exploration.',
      },
      narrow_passage: {
        name: 'Narrow Passage',
        desc: 'Two rooms joined by a tight bottleneck — classic challenge for RRT* and vehicles.',
      },
      dynamic_warehouse: {
        name: 'Dynamic Warehouse',
        desc: 'Regular shelving aisles — ideal for testing incremental replanning with D* Lite.',
      },
    },
    playback: {
      play: 'Play',
      pause: 'Pause',
      step: 'Step +1',
      instant: 'Instant',
      reset: 'Reset',
      speed: 'Speed',
      stepsPerSec: 'steps/s',
      advanceRobot: 'Advance Robot (+1)',
      autoWalk: 'Auto-Walk',
      stopWalk: 'Stop Robot',
      runComparison: 'Run Comparison',
      animateVehicle: 'Animate Vehicle',
      stopVehicle: 'Stop Vehicle',
    },
    status: {
      idle: 'Ready',
      running: 'Searching',
      found: 'Path found',
      no_path: 'No path',
    },
    editor: {
      title: 'Map Editor',
      draw: 'Wall',
      erase: 'Erase',
      moveStart: 'Move Start',
      moveGoal: 'Move Goal',
      brush: 'Brush',
      clearWalls: 'Clear walls',
      hint: 'Click and drag on the canvas to edit.',
      liveDynamicMode: 'Live dynamic edit mode (D* Lite)',
      liveDynamicHint: 'Once solved, painting/erasing walls repairs the path without resetting the robot.',
      liveDynamicActive: 'Active: drawing live dynamic obstacles',
      mazeTitle: 'Random Maze Generator',
      mazeStyle: 'Style',
      mazeStyles: {
        classic: 'Classic (1-cell)',
        braided: 'Braided (Loops)',
        wide: 'Wide Corridors (Hybrid A*)',
      },
      generateMaze: 'Generate Maze',
      randomMazeDesc: (styleName, seed) =>
        `Random maze (${styleName} • seed ${seed}) — click again for a new layout.`,
    },
    params: {
      titleAstar: 'A* Parameters',
      titleRrtStar: 'RRT* Parameters',
      titleDstarLite: 'D* Lite Parameters',
      titleHybridAStar: 'Hybrid A* Parameters',
      titleCompare: 'Comparative Mode',
      heuristic: 'Heuristic h(n)',
      heuristics: {
        octile: 'Octile (exact 8-way)',
        euclidean: 'Euclidean',
        manhattan: 'Manhattan (4-way)',
      },
      connectivity: 'Connectivity',
      conn4: '4-way',
      conn8: '8-way',
      weight: 'Weight w (Weighted A*)',
      weightHintOptimal: 'w = 1.0 → guaranteed optimal (admissible heuristic)',
      weightHintGreedy: 'w > 1.0 → faster/greedier, may sacrifice optimality',
      allowCornerCutting: 'Allow diagonal corner cutting',
      showHeatmap: 'g(n) cost heatmap',
      showParents: 'Show parent pointer arrows',
      stepSize: 'Step size',
      rewireRadius: 'Rewire radius',
      goalBias: 'Goal bias',
      maxIterations: 'Max iterations',
      seed: 'Seed (PRNG)',
      newSeed: 'New seed',
      showTree: 'Show continuous tree',
      startHeading: 'Start heading (S)',
      goalHeading: 'Goal heading (G)',
      allowReverse: 'Allow reverse gear',
      reversePenalty: 'Reverse penalty',
      stepLength: 'Arc step length',
      showTreeArcs: 'Show kinematic tree arcs',
      showFootprints: 'Show vehicle footprints',
      robotControlsTitle: 'Robot Marching',
      scoreboardTitle: 'D* Lite vs A* Scoreboard',
      replanCount: 'Replans',
      lastReplanNodes: 'D* Lite nodes (last)',
      baselineAStarNodes: 'A* baseline nodes',
      lastReplanMs: 'Replan time',
      savedLabel: 'fewer vs A*',
      dstarNeedsSolve: 'Solve the map first (Play or Instant) to march the robot or paint live dynamic obstacles.',
      compareDesc: 'Runs all 4 planners on the current scenario using their active configs and overlays their paths.',
      compareSeedNote: 'RRT* uses deterministic seed 42 in comparison mode.',
      compareStaleHint: 'Map was edited — click "Run Comparison" to refresh results.',
      compareOverlaysTitle: 'Canvas Overlays',
    },
    metrics: {
      title: 'Real-Time Metrics',
      time: 'CPU Time',
      replanTime: 'Last replan',
      expanded: 'Nodes expanded',
      openSet: 'Frontier / Rem.',
      length: 'Path length',
      smoothness: 'Angular change',
      clearance: 'Min clearance',
      validation: 'Collision',
      valid: 'Free',
      invalid: 'Invalid',
      turns: 'turns',
    },
    legend: {
      start: 'Start (S)',
      goal: 'Goal (G)',
      obstacle: 'Obstacle',
      open: 'Open Set',
      closed: 'Closed Set',
      current: 'Expanding',
      relaxed: 'Updated',
      path: 'Path',
      rrtTree: 'RRT* Tree',
      rrtSample: 'Sample / Radius',
      rrtRewireOld: 'Removed edge',
      rrtRewireNew: 'Rewired edge',
      rrtPath: 'Best path',
      dstarRecalc: 'Recalculated',
      dstarRobot: 'Robot (R)',
      hybridForward: 'Forward arc',
      hybridReverse: 'Reverse arc',
      hybridVehicle: 'Vehicle (OBB)',
      hybridHeading: 'Heading S/G',
      compareAstar: 'A*',
      compareRrt: 'RRT*',
      compareDstar: 'D* Lite',
      compareHybrid: 'Hybrid A*',
    },
    narration: {
      title: 'Step Narrator',
      stepLabel: 'Step',
      initText: (x, y, h, f) =>
        `Search initialized at (${x}, ${y}) with g = 0.00, h = ${h}, f = ${f}. Click "Step +1" or "Play" to watch A*.`,
      initRrtText: (x, y, seed) =>
        `RRT* tree initialized at (${x}, ${y}) with seed = ${seed}. Each iteration samples a continuous point, steers from nearest node, and rewires.`,
      initDstarText: (x, y, h) =>
        `D* Lite initialized backward from goal (${x}, ${y}) with initial key k1 = ${h}. Solve first, then paint live obstacles!`,
      initHybridText: (x, y, heading, h) =>
        `Hybrid A* initialized at (${x}, ${y}) with heading ${heading}° and holonomic heuristic h = ${h}. Arcs follow Ackermann kinematics.`,
      expandText: (x, y, g, h, f, count, improved) =>
        `Expanding (${x}, ${y}) — lowest f in frontier: g = ${g}, h = ${h}, f = ${f}. Updated ${count} neighbor(s)${improved > 0 ? ` (${improved} improved)` : ''}.`,
      foundText: (steps, cells, length) =>
        `Goal reached in ${steps} expansions/iterations! Path with ${cells} waypoints (length ${length} m).`,
      noPathText: (steps) =>
        `Search ended after ${steps} steps — no collision-free path exists.`,
      rrtSampleText: (step, sx, sy, hasNode) =>
        `Iteration #${step}: random sample at (${sx}, ${sy}). ${hasNode ? 'New node steered into free space and attached to lowest-cost parent.' : 'Sample blocked or no collision-free connection.'}`,
      rrtRewireText: (step, count, bestLen) =>
        `Iteration #${step}: REWIRING! Redirected ${count} edge(s) through the new node to lower total cost.${bestLen ? ` Current best path: ${bestLen} m.` : ''}`,
      dstarReplanText: (replanNodes, baselineNodes, replanMs, pathCells) =>
        `Incremental replan done in ${replanMs} ms! D* Lite recalculated ${replanNodes} node(s) vs ${baselineNodes} for A* from scratch (${pathCells > 0 ? `new path: ${pathCells} cells` : 'no free path'}).`,
      hybridExpandText: (x, y, heading, reverse, g, f, count) =>
        `Expanding state (${x}, ${y}, ${heading}°) [${reverse ? 'REV' : 'FWD'}] — g = ${g}, f = ${f}. Added ${count} collision-free primitive(s).`,
      compareIdleText: 'Click "Run Comparison" to execute A*, RRT*, D* Lite, and Hybrid A* side by side on the current map.',
      compareSummaryText: (foundCount, fastestName, fastestMs, shortestName, shortestLen) =>
        `Comparison complete: ${foundCount}/4 found a path. Fastest: ${fastestName} (${fastestMs} ms). Shortest: ${shortestName} (${shortestLen} m).`,
    },
    inspector: {
      title: 'Cell Inspector (Hover)',
      hoverPrompt: 'Hover over the grid to inspect g, h, f, and parent.',
      cell: 'Cell',
      state: 'State',
      parent: 'Parent',
      none: '—',
      states: {
        unvisited: 'Unvisited',
        open: 'Frontier (Open)',
        closed: 'Expanded (Closed)',
        start: 'Start',
        goal: 'Goal',
        obstacle: 'Obstacle',
        path: 'Final path',
      },
    },
    compare: {
      title: 'Comparison Table',
      emptyState: 'Run the comparison to inspect metrics across all 4 planners.',
      exportJson: 'Export JSON',
      exportCsv: 'Export CSV',
      yes: 'Yes',
      no: 'No',
      cols: {
        algorithm: 'Algorithm',
        status: 'Status',
        timeMs: 'Time (ms)',
        nodes: 'Nodes',
        lengthM: 'Length (m)',
        smoothnessDeg: 'Smooth (°)',
        clearanceM: 'Clearance (m)',
        collisionFree: 'Collision-free',
      },
    },
    guides: {
      astar: {
        title: 'How A* Works',
        formula: 'f(n) = g(n) + w · h(n)',
        formulaCaption: 'Priority queue key (lowest f pops first)',
        bullets: [
          'g(n): exact cost accumulated from start to n.',
          'h(n): heuristic estimate from n to goal.',
          'w: heuristic weight (w = 1 guarantees optimality).',
        ],
        tryTipTitle: 'Quick experiment',
        tryTipBody:
          'Pick "U-Trap" and compare w = 1.0 vs. w = 2.0 to see how expansions and optimality change.',
      },
      rrt_star: {
        title: 'How RRT* Works',
        formula: 'c*(x) = min_{v ∈ B_r(x)} [c(v) + d(v, x)]',
        formulaCaption: 'Best parent selection + local rewiring',
        bullets: [
          'Samples continuous free-space points with optional goal bias.',
          'Connects each new node to the lowest-cost neighbor in radius.',
          'Rewiring: redirects nearby nodes through new node to shorten paths.',
        ],
        tryTipTitle: 'Quick experiment',
        tryTipBody:
          'Raise the rewire radius or max iterations to watch the continuous path straighten over time.',
      },
      dstar_lite: {
        title: 'How D* Lite Works',
        formula: 'k(s) = [min(g, rhs) + h + km, min(g, rhs)]',
        formulaCaption: 'Incremental backward search (Goal → Robot)',
        bullets: [
          'Tracks g(s) and rhs(s) values to spot local inconsistencies.',
          'When the robot moves, km avoids rebuilding the whole heap.',
          'New obstacles only repair the affected region of the graph.',
        ],
        tryTipTitle: 'Quick experiment',
        tryTipBody:
          'On "Dynamic Warehouse", click Instant, advance the robot, and block the aisle ahead with Live Dynamic Mode!',
      },
      hybrid_astar: {
        title: 'How Hybrid A* Works',
        formula: 's = (x, y, θ) ∈ SE(2)',
        formulaCaption: '3D grid A* with Ackermann bicycle kinematics',
        bullets: [
          'Expands smooth forward and reverse steering arcs.',
          'Validates collisions against the oriented vehicle box (OBB).',
          'Uses an obstacle-aware 2D holonomic heuristic for guidance.',
        ],
        tryTipTitle: 'Quick experiment',
        tryTipBody:
          'Rotate start/goal heading to ±90° or 180° and watch the vehicle execute multi-point reverse maneuvers!',
      },
      compare: {
        title: 'Comparison Guide',
        formula: 'Discrete Grid vs SE(2) vs Sampling',
        formulaCaption: 'Same map, 4 path planning paradigms',
        bullets: [
          'A* and D* Lite find the discrete 8-way optimum.',
          'RRT* operates continuously (asymptotically optimal).',
          'Hybrid A* yields drivable Ackermann car trajectories.',
        ],
        tryTipTitle: 'Tip',
        tryTipBody:
          'Export results to CSV or JSON to document benchmarks across path length, smoothness, clearance, and CPU time.',
      },
    },
  },
};
