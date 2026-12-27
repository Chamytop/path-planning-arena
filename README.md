# Path Planning Arena

[English](#english) • [Português (BR)](#português-br) • [Online Application](https://chamytop.github.io/path-planning-arena/)

Web application written in **TypeScript**, **Vite**, and **HTML5 Canvas** that implements and visualizes four 2D robotics path planning algorithms (**A\***, **RRT\***, **D\* Lite**, and **Hybrid A\***), along with a random maze generator, dynamic obstacle editing, step-by-step execution, and a side-by-side comparison mode.

---

## English

### Overview

The project separates the simulation logic from the browser interface. Every algorithm, geometric validator, kinematic model, maze generator, and metric calculation lives in `src/core/` with no DOM dependencies, so the exact same code runs inside the interactive canvas, the Vitest unit tests, and the Node.js CLI runner.

Every planner implements the common `PathPlanner<TConfig>` interface (`src/core/planners/planner.ts`):

- `init(grid, config)` — initializes internal structures on a cloned `OccupancyGrid`.
- `step()` — executes a single iteration/expansion and returns a `PlannerSnapshot`.
- `solve(maxSteps?)` — runs until a path is found, the search is exhausted, or the step limit is reached.
- `getSnapshot()` — returns the current search state, path, metrics, and narration payload.
- `inspectCell(x, y)` — returns cell search state, `g`, `h`, `f`, and parent coordinates for hover inspection.

### 2D Environment, Coordinates, and Collision Checking

#### Coordinate Convention

All planners, collision checks, metrics, and canvas rendering share one convention:

- An integer grid cell `(cx, cy)` has its **center** at `(cx, cy)` and occupies `[cx - 0.5, cx + 0.5] × [cy - 0.5, cy + 0.5]`.
- Screen coordinates are computed as `screenX = (pt.x + 0.5) * cellW` and `screenY = (pt.y + 0.5) * cellH`.

#### Occupancy Grid (`src/core/environment/occupancyGrid.ts`)

- Stores free/blocked state in a compact `Uint8Array` (`0` = free, `1` = obstacle).
- Always keeps `start` and `goal` inside bounds and unobstructed.
- Supports `1×1`, `2×2`, and `3×3` square brushes, rectangle fills, cloning, and JSON serialization (`toJSON` / `fromJSON`).

#### Collision Validators (`src/core/environment/collision.ts` & `src/core/kinematics/bicycle.ts`)

- **Discrete grid validation (`validateGridPath`):** checks that consecutive cells stay inside bounds, avoid obstacles, move by at most one cell in each axis, and obey the diagonal corner-cutting policy.
- **Exact continuous segment traversal (`isSegmentCollisionFree`):** uses **Amanatides & Woo DDA** grid traversal instead of fixed-step sampling, visiting every unit cell intersected by a line segment so diagonal rays cannot tunnel through obstacle corners.
- **Oriented bounding-box collision (`isPoseCollisionFree`):** uses the **2D Separating Axis Theorem (SAT)** to test the rotated vehicle rectangle `(length × width)` against nearby occupied unit cells with zero heap allocations.

### How Each Algorithm Works

#### 1. A\* (`src/core/planners/astar.ts`)

- Uses a custom binary `MinHeap<T>` (`src/core/structures/minHeap.ts`) with lazy deletion (stale heap entries with outdated `g`-costs or closed flags are skipped on pop).
- Evaluates priority as `f(n) = g(n) + w · h(n)` with a secondary tie-breaker toward lower `h(n)` to keep expansions focused in open regions.
- Supports **4-way** and **8-way** connectivity (costs `1` and `√2`), optional prevention of diagonal corner cutting, and three heuristics:
  - **Manhattan:** `|dx| + |dy|`
  - **Euclidean:** `√(dx² + dy²)`
  - **Octile:** `max(|dx|, |dy|) + (√2 - 1) · min(|dx|, |dy|)`
- Weight `w = 1.0` preserves optimality for admissible heuristics; `w > 1.0` runs **Weighted A\***, expanding fewer nodes at the potential cost of path length.

#### 2. RRT\* (`src/core/planners/rrtStar.ts`)

- Operates in continuous 2D space inside `[-0.45, width - 0.55] × [-0.45, height - 0.55]`.
- Uses a deterministic **Mulberry32 PRNG** (`src/core/structures/prng.ts`) seeded from `config.seed`, so identical configurations produce identical trees and paths.
- Each `step()` iteration:
  1. Samples a point (returning `goal` with probability `goalBias`).
  2. Finds the nearest existing tree node and steers toward the sample by at most `stepSize`.
  3. Validates the new segment with exact DDA (`isSegmentCollisionFree`).
  4. Evaluates all tree nodes inside `rewireRadius` and connects the new node to the lowest-cost collision-free parent.
  5. **Rewires** nearby nodes whenever routing through the new node strictly lowers their cost, updating parent links and propagating exact cost updates to descendants with cycle protection.
  6. Tracks candidate nodes within `goalTolerance` and re-evaluates the best goal connection after rewiring.
- Playback keeps refining the tree until `maxIterations`, highlighting the removed edge (dashed coral) and new edge (lime) whenever rewiring occurs.

#### 3. D\* Lite (`src/core/planners/dstarLite.ts`)

- Implements the optimized backward incremental search by **Koenig & Likhachev (2002)**, searching from `goal` (`rhs[goal] = 0`) toward the robot's current cell (`robotCell`).
- Maintains `g(s)` (current cost to goal) and `rhs(s)` (one-step lookahead estimate). A vertex is consistent when `g(s) = rhs(s)`.
- Uses a lexicographic priority key `[k1, k2]`:
  - `k1 = min(g, rhs) + h(robotCell, s) + km`
  - `k2 = min(g, rhs)`
- Keys are quantized to fixed-point integers (`KEY_SCALE = 1e9`) before entering the `MinHeap`, keeping heap ordering and termination checks strictly consistent without floating-point 1-ULP tie drift.
- **Dynamic updates:**
  - `advanceRobot()` moves `robotCell` one step along the current path without recomputing the whole graph.
  - `applyObstacleChange(x, y, blocked)` accumulates `km += h(sLast, sStart)` lazily, updates the changed cell and its 8 neighbors, and repairs only inconsistent vertices in `computeShortestPath()`. It also runs a fresh reference `AStarPlanner` from `robotCell` to `goal` to display how many nodes each method expanded.

#### 4. Hybrid A\* (`src/core/kinematics/bicycle.ts`, `src/core/planners/hybridAStar.ts`)

- Searches continuous vehicle poses `(x, y, θ)` indexed in a 3D occupancy table `(ix, iy, iθ)` using `72` heading bins (`5°` per bin).
- Integrates the **Ackermann bicycle model** over signed arc steps `Δs`:
  - `x′ = x + Δs · cos(θ)`
  - `y′ = y + Δs · sin(θ)`
  - `θ′ = θ + (Δs / L) · tan(δ)`
  - Minimum turning radius `R_min = L / tan(δ_max)` (`wheelbase = 1.3 m`, `maxSteer = 32°`, `R_min ≈ 2.08 m`, body `1.8 × 1.1 m`).
- Generates `5` forward steering primitives (`-δ_max, -0.5δ_max, 0, +0.5δ_max, +δ_max`) and, when enabled, `3` reverse primitives (`-δ_max, 0, +δ_max`), checking **2D SAT OBB collision** at every intermediate substep of each arc.
- Edge costs include penalties for reverse motion, direction switches (cusps), and steering magnitude.
- Uses `max(holonomic2D, euclidean)` as heuristic, where `holonomic2D` is precomputed by a reverse 8-connected 2D Dijkstra pass from `goal` so the search navigates around walls and U-traps.
- Terminates cleanly as `no_path` when the queue empties, the start pose collides, or `maxIterations` is reached.

### Random Maze Generator (`src/core/environment/mazeGenerator.ts`)

Generates deterministic, guaranteed-solvable mazes using `SeededRandom`:

- **`classic`:** iterative Depth-First Search (recursive backtracker) carving 1-cell corridors separated by 1-cell walls (perfect maze without loops).
- **`braided`:** starts from `classic` and removes a fraction (`braidRatio = 0.28`) of walls adjacent to dead ends, introducing loops and alternate routes.
- **`wide`:** carves `4×4` rooms and 4-cell wide passages (`step = 5`) separated by 1-cell walls, leaving clearance for the `1.8 × 1.1 m` Ackermann vehicle to turn corners.

For all styles, `start` is placed near the top-left room and `goal` is selected via Breadth-First Search (BFS) as the farthest reachable cell.

### Built-in Scenarios (`src/core/presets/maps.ts`)

Five fixed `40 × 26` maps are included: `open_field`, `u_trap`, `dense_maze`, `narrow_passage`, and `dynamic_warehouse`.

### Metrics (`src/core/metrics/pathMetrics.ts`)

- **Path length:** Euclidean sum of all consecutive segments scaled by `cellSizeMeters`.
- **Angular smoothness:** cumulative heading change `∑|Δθ|` (radians and degrees) plus turn count.
- **Minimum clearance:** shortest Euclidean distance from any node in the path to the center of the nearest occupied cell.
- **Collision status:** independently verifies every discrete cell/corner (`validateGridPath`), continuous segment (DDA), or vehicle pose (SAT 2D).

### User Interface & Visualization (`src/ui/`)

- **Single-page layout (`landingPage.ts`, `heroCanvas.ts`, `landing.css`):** sticky navigation bar, animated blueprint background canvas (pauses when off-screen, hidden, or under `prefers-reduced-motion`), embedded interactive arena with fullscreen toggle (`Esc` exits), algorithm overview cards, interactive benchmark chart panel reading `benchmarks/results.json`, and architecture summary.
- **Interactive Arena (`appController.ts`, `canvasRenderer.ts`, `styles.css`):**
  - HiDPI HTML5 Canvas with layered rendering for heatmaps, frontiers, parent pointers, RRT\* tree/rewiring edges, D\* Lite robot marker and recalculated cells, Hybrid A\* forward/reverse arcs and oriented vehicle footprints, and multi-algorithm path overlays.
  - Playback controls (`Play/Pause`, `Step +1`, `Instant`, `Reset`, speed slider), live step narrator, hover cell inspector, map editor (draw/erase, `1×1`–`3×3` brush, move start/goal, clear), random maze generator, live D\* Lite robot marching and obstacle editing, and comparative mode with **JSON** / **CSV** export.
  - Runtime **PT-BR / EN** translations (`src/i18n/translations.ts`) persisted in `localStorage`.

### Project Structure

```text
path-planning-arena/
├── .github/workflows/
│   ├── ci.yml                 # Node 22 CI: typecheck, test, build
│   └── deploy-pages.yml       # GitHub Pages build & deployment
├── benchmarks/
│   ├── runBenchmarks.ts       # CLI runner executing all planners across presets
│   └── results.json           # Generated JSON data read by the charts
├── src/
│   ├── core/                  # Pure TypeScript algorithms and geometry (no DOM)
│   │   ├── environment/       # OccupancyGrid, DDA collision, mazeGenerator
│   │   ├── kinematics/        # Ackermann bicycle model, 2D SAT OBB, 2D Dijkstra
│   │   ├── metrics/           # Length, angular smoothness, min clearance
│   │   ├── planners/          # PathPlanner interface + A*, RRT*, D* Lite, Hybrid A*
│   │   ├── presets/           # 5 fixed map scenarios
│   │   ├── structures/        # Binary MinHeap and Mulberry32 PRNG
│   │   └── types.ts
│   ├── i18n/                  # PT-BR and EN translation dictionaries
│   ├── ui/                    # Landing page, hero canvas, Arena controller & renderer
│   └── main.ts
└── tests/                     # Vitest unit and invariant tests
```

### Running Locally

```bash
npm install
npm run dev
```

Available scripts:

```bash
npm run typecheck   # TypeScript type checking (tsc --noEmit)
npm run test        # Run all Vitest suites
npm run benchmark   # Regenerate benchmarks/results.json via esbuild + Node
npm run build       # Typecheck and bundle production assets into dist/
npm run preview     # Serve dist/ locally
```

### License

[MIT](./LICENSE)

---

## Português (BR)

### Visão Geral

O projeto separa totalmente a lógica de simulação da interface no navegador. Os algoritmos, validadores geométricos, modelo cinemático, gerador de labirintos e cálculos de métricas ficam em `src/core/` sem nenhuma dependência de DOM, permitindo executar o mesmo código no canvas interativo, nos testes unitários com Vitest e no script CLI em Node.js.

Todos os planejadores implementam a interface comum `PathPlanner<TConfig>` (`src/core/planners/planner.ts`):

- `init(grid, config)` — inicializa as estruturas internas em uma cópia do `OccupancyGrid`.
- `step()` — executa uma única iteração/expansão e retorna um `PlannerSnapshot`.
- `solve(maxSteps?)` — executa até encontrar caminho, esgotar a busca ou atingir o limite de passos.
- `getSnapshot()` — retorna o estado atual da busca, caminho, métricas e dados para narração.
- `inspectCell(x, y)` — retorna estado da célula, `g`, `h`, `f` e coordenadas do nó pai para inspeção ao passar o mouse.

### Ambiente 2D, Coordenadas e Detecção de Colisão

#### Convenção de Coordenadas

Todos os planejadores, colisões, métricas e renderização usam a mesma convenção:

- Uma célula inteira `(cx, cy)` tem seu **centro** em `(cx, cy)` e ocupa `[cx - 0.5, cx + 0.5] × [cy - 0.5, cy + 0.5]`.
- A conversão para tela é `screenX = (pt.x + 0.5) * cellW` e `screenY = (pt.y + 0.5) * cellH`.

#### Grade de Ocupação (`src/core/environment/occupancyGrid.ts`)

- Armazena células livres/bloqueadas em um `Uint8Array` (`0` = livre, `1` = obstáculo).
- Mantém `start` e `goal` sempre dentro dos limites e desobstruídos.
- Suporta pincéis quadrados `1×1`, `2×2` e `3×3`, preenchimento de retângulos, clonagem e serialização JSON (`toJSON` / `fromJSON`).

#### Validadores de Colisão (`src/core/environment/collision.ts` e `src/core/kinematics/bicycle.ts`)

- **Validação discreta (`validateGridPath`):** verifica se as células consecutivas estão nos limites, livres de obstáculos, contíguas e respeitam a regra de corte de quina diagonal.
- **Travessia contínua exata (`isSegmentCollisionFree`):** usa o algoritmo **DDA de Amanatides & Woo** em vez de amostragem fixa, percorrendo todas as células atravessadas pelo segmento e impedindo que retas atravessem quinas de obstáculos.
- **Caixa orientada OBB (`isPoseCollisionFree`):** usa o **Teorema do Eixo Separador (SAT 2D)** para testar o retângulo rotacionado do veículo (`comprimento × largura`) contra as células ocupadas próximas, sem alocações extras em heap.

### Como Cada Algoritmo Funciona

#### 1. A\* (`src/core/planners/astar.ts`)

- Usa uma fila de prioridade binária própria `MinHeap<T>` (`src/core/structures/minHeap.ts`) com *lazy deletion* (entradas antigas com custo `g` desatualizado ou já fechadas são descartadas ao sair do topo).
- Calcula a prioridade como `f(n) = g(n) + w · h(n)` com desempate secundário por menor `h(n)` para manter a expansão direcionada em áreas abertas.
- Suporta conectividade **4** e **8 direções** (custos `1` e `√2`), bloqueio opcional de corte de quina diagonal e três heurísticas:
  - **Manhattan:** `|dx| + |dy|`
  - **Euclidiana:** `√(dx² + dy²)`
  - **Octile:** `max(|dx|, |dy|) + (√2 - 1) · min(|dx|, |dy|)`
- Com `w = 1.0` e heurística admissível o caminho é ótimo; com `w > 1.0` executa **Weighted A\***, reduzindo expansões às custas de possível perda de otimalidade.

#### 2. RRT\* (`src/core/planners/rrtStar.ts`)

- Atua em espaço contínuo 2D dentro de `[-0.45, width - 0.55] × [-0.45, height - 0.55]`.
- Usa PRNG determinístico **Mulberry32** (`src/core/structures/prng.ts`) a partir de `config.seed`, reproduzindo exatamente a mesma árvore e rota para uma mesma seed.
- Em cada chamada de `step()`:
  1. Sorteia uma amostra (retornando `goal` com probabilidade `goalBias`).
  2. Encontra o nó mais próximo da árvore e avança em direção à amostra limitado por `stepSize`.
  3. Valida o novo segmento com travessia DDA exata (`isSegmentCollisionFree`).
  4. Avalia vizinhos dentro de `rewireRadius` e conecta o novo nó ao pai livre de colisão com menor custo acumulado.
  5. Faz **rewiring** nos vizinhos cujo custo diminui ao passar pelo novo nó, atualizando pais e propagando os novos custos aos descendentes com proteção contra ciclos.
  6. Acompanha nós candidatos dentro de `goalTolerance` e reavalia a melhor conexão ao objetivo após cada reconexão.
- Durante a reprodução, a árvore continua refinando até `maxIterations`, destacando a aresta removida (coral tracejada) e a nova aresta (verde).

#### 3. D\* Lite (`src/core/planners/dstarLite.ts`)

- Implementa a versão otimizada de **Koenig & Likhachev (2002)**, fazendo busca incremental reversa do `goal` (`rhs[goal] = 0`) até a célula atual do robô (`robotCell`).
- Mantém `g(s)` (custo atual até o objetivo) e `rhs(s)` (estimativa um passo à frente). Um vértice está consistente quando `g(s) = rhs(s)`.
- Ordena a fila pela chave lexicográfica `[k1, k2]`:
  - `k1 = min(g, rhs) + h(robotCell, s) + km`
  - `k2 = min(g, rhs)`
- As chaves são quantizadas em ponto fixo (`KEY_SCALE = 1e9`) antes de entrar no `MinHeap`, evitando divergências de arredondamento (1 ULP) entre a ordenação do heap e a condição de parada.
- **Atualizações dinâmicas:**
  - `advanceRobot()` move `robotCell` um passo pelo caminho atual sem recalcular o grafo inteiro.
  - `applyObstacleChange(x, y, blocked)` acumula `km += h(sLast, sStart)` sob demanda, atualiza a célula alterada e seus 8 vizinhos e repara apenas vértices inconsistentes em `computeShortestPath()`. Também executa um `AStarPlanner` de referência a partir de `robotCell` para exibir quantos nós cada método expandiu.

#### 4. Hybrid A\* (`src/core/kinematics/bicycle.ts`, `src/core/planners/hybridAStar.ts`)

- Busca poses contínuas `(x, y, θ)` indexadas em grade 3D `(ix, iy, iθ)` com `72` faixas de orientação (`5°` por faixa).
- Integra o **modelo cinemático de bicicleta (Ackermann)** ao longo de arcos `Δs`:
  - `x′ = x + Δs · cos(θ)`
  - `y′ = y + Δs · sin(θ)`
  - `θ′ = θ + (Δs / L) · tan(δ)`
  - Raio mínimo de giro `R_min = L / tan(δ_max)` (entre-eixos `1.3 m`, esterçamento máximo `32°`, `R_min ≈ 2.08 m`, carroceria `1.8 × 1.1 m`).
- Gera `5` primitivas de esterçamento para frente (`-δ_max, -0.5δ_max, 0, +0.5δ_max, +δ_max`) e, quando ativado, `3` de marcha à ré (`-δ_max, 0, +δ_max`), validando colisão **OBB via SAT 2D** em cada subpasso intermediário do arco.
- O custo das arestas inclui penalidades para marcha à ré, troca de direção e ângulo de esterçamento.
- A heurística combina `max(holonomic2D, euclidean)`, onde `holonomic2D` é obtido por um Dijkstra 2D reverso (8 direções) a partir do objetivo para contornar paredes e armadilhas em U.
- Encerra como `no_path` quando a fila esvazia, a pose inicial colide ou o limite `maxIterations` é atingido.

### Gerador de Labirintos Aleatórios (`src/core/environment/mazeGenerator.ts`)

Gera labirintos determinísticos e sempre solucionáveis usando `SeededRandom`:

- **`classic`:** busca em profundidade iterativa (DFS / recursive backtracker) escavando corredores de 1 célula separados por paredes de 1 célula (labirinto perfeito, sem loops).
- **`braided`:** parte do `classic` e remove uma fração (`braidRatio = 0.28`) das paredes junto a becos sem saída, criando loops e rotas alternativas.
- **`wide`:** gera salas e passagens de `4×4` células (`step = 5`) separadas por paredes de 1 célula, oferecendo folga real para as curvas do veículo Ackermann do `Hybrid A*`.

Em todos os estilos, `start` fica na região superior esquerda e `goal` é escolhido por BFS como a célula alcançável mais distante.

### Cenários Padrão (`src/core/presets/maps.ts`)

Cinco mapas fixos de `40 × 26`: `open_field`, `u_trap`, `dense_maze`, `narrow_passage` e `dynamic_warehouse`.

### Métricas (`src/core/metrics/pathMetrics.ts`)

- **Comprimento:** soma Euclidiana dos segmentos consecutivos multiplicada por `cellSizeMeters`.
- **Suavidade angular:** variação angular acumulada `∑|Δθ|` (radianos e graus) e número de curvas.
- **Clearance mínimo:** menor distância Euclidiana entre qualquer nó da rota e o centro do obstáculo mais próximo.
- **Validação de colisão:** checagem independente de células/quinas (`validateGridPath`), segmentos contínuos (DDA) ou carroceria rotacionada (SAT 2D).

### Interface e Visualização (`src/ui/`)

- **Página principal (`landingPage.ts`, `heroCanvas.ts`, `landing.css`):** barra de navegação fixa, canvas animado de fundo no topo (pausa fora da tela, em aba oculta ou com `prefers-reduced-motion`), arena interativa integrada com opção de tela cheia (`Esc` sai), cartões dos 4 algoritmos, painel gráfico alimentado por `benchmarks/results.json` e resumo da arquitetura.
- **Arena interativa (`appController.ts`, `canvasRenderer.ts`, `styles.css`):**
  - Canvas HTML5 HiDPI em camadas para heatmap de custo `g(n)`, fronteira, setas para o nó pai, árvore e *rewiring* do RRT\*, robô e células recalculadas do D\* Lite, arcos frente/ré e carroceria OBB do Hybrid A\* e sobreposição comparativa.
  - Controles de reprodução (`Executar/Pausar`, `Passo +1`, `Instantâneo`, `Resetar`, velocidade), narrador de passos, inspetor de célula no hover, editor de mapa (desenhar/apagar, pincel `1×1`–`3×3`, mover início/objetivo, limpar), gerador de labirintos, marcha e edição dinâmica ao vivo no D\* Lite e modo comparativo com exportação **JSON** e **CSV**.
  - Tradução **PT-BR / EN** (`src/i18n/translations.ts`) salva em `localStorage`.

### Estrutura do Projeto

```text
path-planning-arena/
├── .github/workflows/
│   ├── ci.yml                 # CI Node 22: typecheck, test, build
│   └── deploy-pages.yml       # Build e deploy no GitHub Pages
├── benchmarks/
│   ├── runBenchmarks.ts       # Executor CLI que roda os planejadores nos cenários
│   └── results.json           # Saída JSON consumida pelos gráficos
├── src/
│   ├── core/                  # Algoritmos e geometria em TypeScript puro (sem DOM)
│   │   ├── environment/       # OccupancyGrid, colisão DDA e mazeGenerator
│   │   ├── kinematics/        # Modelo Ackermann, OBB SAT 2D e Dijkstra 2D
│   │   ├── metrics/           # Comprimento, suavidade angular e clearance mínimo
│   │   ├── planners/          # Interface PathPlanner + A*, RRT*, D* Lite, Hybrid A*
│   │   ├── presets/           # 5 mapas fixos
│   │   ├── structures/        # MinHeap binário e PRNG Mulberry32
│   │   └── types.ts
│   ├── i18n/                  # Dicionários PT-BR e EN
│   ├── ui/                    # Página inicial, canvas de fundo, controlador e renderizador
│   └── main.ts
└── tests/                     # Testes unitários e de invariantes (Vitest)
```

### Como Executar Localmente

```bash
npm install
npm run dev
```

Scripts disponíveis:

```bash
npm run typecheck   # Verificação de tipos TypeScript (tsc --noEmit)
npm run test        # Executa todas as suítes Vitest
npm run benchmark   # Regenera benchmarks/results.json via esbuild + Node
npm run build       # Verifica tipos e gera bundle de produção em dist/
npm run preview     # Serve dist/ localmente
```

### Licença

[MIT](./LICENSE)
