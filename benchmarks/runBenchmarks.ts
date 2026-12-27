import fs from 'node:fs';
import path from 'node:path';
import { AStarPlanner, DEFAULT_ASTAR_CONFIG } from '../src/core/planners/astar';
import { DStarLitePlanner, DEFAULT_DSTAR_LITE_CONFIG } from '../src/core/planners/dstarLite';
import { HybridAStarPlanner, DEFAULT_HYBRID_ASTAR_CONFIG } from '../src/core/planners/hybridAStar';
import { RRTStarPlanner, DEFAULT_RRT_STAR_CONFIG } from '../src/core/planners/rrtStar';
import { MAP_PRESETS, buildPresetGrid, type PresetId } from '../src/core/presets/maps';
import type { GridCell, PlannerSnapshot, PlannerStatus } from '../src/core/types';

type PlannerName = 'A*' | 'RRT*' | 'D* Lite' | 'Hybrid A*';

interface ScenarioBenchmarkRow {
  preset: PresetId;
  planner: PlannerName;
  status: PlannerStatus;
  timeMs: number;
  nodesExpanded: number;
  pathLengthM: number;
  smoothnessDeg: number;
  turnCount: number;
  minClearanceM: number | null;
  collisionFree: boolean;
}

interface DynamicReplanRow {
  preset: PresetId;
  stepsAdvanced: number;
  robotCellBeforeBlock: GridCell;
  blockedCell: GridCell;
  statusAfterReplan: PlannerStatus;
  replanMs: number;
  dstarReplanNodes: number;
  astarBaselineNodes: number;
  nodeReductionPct: number | null;
  pathLengthAfterM: number;
  collisionFreeAfter: boolean;
}

interface BenchmarkResults {
  generatedAt: string;
  nodeVersion: string;
  configs: {
    astar: typeof DEFAULT_ASTAR_CONFIG;
    rrtStar: typeof DEFAULT_RRT_STAR_CONFIG;
    dstarLite: typeof DEFAULT_DSTAR_LITE_CONFIG;
    hybridAStar: typeof DEFAULT_HYBRID_ASTAR_CONFIG;
  };
  scenarios: ScenarioBenchmarkRow[];
  dynamicReplans: DynamicReplanRow[];
}

const DYNAMIC_REPLAN_PRESETS: ReadonlyArray<PresetId> = [
  'dynamic_warehouse',
  'dense_maze',
  'open_field',
];
const ADVANCE_STEPS = 3;

function round(value: number, decimals: number): number {
  const factor = 10 ** decimals;
  return Math.round(value * factor) / factor;
}

function toRow(preset: PresetId, planner: PlannerName, snap: PlannerSnapshot): ScenarioBenchmarkRow {
  const m = snap.metrics;
  return {
    preset,
    planner,
    status: snap.status,
    timeMs: round(m.elapsedMs, 2),
    nodesExpanded: m.nodesExpanded,
    pathLengthM: round(m.pathLength, 2),
    smoothnessDeg: round(m.smoothnessDeg, 1),
    turnCount: m.turnCount,
    minClearanceM: Number.isFinite(m.minClearance) ? round(m.minClearance, 2) : null,
    collisionFree: m.collisionFree,
  };
}

function fmtNum(value: number | null, decimals: number): string {
  return value === null ? '—' : value.toFixed(decimals);
}

function runBenchmarks(): BenchmarkResults {
  const scenarios: ScenarioBenchmarkRow[] = [];
  const dynamicReplans: DynamicReplanRow[] = [];

  for (const preset of MAP_PRESETS) {
    const presetId = preset.id;

    // 1. A*
    {
      const grid = buildPresetGrid(presetId);
      const planner = new AStarPlanner();
      planner.init(grid, { ...DEFAULT_ASTAR_CONFIG });
      const snap = planner.solve();
      scenarios.push(toRow(presetId, 'A*', snap));
    }

    // 2. RRT* (deterministic seed: 42)
    {
      const grid = buildPresetGrid(presetId);
      const planner = new RRTStarPlanner();
      planner.init(grid, { ...DEFAULT_RRT_STAR_CONFIG, seed: 42 });
      const snap = planner.solve();
      scenarios.push(toRow(presetId, 'RRT*', snap));
    }

    // 3. D* Lite (+ dynamic replanning on selected presets)
    {
      const grid = buildPresetGrid(presetId);
      const planner = new DStarLitePlanner();
      planner.init(grid, { ...DEFAULT_DSTAR_LITE_CONFIG });
      const initialSnap = planner.solve();
      scenarios.push(toRow(presetId, 'D* Lite', initialSnap));

      if (initialSnap.status === 'found' && DYNAMIC_REPLAN_PRESETS.includes(presetId)) {
        let snap = initialSnap;
        let stepsAdvanced = 0;
        for (let i = 0; i < ADVANCE_STEPS; i++) {
          if (snap.path.length < 3) {
            break;
          }
          snap = planner.advanceRobot();
          stepsAdvanced++;
        }

        if (snap.path.length >= 2) {
          const robotCellBeforeBlock: GridCell = snap.robotCell
            ? { ...snap.robotCell }
            : { ...snap.path[0] };
          // Pick the immediate cell ahead of the robot on the path (avoiding the goal cell)
          const targetIdx = snap.path.length >= 3 ? 1 : -1;
          if (targetIdx >= 0) {
            const blockedCell: GridCell = { ...snap.path[targetIdx] };
            const replanSnap = planner.applyObstacleChange(blockedCell.x, blockedCell.y, true);
            const stats = replanSnap.dstarStats;
            const dstarNodes = stats?.lastReplanNodes ?? 0;
            const astarNodes = stats?.lastAStarBaselineNodes ?? 0;
            const reductionPct =
              astarNodes > 0 ? round(((astarNodes - dstarNodes) / astarNodes) * 100, 1) : null;

            dynamicReplans.push({
              preset: presetId,
              stepsAdvanced,
              robotCellBeforeBlock,
              blockedCell,
              statusAfterReplan: replanSnap.status,
              replanMs: round(stats?.lastReplanMs ?? 0, 2),
              dstarReplanNodes: dstarNodes,
              astarBaselineNodes: astarNodes,
              nodeReductionPct: reductionPct,
              pathLengthAfterM: round(replanSnap.metrics.pathLength, 2),
              collisionFreeAfter: replanSnap.metrics.collisionFree,
            });
          }
        }
      }
    }

    // 4. Hybrid A*
    {
      const grid = buildPresetGrid(presetId);
      const planner = new HybridAStarPlanner();
      planner.init(grid, { ...DEFAULT_HYBRID_ASTAR_CONFIG });
      const snap = planner.solve();
      scenarios.push(toRow(presetId, 'Hybrid A*', snap));
    }
  }

  return {
    generatedAt: new Date().toISOString(),
    nodeVersion: process.version,
    configs: {
      astar: { ...DEFAULT_ASTAR_CONFIG },
      rrtStar: { ...DEFAULT_RRT_STAR_CONFIG, seed: 42 },
      dstarLite: { ...DEFAULT_DSTAR_LITE_CONFIG },
      hybridAStar: {
        ...DEFAULT_HYBRID_ASTAR_CONFIG,
        vehicle: { ...DEFAULT_HYBRID_ASTAR_CONFIG.vehicle },
      },
    },
    scenarios,
    dynamicReplans,
  };
}

function formatScenarioTable(rows: ScenarioBenchmarkRow[]): string {
  const header =
    '| Preset | Planner | Status | Time (ms) | Nodes | Length (m) | Smoothness (deg) | Clearance (m) | Collision-Free |';
  const sep =
    '| :--- | :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: |';
  const body = rows.map(
    (r) =>
      `| \`${r.preset}\` | ${r.planner} | \`${r.status}\` | ${r.timeMs.toFixed(2)} | ${r.nodesExpanded} | ${r.status === 'found' ? r.pathLengthM.toFixed(2) : '—'} | ${r.status === 'found' ? r.smoothnessDeg.toFixed(1) : '—'} | ${r.status === 'found' ? fmtNum(r.minClearanceM, 2) : '—'} | ${r.collisionFree ? 'Yes' : 'No'} |`,
  );
  return [header, sep, ...body].join('\n');
}

function formatReplanTable(rows: DynamicReplanRow[]): string {
  const header =
    '| Preset | Steps Adv. | Blocked Cell | Status | Replan (ms) | D* Lite Nodes | A* Baseline Nodes | Savings (%) | Length After (m) | Collision-Free |';
  const sep =
    '| :--- | ---: | :---: | :--- | ---: | ---: | ---: | ---: | ---: | :---: |';
  const body = rows.map(
    (r) =>
      `| \`${r.preset}\` | ${r.stepsAdvanced} | (${r.blockedCell.x}, ${r.blockedCell.y}) | \`${r.statusAfterReplan}\` | ${r.replanMs.toFixed(2)} | ${r.dstarReplanNodes} | ${r.astarBaselineNodes} | ${r.nodeReductionPct !== null ? `${r.nodeReductionPct.toFixed(1)}%` : '—'} | ${r.statusAfterReplan === 'found' ? r.pathLengthAfterM.toFixed(2) : '—'} | ${r.collisionFreeAfter ? 'Yes' : 'No'} |`,
  );
  return [header, sep, ...body].join('\n');
}

const results = runBenchmarks();
const outputPath = path.resolve(process.cwd(), 'benchmarks', 'results.json');
fs.mkdirSync(path.dirname(outputPath), { recursive: true });
fs.writeFileSync(outputPath, `${JSON.stringify(results, null, 2)}\n`, 'utf-8');

console.log(`Path Planning Arena — Benchmark Results (${results.nodeVersion})`);
console.log(`Generated at: ${results.generatedAt}\n`);
console.log('### Static Planning Benchmarks (4 Planners x 5 Presets)\n');
console.log(formatScenarioTable(results.scenarios));
console.log('\n### Dynamic D* Lite Replanning (Advance 3 Steps, Block Cell Ahead)\n');
console.log(formatReplanTable(results.dynamicReplans));
console.log(`\nSaved structured results to ${path.relative(process.cwd(), outputPath)}`);
