/**
 * 禁止布线区域（PCB_PrimitiveRegion）障碍采集、拉紧与自动布线回归测试
 * 运行方式：npx tsx test/prohibited-region-test.ts
 */

import * as fs from 'fs';
import * as path from 'path';
import {
	normalizeRegionObj,
	isTrackProhibitedRegion,
	parseRegionContours,
	buildProhibitedRegionObstacles,
	collectProhibitedRegionObstacles,
} from '../src/router/prohibited-region';
import { runTightenJob, TightenJobInput, TightenJobEvent } from '../src/router/tighten-job';
import { initOfflineWasm } from '../src/router/offline-wasm';
import { getTightenWasm } from '../src/router/wasm-tighten';
import { PlanningEngine } from '../src/router/planning-engine';
import type { RenderedPrim, EnginePad, PadShape, PlannedVia } from '../src/router/planning-engine';
import type { DRCRules } from '../src/router/drc-rules';
import * as C from '../src/router/tighten-core';

let passed = 0;
let failed = 0;

function assert(condition: boolean, message: string): void {
	if (condition) {
		console.log(`  ✅ ${message}`);
		passed++;
	} else {
		console.error(`  ❌ ${message}`);
		failed++;
	}
}

const queue: Array<{ name: string; fn: () => Promise<void> | void }> = [];
function describe(name: string, fn: () => Promise<void> | void): void {
	queue.push({ name, fn });
}

const drc: DRCRules = {
	traceWidthMil: 10,
	clearanceMil: 6,
	trackToTrackMil: 6,
	trackToLineMil: 6,
	trackToBoardMil: 10,
	trackToPadMil: 6,
	trackToFillMil: 10,
	holeToHoleMil: 12,
};

const L = (net: string, x1: number, y1: number, x2: number, y2: number, layer: number): RenderedPrim =>
	({ kind: 'line', net, layer, x1, y1, x2, y2 });

const poly = (net: string, pts: number[][], layer: number): RenderedPrim[] =>
	pts.slice(1).map((p, i) => L(net, pts[i][0], pts[i][1], p[0], p[1], layer));

function mkRun(id: number, net: string, prims: RenderedPrim[], width: number) {
	return {
		id,
		net,
		layer: prims[0].layer,
		width,
		a: C.primStart(prims[0]),
		b: C.primEnd(prims[prims.length - 1]),
		prims,
	};
}

function makeBrowserRegion(opts: {
	id: string;
	layer: number;
	ruleType: number[];
	source: any;
	lineWidth: number;
}) {
	return {
		getState_PrimitiveId: () => opts.id,
		getState_Layer: () => opts.layer,
		getState_RuleType: () => opts.ruleType,
		getState_LineWidth: () => opts.lineWidth,
		getState_ComplexPolygon: () => ({
			getSource: () => opts.source,
		}),
	};
}

function sampleChain(prims: RenderedPrim[], step: number): Array<{ x: number; y: number }> {
	const out: Array<{ x: number; y: number }> = [];
	for (const p of prims) {
		const l = C.primLen(p);
		const n = Math.max(1, Math.ceil(l / step));
		for (let k = 0; k <= n; k++) {
			const t = k / n;
			if (p.kind === 'line') {
				out.push({
					x: (p.x1 ?? 0) + ((p.x2 ?? 0) - (p.x1 ?? 0)) * t,
					y: (p.y1 ?? 0) + ((p.y2 ?? 0) - (p.y1 ?? 0)) * t,
				});
			} else {
				const a = (p.startAngle ?? 0) + (p.sweep ?? 0) * t;
				out.push({
					x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(a),
					y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(a),
				});
			}
		}
	}
	return out;
}

function minDistToRect(prims: RenderedPrim[], x0: number, y0: number, x1: number, y1: number): number {
	const sh: C.Shape = {
		t: 'poly',
		pts: [{ x: x0, y: y0 }, { x: x1, y: y0 }, { x: x1, y: y1 }, { x: x0, y: y1 }],
	};
	let best = Infinity;
	for (const pt of sampleChain(prims, 0.5)) {
		best = Math.min(best, C.shapeDist(sh, pt.x, pt.y));
	}
	return best;
}

async function runTightenWithEngine(input: TightenJobInput): Promise<{
	events: TightenJobEvent[];
	final: Map<number, RenderedPrim[]>;
	vias: PlannedVia[];
}> {
	const eng = new PlanningEngine();
	eng.initTightenWorld(input.drc, input.allPads, input.baseWorld, input.padShapes);
	const events: TightenJobEvent[] = [];
	await runTightenJob(input, m => events.push(m), () => false, eng);
	const final = new Map<number, RenderedPrim[]>();
	for (const r of input.runs) final.set(r.id, r.prims);
	const vias = input.vias.map(v => ({ ...v }));
	for (const e of events) {
		if (e.type === 'tightenRun' && e.prims) final.set(e.id, e.prims);
		if (e.type === 'tightenBatch') {
			for (const it of e.items) if (it.prims) final.set(it.id, it.prims);
		}
		if (e.type === 'viaMove') {
			const v = vias.find(x => x.net === e.net && Math.hypot(x.x - e.oldX, x.y - e.oldY) < 0.5);
			if (v) { v.x = e.x; v.y = e.y; }
		}
	}
	return { events, final, vias };
}

describe('规则过滤、多边形闭合与层归一化', async () => {
	const rectPath = [100, 20, 'L', 220, 20, 220, 100, 100, 100, 100, 20];
	const unclosedPath = [100, 20, 'L', 220, 20, 220, 100, 100, 100];

	const regions = [
		makeBrowserRegion({ id: 'top_nowires', layer: 1, ruleType: [6, 5, 7], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'bot_nowires', layer: 2, ruleType: [5], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'multi_nowires', layer: 12, ruleType: [2, 5], source: ['R', 300, 100, 80, 60, 0, 0], lineWidth: 0 }),
		makeBrowserRegion({ id: 'pours_only', layer: 1, ruleType: [7], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'components_only', layer: 1, ruleType: [2, 6, 7], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'rule_region', layer: 1, ruleType: [9], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'empty_rules', layer: 1, ruleType: [], source: rectPath, lineWidth: 0.2 }),
		makeBrowserRegion({ id: 'inner_layer', layer: 15, ruleType: [5], source: rectPath, lineWidth: 0.2 }),
		{ primitiveId: 'epcb_nested', layerId: 1, regionType: 'PROHIBIT', prohibitType: ['TRACK', 'COPPER'], path: [unclosedPath], width: 0 },
		{ primitiveId: 'rule_type_non_prohibit', layerId: 1, regionType: 'RULE', prohibitType: ['TRACK'], path: [rectPath] },
	];

	const obs = await collectProhibitedRegionObstacles(
		{ pcb_PrimitiveRegion: { getAll: async () => regions } },
		drc,
		true,
	);
	const groups = new Set(obs.map(o => o.group));
	assert(groups.size === 4, `仅收集 4 个禁止布线区域（实际 ${groups.size}：${[...groups].join(', ')}）`);

	const topObs = obs.filter(o => o.group?.includes('top_nowires'));
	const botObs = obs.filter(o => o.group?.includes('bot_nowires'));
	const multiObs = obs.filter(o => o.group?.includes('multi_nowires'));
	const unclosedObs = obs.filter(o => o.group?.includes('epcb_nested'));

	assert(topObs.length > 0 && topObs.every(o => o.layer === 1), '顶层禁布区保持 layer=1 且独立分组');
	assert(botObs.length > 0 && botObs.every(o => o.layer === 2), '同坐标底层禁布区保持 layer=2 不与顶层合并');
	assert(multiObs.length > 0 && multiObs.every(o => o.layer === undefined), '多层（12）禁布区映射为全层（layer=undefined）');
	assert(unclosedObs.filter(o => !o.blockerOnly).length === 4, '未首尾闭合的 4 顶点路径补全闭合，保留全部 4 个角点');

	const nonWire = [
		normalizeRegionObj(regions[3]),
		normalizeRegionObj(regions[4]),
		normalizeRegionObj(regions[5]),
		normalizeRegionObj(regions[6]),
		normalizeRegionObj(regions[9]),
	];
	assert(nonWire.every(r => !isTrackProhibitedRegion(r)), '仅禁覆铜/禁元件/约束区域/空规则均不误判为禁布线');

	const circleContours = parseRegionContours(['CIRCLE', 50, 50, 30]);
	assert(circleContours.length === 1 && circleContours[0].length >= 25, '圆形禁布区正常离散并闭合');

	const graceful = await collectProhibitedRegionObstacles({}, drc, true);
	assert(graceful.length === 0, '缺少 pcb_PrimitiveRegion API 时安全返回空数组');
});

describe('拉紧（含阶段 1 弹性拉紧与阶段 2 重解）：避让同层/多层禁布区、放行异层与仅禁覆铜', async () => {
	// 合成禁布矩形 x: 120..240, y: 20..100；原走线从下方 y=0 绕过，拉直后会横穿矩形内部
	const keepoutRect = [120, 20, 'L', 240, 20, 240, 100, 120, 100, 120, 20];
	const topRoute = poly('SIG_TOP', [[60, 60], [60, -10], [300, -10], [300, 60]], 1);
	const botRoute = poly('SIG_BOT', [[60, 60], [60, -10], [300, -10], [300, 60]], 2);

	// 1. 对照（无禁布区）：两层走线都会被拉成 y=60 直线穿过矩形
	const baseline = await runTightenWithEngine({
		type: 'tighten',
		drc,
		allPads: [],
		padShapes: {},
		baseWorld: [],
		vias: [],
		runs: [mkRun(0, 'SIG_TOP', topRoute, 10), mkRun(1, 'SIG_BOT', botRoute, 10)],
	});
	assert(minDistToRect(baseline.final.get(0)!, 120, 20, 240, 100) < -10, '对照：无禁布区时顶层走线拉直穿入矩形');

	// 2. 仅顶层禁布线（NO_WIRES=5）：顶层必须留在矩形外，底层不受影响
	const topOnlyObs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'k_top', layer: 1, ruleType: [6, 5, 7], source: keepoutRect, lineWidth: 0.2 })],
		drc,
		true,
	);
	const topOnly = await runTightenWithEngine({
		type: 'tighten',
		drc,
		allPads: [],
		padShapes: {},
		baseWorld: topOnlyObs,
		vias: [],
		runs: [mkRun(0, 'SIG_TOP', topRoute, 10), mkRun(1, 'SIG_BOT', botRoute, 10)],
	});
	const dTop = minDistToRect(topOnly.final.get(0)!, 120, 20, 240, 100) - 5;
	const dBot = minDistToRect(topOnly.final.get(1)!, 120, 20, 240, 100);
	assert(dTop > 0, `顶层禁布区拦截顶层走线，铜边保持在禁布区外（净距 ${dTop.toFixed(2)}mil > 0）`);
	assert(dBot < -10, '顶层禁布区不误拦底层走线');

	// 3. 多层禁布线（layer=12）：顶层和底层均不得侵入
	const multiObs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'k_multi', layer: 12, ruleType: [5], source: keepoutRect, lineWidth: 0.2 })],
		drc,
		true,
	);
	const multiRes = await runTightenWithEngine({
		type: 'tighten',
		drc,
		allPads: [],
		padShapes: {},
		baseWorld: multiObs,
		vias: [],
		runs: [mkRun(0, 'SIG_TOP', topRoute, 10), mkRun(1, 'SIG_BOT', botRoute, 10)],
	});
	assert(minDistToRect(multiRes.final.get(0)!, 120, 20, 240, 100) - 5 > 0, '多层禁布区拦截顶层走线');
	assert(minDistToRect(multiRes.final.get(1)!, 120, 20, 240, 100) - 5 > 0, '多层禁布区拦截底层走线');

	// 4. 仅禁覆铜（ruleType=[7]）与约束区域（ruleType=[9]）：不拦截走线拉直
	const nonBlockObs = buildProhibitedRegionObstacles(
		[
			makeBrowserRegion({ id: 'k_pour', layer: 1, ruleType: [7], source: keepoutRect, lineWidth: 0.2 }),
			makeBrowserRegion({ id: 'k_rule', layer: 1, ruleType: [9], source: keepoutRect, lineWidth: 0.2 }),
		],
		drc,
		true,
	);
	const nonBlock = await runTightenWithEngine({
		type: 'tighten',
		drc,
		allPads: [],
		padShapes: {},
		baseWorld: nonBlockObs,
		vias: [],
		runs: [mkRun(0, 'SIG_TOP', topRoute, 10)],
	});
	assert(minDistToRect(nonBlock.final.get(0)!, 120, 20, 240, 100) < -10, '仅禁覆铜/约束区域不阻止走线拉紧');
});

describe('过孔挪动阶段：不得将过孔挪入禁止布线区域', async () => {
	// 顶层 (0, 60) -> 过孔 (150, -30) -> 底层 (300, 60)，直连走廊 x: 25..275, y: 20..100 为顶层禁布区
	const keepoutRect = [25, 20, 'L', 275, 20, 275, 100, 25, 100, 25, 20];
	const obs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'k_via', layer: 1, ruleType: [5], source: keepoutRect, lineWidth: 0.2 })],
		drc,
		true,
	);
	const padShapes: Record<string, PadShape> = {
		'0.00,60.00': { pad: ['ELLIPSE', 30, 30], hole: null, rotation: 0 },
		'300.00,60.00': { pad: ['ELLIPSE', 30, 30], hole: null, rotation: 0 },
	};
	const allPads: EnginePad[] = [
		{ x: 0, y: 60, net: 'VNET', id: 'P0', layer: 1, padType: 'smd', holeDiameter: 0, radius: 15, rotation: 0, index: 0 },
		{ x: 300, y: 60, net: 'VNET', id: 'P1', layer: 2, padType: 'smd', holeDiameter: 0, radius: 15, rotation: 0, index: 1 },
	];
	const makeInput = (baseWorld: typeof obs): TightenJobInput => ({
		type: 'tighten',
		drc,
		allPads,
		padShapes,
		baseWorld,
		vias: [{ net: 'VNET', x: 150, y: -30, dia: 24, hole: 12 }],
		runs: [
			mkRun(0, 'VNET', [L('VNET', 0, 60, 150, -30, 1)], 10),
			mkRun(1, 'VNET', [L('VNET', 150, -30, 300, 60, 2)], 10),
		],
	});
	const sh: C.Shape = {
		t: 'poly',
		pts: [{ x: 25, y: 20 }, { x: 275, y: 20 }, { x: 275, y: 100 }, { x: 25, y: 100 }],
	};
	const ctrl = await runTightenWithEngine(makeInput([]));
	assert(C.shapeDist(sh, ctrl.vias[0].x, ctrl.vias[0].y) < 0, `对照：无禁布区时过孔被挪入矩形内部（(${ctrl.vias[0].x.toFixed(1)},${ctrl.vias[0].y.toFixed(1)})）`);
	const res = await runTightenWithEngine(makeInput(obs));
	const via = res.vias[0];
	const viaClear = C.shapeDist(sh, via.x, via.y) - via.dia / 2;
	assert(viaClear > 0, `挪孔后过孔铜环保持在禁布区外（(${via.x.toFixed(1)},${via.y.toFixed(1)}), 净距 ${viaClear.toFixed(2)}mil > 0）`);
});

describe('自动布线（PlanningEngine.plan）：绕行单层禁布区不侵入内部', async () => {
	const keepoutRect = [120, 20, 'L', 240, 20, 240, 140, 120, 140, 120, 20];
	const obs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'k_route', layer: 1, ruleType: [5], source: keepoutRect, lineWidth: 0.2 })],
		drc,
		false,
	);
	const padShapes: Record<string, PadShape> = {
		'40.00,80.00': { pad: ['ELLIPSE', 32, 32], hole: null, rotation: 0 },
		'320.00,80.00': { pad: ['ELLIPSE', 32, 32], hole: null, rotation: 0 },
	};
	const pads: EnginePad[] = [
		{ x: 40, y: 80, net: 'RNET', id: 'RP0', layer: 1, padType: 'smd', holeDiameter: 0, radius: 16, rotation: 0, index: 0 },
		{ x: 320, y: 80, net: 'RNET', id: 'RP1', layer: 1, padType: 'smd', holeDiameter: 0, radius: 16, rotation: 0, index: 1 },
	];
	const eng = new PlanningEngine();
	const result = await eng.plan({
		drc,
		allPads: pads,
		padShapes,
		staticObstacles: obs,
		networks: [{ name: 'RNET', pads }],
		copperLayers: 1,
		options: { routeLayers: [1], viaFallback: false, budgetMs: 30_000 },
	});
	const net = result.nets.find(n => n.name === 'RNET');
	assert(
		result.routedNets.includes('RNET') && result.failed.length === 0 && result.partial.length === 0 && !!net && net.prims.length > 0,
		'自动布线绕行禁布区成功布通',
	);
	if (net && net.prims.length) {
		const dEdge = minDistToRect(net.prims, 120, 20, 240, 140) - drc.traceWidthMil / 2;
		assert(dEdge > 0, `自动布线铜边未侵入禁布区（净距 ${dEdge.toFixed(2)}mil > 0）`);
	}
});

describe('大尺寸与凹多边形禁布区：障碍圆收敛、零外凸且不误封凹口', async () => {
	// 1. 2400×1600mil 大禁布区：固定步长网格会产生 >20000 圆，自适应内切圆应保持在数百以内
	const bigRect = [0, 0, 'L', 2400, 0, 2400, 1600, 0, 1600, 0, 0];
	const bigObs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'big', layer: 1, ruleType: [5], source: bigRect, lineWidth: 0 })],
		drc,
		true,
	);
	assert(bigObs.length < 900, `大尺寸禁布区障碍圆数量收敛（${bigObs.length} < 900）`);

	const bigShape: C.Shape = {
		t: 'poly',
		pts: [{ x: 0, y: 0 }, { x: 2400, y: 0 }, { x: 2400, y: 1600 }, { x: 0, y: 1600 }],
	};
	const expectedR = drc.trackToTrackMil + drc.traceWidthMil / 2 + 0.5;
	let maxProtrude = 0;
	for (const o of bigObs) {
		const dBoundary = -C.shapeDist(bigShape, o.x, o.y);
		maxProtrude = Math.max(maxProtrude, o.r - (Math.max(0, dBoundary) + expectedR));
	}
	assert(maxProtrude <= 1e-6, `所有内部圆严格落在 r 外扩包络内（最大外凸 ${maxProtrude.toFixed(6)}mil）`);

	let uncovered = 0;
	for (let x = 20; x < 2400; x += 60) {
		for (let y = 20; y < 1600; y += 60) {
			if (!bigObs.some(o => Math.hypot(x - o.x, y - o.y) <= o.r)) uncovered++;
		}
	}
	assert(uncovered === 0, `大禁布区内部采样点 100% 覆盖（漏覆 ${uncovered}）`);

	// 2. 凹 L 形禁布区：外凹口 (200, 200) 距多边形边界 60mil，任何障碍圆不得侵入凹口中心
	const lPoly = [0, 0, 'L', 280, 0, 280, 140, 140, 140, 140, 280, 0, 280, 0, 0];
	const lObs = buildProhibitedRegionObstacles(
		[makeBrowserRegion({ id: 'concave', layer: 1, ruleType: [5], source: lPoly, lineWidth: 0 })],
		drc,
		true,
	);
	const notchBlocked = lObs.some(o => Math.hypot(200 - o.x, 200 - o.y) < o.r);
	assert(!notchBlocked, '凹 L 形禁布区不误封外凹口');
});

(async () => {
	const wasmPath = path.resolve(process.cwd(), 'wasm', 'rb-solver.wasm');
	const ok = await initOfflineWasm(new Uint8Array(fs.readFileSync(wasmPath)));
	if (!ok || !getTightenWasm()) {
		console.error('❌ WASM 初始化失败');
		process.exit(1);
	}
	for (const g of queue) {
		console.log(`\n▶ ${g.name}`);
		await g.fn();
	}
	console.log(`\n${passed} passed, ${failed} failed`);
	if (failed > 0) process.exit(1);
})();
