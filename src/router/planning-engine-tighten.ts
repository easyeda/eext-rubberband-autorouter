/**
 * planning-engine / tighten 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
 */
import {
	RBObstacle, RBPrimitive, capsuleToCircles,
	buildPolylineObstacle,
	pointSegDist, segSegDist, padExitModel, padShapeToCircles, padShapeDistance, fanoutFillet,
	slotCoverHalfExtents,
} from './rubberband-engine';
import { routeConnection, validatePrimsAgainst } from './visibility-router';
import { polygonToRect } from './rubberband-engine';
import { buildExitCandidates, routePadEdge, stubFeasible, PadTerminal } from './edge-router';
import { gridRoute, GridPrim, gridStats, gridStatsReset } from './wasm-grid';
import { NGPad, NGStatic, NGFixed, NGSeg, NGRequest, NGResult, ngPadShapeFromRaw } from './wasm-ngrid-abi';
import { getNgridWasm } from './wasm-ngrid';
import { getGeoWasm } from './wasm-geo';
import { DRCRules, traceWidthForNet, viaSizeForNet, maxTraceWidth } from './drc-rules';
import { SpatialGrid, ObstacleIndex } from './spatial-index';
import {
	PlanOptions, EnginePad, RenderedPrim, PlannedVia, PadShape, PlanningInput, NetPadProgress,
	PlanningCallbacks, PlannedNetResult, PlanningResult,
	VIA_WALL_EXTRA, CLR_EPS,
	mergePrims, renderedLength, isGroundNetName, isPowerNetName,
	getRoutingLayer, bottomCapable, arcTangent, stubEndDir, primDepartDir,
	reversePrim, orderRunChain, primsSeqEqual,
	geoPrimInput, geoPadShapeFields, geoPadInput,
	type GeoPadInput,
} from './planning-core';
import type { PlanningEngine } from './planning-engine';

declare module './planning-engine' {
	interface PlanningEngine {
		initTightenWorld(drc: DRCRules, allPads: EnginePad[], baseWorld: RBObstacle[], padShapes?: Record<string, PadShape>): void;
		addRunToWorld(prims: RenderedPrim[]): string[];
		addViaToWorld(v: PlannedVia): void;
		removeWorldGroups(groups: string[]): void;
		splitRunsForTighten(prims: RenderedPrim[], vias: PlannedVia[]): Array<{ prims: RenderedPrim[]; a: { x: number; y: number }; b: { x: number; y: number }; layer: number }>;
		solveRunSegment(a: { x: number; y: number }, b: { x: number; y: number }, layer: number, netName: string): Promise<RenderedPrim[] | null>;
		rerouteNetMST(netName: string, layer: number): Promise<RenderedPrim[] | null>;
		padViolations(prims: RenderedPrim[], netName: string): number;
		primsClearOfOthers(prims: RenderedPrim[], netName: string): Promise<boolean>;
		smoothRun(prims: RenderedPrim[], netName: string): RenderedPrim[];
		tautenRun(prims: RenderedPrim[], netName: string): RenderedPrim[];
		solveViaRuns(name: string, orig: RenderedPrim[], origVias: PlannedVia[]): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null>;
		splitIntoRuns(prims: RenderedPrim[], vias: PlannedVia[]): { segments: Array<{ prims: RenderedPrim[]; a: { x: number; y: number }; b: { x: number; y: number }; layer: number; groups?: string[] }>; leftover: RenderedPrim[] };
		countPadViolations(prims: RenderedPrim[], netName: string): number;
		resolveImportedNet(name: string, origVias: PlannedVia[]): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null>;
	}
}

const methods = {
	// ── 按段拉紧的公开接口（topological-router 逐段增量处理用） ──

	/** 初始化拉紧世界（全画布静态铜 + 焊盘形状上下文） */
	initTightenWorld(
		this: PlanningEngine,
		drc: DRCRules, allPads: EnginePad[], baseWorld: RBObstacle[],
		padShapes?: Record<string, PadShape>,
	): void {
		this.drc = drc;
		this.allPads = allPads;
		this.padShapes = padShapes ?? {};
		this.callbacks = {};
		this.planOptions = { connectivityFirst: true, optimize: false };
		this.padObstacleCache.clear();
		this.padViolationGrid.clear();
		this.padExtentCache.clear();
		this.rowInfo.clear();
		const byNetPads = new Map<string, EnginePad[]>();
		for (const p of allPads) {
			const arr = byNetPads.get(p.net);
			if (arr) arr.push(p); else byNetPads.set(p.net, [p]);
		}
		this.prioritizeRowInteriorPads(
			[...byNetPads.values()].map(ps => ({ net: { name: ps[0].net, pads: ps }, tier: 1 })));
		this.dynamicObstacles = baseWorld.filter(o =>
			!!o && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r));
	},

	/** 把一段铜皮登记进世界，返回其障碍组（撤销用） */
	addRunToWorld(this: PlanningEngine, prims: RenderedPrim[]): string[] {
		const before = new Set<RBObstacle>(this.dynamicObstacles);
		this.addRenderedToObstacles(mergePrims(prims));
		const added = this.dynamicObstacles.filter(o => !before.has(o));
		return [...new Set(added.map(o => o.group ?? ''))].filter(g => !!g);
	},

	/** 登记过孔障碍 */
	addViaToWorld(this: PlanningEngine, v: PlannedVia): void {
		this.dynamicObstacles.push(this.viaObstacleOf(v));
	},

	/** 撤销障碍组 */
	removeWorldGroups(this: PlanningEngine, groups: string[]): void {
		if (!groups.length) return;
		const set = new Set(groups);
		this.dynamicObstacles = this.dynamicObstacles.filter(o => !set.has(o.group ?? ''));
	},

	/** 原走线按节点图切「连续导线段」（分支/过孔为边界） */
	splitRunsForTighten(
		this: PlanningEngine,
		prims: RenderedPrim[], vias: PlannedVia[],
	): Array<{ prims: RenderedPrim[]; a: { x: number; y: number }; b: { x: number; y: number }; layer: number }> {
		const split = this.splitIntoRuns(prims, vias);
		return split.segments.map(s => ({ prims: s.prims, a: s.a, b: s.b, layer: s.layer }));
	},

	/** 单段求解：tier-1 焊盘为墙，tier-2 无墙（由调用方做焊盘零违规门） */
	async solveRunSegment(this: PlanningEngine, a: { x: number; y: number }, b: { x: number; y: number }, layer: number, netName: string,
	): Promise<RenderedPrim[] | null> {
		const obsAt = (ly: number) => this.dynamicObstacles.filter(o =>
			!(o.net && o.net === netName) && (o.layer === undefined || o.layer === ly));
		const run = async (obs: RBObstacle[]): Promise<RenderedPrim[] | null> => {
			// 走廊级别与预算：拉紧是「允许 10 分钟」的离线任务，300ms/60-150mil
			// 对真正绕路的段太紧（超时即无解 → 画布上表现为「拉紧没作用」）。
			const r = await routeConnection(a, b, obs, netName, [150, 500], 1200, () => false);
			if (!r.ok || !r.prims.length) return null;
			return r.prims.map(p => ({ ...(p as RenderedPrim), net: netName, layer }));
		};
		const padWalls = this.padObstacles(this.allPads, netName).filter(o =>
			o.layer === undefined || o.layer === layer);
		const t1 = await run([...padWalls, ...obsAt(layer)]);
		if (t1) return t1;
		return await run(obsAt(layer));
	},

	/**
	 * 整网拆线重布（拉紧菜单用）：按 MST 取焊盘对，逐边可视图重解。
	 *
	 * 逐「连续导线段」拉直只能删段内顶点——只要网里有一个 T 型分支，绕路
	 * 就横跨多个 run，单段求解永远够不到（用户实测：两个焊盘的网被布成
	 * 大兜圈，拉紧后只在钝角处加了圆弧）。整网按「两两最近焊盘」重布才能
	 * 把这个兜圈换成直连。
	 *
	 * 只处理「整网都在同一层、且所有焊盘都能落在该层」的网；有跨层焊盘
	 * 或已有过孔的网由调用方跳过（换层拓扑不在本函数职责内）。
	 */
	async rerouteNetMST(this: PlanningEngine, netName: string, layer: number): Promise<RenderedPrim[] | null> {
		const all = this.allPads.filter(p => p.net === netName);
		if (all.length < 2) return null;
		const usable = all.filter(p => p.layer === 12 || p.padType === 'th' || p.layer === layer);
		if (usable.length !== all.length) return null;
		const edges = this.computeMST(usable);
		const out: RenderedPrim[] = [];
		for (const [i, j] of edges) {
			const seg = await this.solveRunSegment(usable[i], usable[j], layer, netName);
			if (!seg) return null;
			const merged = mergePrims(seg);
			const sm = this.smoothCorners(merged, netName);
			out.push(...(sm.length ? sm : merged));
		}
		return out.length ? out : null;
	},

	/** 焊盘违规计数（公开包装） */
	padViolations(this: PlanningEngine, prims: RenderedPrim[], netName: string): number {
		return this.countPadViolations(prims, netName);
	},

	/** 外网铜皮校验（公开包装） */
	async primsClearOfOthers(this: PlanningEngine, prims: RenderedPrim[], netName: string): Promise<boolean> {
		const layers = new Set(prims.map(p => p.layer ?? 1));
		// 焊盘也纳入——之前只查 dynamicObstacles（走线/过孔）不含焊盘，A\* 重解
		// 候选压到焊盘会过闸、再产出真 DRC 错误（用户实测）。
		const padObs = this.padObstacles(this.allPads, netName);
		for (const ly of layers) {
			const pr = prims.filter(p => (p.layer ?? 1) === ly);
			if (!pr.length) continue;
			const obs = [
				...this.dynamicObstacles.filter(o =>
					!(o.net && o.net === netName) && (o.layer === undefined || o.layer === ly)),
				...padObs.filter(o => o.layer === undefined || o.layer === ly),
			];
			if (!await validatePrimsAgainst(pr as unknown as RBPrimitive[], obs, netName)) return false;
		}
		return true;
	},

	/** 拐角圆弧圆润（公开包装） */
	smoothRun(this: PlanningEngine, prims: RenderedPrim[], netName: string): RenderedPrim[] {
		return this.smoothCorners(mergePrims(prims), netName);
	},

	/**
	 * 段内橡皮筋拉紧（string-pulling）：同层连续直线链上，若「隔点直连」不侵入
	 * 任何障碍，就删掉中间顶点——45° 楼梯、兜底小折弯被拉成最紧折线。只删顶点、
	 * 不动端点与受保护顶点（焊盘/过孔/分支点），逐段净距复核，不产生 DRC 违规。
	 * 这是「两两导线段之间求最短距离」的几何实现；与 tautenNet 同构，只是
	 * 作用在任意一段 prims 上并返回结果（拉紧菜单逐段调用）。
	 */
	tautenRun(this: PlanningEngine, prims: RenderedPrim[], netName: string): RenderedPrim[] {
		if (prims.length < 3) return prims;
		const obsCache = new Map<number, RBObstacle[]>();
		const obsFor = (layer: number): RBObstacle[] => {
			let o = obsCache.get(layer);
			if (!o) {
				o = this.layerObstacles(netName, layer, true);
				obsCache.set(layer, o);
			}
			return o;
		};
		const segClear = (x1: number, y1: number, x2: number, y2: number, layer: number): boolean => {
			const minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
			const miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
			for (const o of obsFor(layer)) {
				if (o.soft) continue;
				if (o.net && o.net === netName) continue;
				if (o.layer !== undefined && o.layer !== layer) continue;
				const rr = o.r + 0.2;
				if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy) continue;
				if (o.kind === 'circle') {
					if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr) return false;
				} else {
					const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
					const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
					const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
					for (let s = 0; s <= steps; s++) {
						const t = s / steps;
						if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, x1, y1, x2, y2) < rr) return false;
					}
				}
			}
			return true;
		};
		const merged = mergePrims(prims);
		// 受保护顶点：焊盘中心 / 过孔中心 / 分支点（≥3 段共享端点）
		const prot = new Set<string>();
		const kOf = (x: number, y: number) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;
		for (const v of this.plannedVias) if (v.net === netName) prot.add(kOf(v.x, v.y));
		for (const pd of this.allPads) if (pd.net === netName) prot.add(kOf(pd.x, pd.y));
		const endCount = new Map<string, number>();
		for (const p of merged) {
			if (p.kind !== 'line') continue;
			const a = kOf(p.x1!, p.y1!), b = kOf(p.x2!, p.y2!);
			endCount.set(a, (endCount.get(a) ?? 0) + 1);
			endCount.set(b, (endCount.get(b) ?? 0) + 1);
		}
		for (const [k, c] of endCount) if (c >= 3) prot.add(k);
		const out: RenderedPrim[] = [];
		let i = 0;
		let changed = false;
		while (i < merged.length) {
			const cur = merged[i];
			if (cur.kind !== 'line') { out.push(cur); i++; continue; }
			const chain: RenderedPrim[] = [cur];
			let j = i + 1;
			while (j < merged.length) {
				const nxt = merged[j];
				if (nxt.kind !== 'line' || nxt.layer !== cur.layer) break;
				const tail = chain[chain.length - 1];
				if (Math.hypot((tail.x2 ?? 0) - (nxt.x1 ?? 0), (tail.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6) break;
				chain.push(nxt);
				j++;
			}
			if (chain.length >= 2) {
				const pts: Array<{ x: number; y: number }> = [{ x: chain[0].x1!, y: chain[0].y1! }];
				for (const c of chain) pts.push({ x: c.x2!, y: c.y2! });
				for (let pass = 0; pass < 4; pass++) {
					let removed = false;
					for (let k = 1; k < pts.length - 1; k++) {
						if (prot.has(kOf(pts[k].x, pts[k].y))) continue;
						if (segClear(pts[k - 1].x, pts[k - 1].y, pts[k + 1].x, pts[k + 1].y, cur.layer)) {
							pts.splice(k, 1);
							removed = true;
							changed = true;
							k--;
						}
					}
					if (!removed) break;
				}
				const dedup: Array<{ x: number; y: number }> = [pts[0]];
				for (const q of pts) {
					const l = dedup[dedup.length - 1];
					if (Math.hypot(q.x - l.x, q.y - l.y) > 0.05) dedup.push(q);
				}
				for (let k = 1; k < dedup.length; k++) {
					out.push({ kind: 'line', net: netName, layer: cur.layer, x1: dedup[k - 1].x, y1: dedup[k - 1].y, x2: dedup[k].x, y2: dedup[k].y });
				}
			} else {
				out.push(cur);
			}
			i = j;
		}
		if (!changed) return prims;
		if (renderedLength(out) >= renderedLength(merged) - 0.5) return prims;
		return out;
	},

	/**
	 * 带过孔网的真拉紧（逐段重解）：原走线链按过孔断点切成同层段，
	 * 过孔位置保持不动（不找新槽位——EDA 的过孔本就合法，且槽位搜索
	 * 在密排区必然失败），逐段在「其它网铜皮 + 本网其它段」世界里重解，
	 * 更短且复验通过才采纳，任一段失败保留原段——不整网回退。
	 * 返回 null = 链断裂/分支（调用方落到 MST 全网重解路径）。
	 */
	async solveViaRuns(
		this: PlanningEngine,
		name: string, orig: RenderedPrim[], origVias: PlannedVia[],
	): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null> {
		const split = this.splitIntoRuns(orig, origVias);
		if (!split) return null;
		const { segments, leftover } = split;
		if (!segments.length) return null;
		// 世界 = 其它网铜皮（dynamicObstacles，硬校验）。焊盘两级口径：
		// tier-1 带焊盘墙求完全合规路径（首选）；tier-2 焊盘不入世界 +
		// 「违规数不恶化」门（EDA 画布有存量焊盘违规，硬墙会让违规区
		// 整体不可重解；无墙最短路又会贴焊盘——由计数门兜住下限）
		const obsAt = (ly: number) => this.dynamicObstacles.filter(o =>
			!(o.net && o.net === name) && (o.layer === undefined || o.layer === ly));
		const padWalls = this.padObstacles(this.allPads, name);
		const obsWithPads = (ly: number) => [
			...padWalls, ...this.dynamicObstacles,
		].filter(o => !(o.net && o.net === name) && (o.layer === undefined || o.layer === ly));
		const solveSegment = async (a: { x: number; y: number }, b: { x: number; y: number }, ly: number): Promise<RenderedPrim[] | null> => {
			const run = async (obs: RBObstacle[]): Promise<RenderedPrim[] | null> => {
				const r = await routeConnection(a, b, obs, name,
					[150, 500], 3000, () => this.checkCancelled());
				if (!r.ok || !r.prims.length) return null;
				return r.prims.map(p => ({ ...(p as RenderedPrim), net: name, layer: ly }));
			};
			// tier-1：焊盘是墙（合法区首选，产物零新增焊盘违规）
			const t1 = await run(obsWithPads(ly));
			if (t1) return t1;
			// tier-2：焊盘不入世界，交给不恶化计数门
			return await run(obsAt(ly));
		};
		const temp: RBObstacle[] = [];
		const addTemp = (prims: RenderedPrim[]): string[] => {
			const before = new Set<RBObstacle>(this.dynamicObstacles);
			this.addRenderedToObstacles(prims);
			const added = this.dynamicObstacles.filter(o => !before.has(o));
			temp.push(...added);
			return [...new Set(added.map(o => o.group ?? ''))].filter(g => !!g);
		};
		const removeGroups = (groups: string[]): void => {
			const set = new Set(groups);
			this.dynamicObstacles = this.dynamicObstacles.filter(o => !set.has(o.group ?? ''));
		};
		try {
			// 原始段全部临时入世界：段间互见（重解段不得压本网其它段/分支残段）
			if (leftover.length) addTemp(leftover);
			for (const seg of segments) seg.groups = addTemp(seg.prims);
			const t0 = Date.now();
			for (const seg of segments) {
				if (this.checkCancelled()) break;
				const straight = Math.hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
				const oldLen = renderedLength(seg.prims);
				// 可回收余量不足 25mil（≈0.6mm，视觉可忽略）/ 单网预算耗尽：
				// 跳过重解。⚠ 用绝对余量而不是比例门限——长段上 160mil 的
				// 大绕路只占 12%，比例门限会把它跳过（LCD5 注入绕路实测）
				if (oldLen - straight < 25 || Date.now() - t0 > 10000) { this.runStats.skipped++; continue; }
				this.runStats.tried++;
				const origSegPrims = seg.prims;
				removeGroups(seg.groups);
				const cand: RenderedPrim[] | null = await solveSegment(seg.a, seg.b, seg.layer);
				const __diag = !!(globalThis as any).__RB_TIGHTEN_DIAG__;
				// tier-2（无焊盘墙）的采纳必须「新路径焊盘违规为 0」：计数指标
				// 可能漏检（采样/形状近似），要求 0 才能保证 EDA DRC 不新增。
				// 修复例外：原段已有焊盘违规、候选为 0 → 即使更长也采纳（只修不恶化）。
				const candPad = cand ? this.countPadViolations(cand, name) : 0;
				const origPad = this.countPadViolations(origSegPrims, name);
				const okShorter = !!cand && renderedLength(cand) < oldLen - 0.5 && candPad === 0;
				const okRepair = !!cand && candPad === 0 && origPad > 0;
				if (cand && (okShorter || okRepair) &&
					await validatePrimsAgainst(cand as unknown as RBPrimitive[], obsAt(seg.layer), name)) {
					seg.prims = cand;
					this.runStats.adopted++;
					if (okRepair) this.runStats.repaired = (this.runStats.repaired ?? 0) + 1;
				} else {
					this.runStats.noPath++;
					if (__diag) {
						this.log(`[段诊断] ${name} (${seg.a.x.toFixed(0)},${seg.a.y.toFixed(0)})→(${seg.b.x.toFixed(0)},${seg.b.y.toFixed(0)}) L${seg.layer} 原长${oldLen.toFixed(0)} 直距${straight.toFixed(0)} 新长${cand ? renderedLength(cand).toFixed(0) : '无路'}${cand && !okShorter && !okRepair ? `(不采纳 焊盘${candPad}/原${origPad})` : ''}`, 'info');
					}
				}
				// 本段当前形态（原始或新）回到世界
				seg.groups = addTemp(seg.prims);
			}
			return {
				prims: [...segments.flatMap(s => s.prims), ...leftover],
				vias: origVias.map(v => ({ ...v })),
			};
		} finally {
			// 临时障碍全部摘除：调用方以最终形态重新登记（step 5）
			const tset = new Set<RBObstacle>(temp);
			this.dynamicObstacles = this.dynamicObstacles.filter(o => !tset.has(o));
		}
	},

	/**
	 * 原走线按「节点图」切同层段：节点 = 图元端点聚类（0.8mil）；度≠2 的
	 * 节点与过孔位置为段边界。段 = 两个边界节点之间的图元链。EDA 产物
	 * 常有分支（T 型接续）——分支臂各自成段，独立重解；环（全度 2）进
	 * leftover 原样保留。过孔处强制切段（过孔位置保持不动）。
	 */
	splitIntoRuns(
		this: PlanningEngine,
		prims: RenderedPrim[], vias: PlannedVia[],
	): { segments: Array<{ prims: RenderedPrim[]; a: { x: number; y: number }; b: { x: number; y: number }; layer: number; groups?: string[] }>; leftover: RenderedPrim[] } {
		const startOf = (p: RenderedPrim): { x: number; y: number } => p.kind === 'line'
			? { x: p.x1 ?? 0, y: p.y1 ?? 0 }
			: { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) };
		const endOf = (p: RenderedPrim): { x: number; y: number } => p.kind === 'line'
			? { x: p.x2 ?? 0, y: p.y2 ?? 0 }
			: { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) };
		// 端点聚类（0.8mil 内同节点）
		const eps: Array<{ x: number; y: number }> = [];
		const findNode = (p: { x: number; y: number }): number => {
			for (let i = 0; i < eps.length; i++) {
				if (Math.hypot(eps[i].x - p.x, eps[i].y - p.y) < 0.8) return i;
			}
			eps.push({ x: p.x, y: p.y });
			return eps.length - 1;
		};
		const ends: Array<[number, number]> = prims.map(p =>
			[findNode(startOf(p)), findNode(endOf(p))] as [number, number]);
		// 簇代表点取「被最多图元端点精确共享」的那个（而不是最先遇到的）：T 接点
		// 旁挂一根微图元时，代表点落在真正的接点上，段端点才与各臂一致
		const exactCount = (q: { x: number; y: number }): number => {
			let n = 0;
			for (const p of prims) {
				if (Math.hypot(startOf(p).x - q.x, startOf(p).y - q.y) < 0.01) n++;
				if (Math.hypot(endOf(p).x - q.x, endOf(p).y - q.y) < 0.01) n++;
			}
			return n;
		};
		const bestCount = eps.map(q => exactCount(q));
		prims.forEach((p, i) => {
			for (const [k, q] of [[ends[i][0], startOf(p)], [ends[i][1], endOf(p)]] as Array<[number, { x: number; y: number }]>) {
				const c = exactCount(q);
				if (c > bestCount[k]) { bestCount[k] = c; eps[k] = { x: q.x, y: q.y }; }
			}
		});
		// 本网焊盘/过孔中心若恰是某图元端点，优先作代表点（物理锚点，反复拉紧不漂移）
		const net = prims[0]?.net;
		const anchors = [
			...this.allPads.filter(pd => pd.net === net).map(pd => ({ x: pd.x, y: pd.y })),
			...vias.map(v => ({ x: v.x, y: v.y })),
		];
		eps.forEach((q, k) => {
			for (const c of anchors) {
				if (Math.hypot(c.x - q.x, c.y - q.y) >= 0.8) continue;
				const hit = prims.some((p, i) => (ends[i][0] === k && Math.hypot(startOf(p).x - c.x, startOf(p).y - c.y) < 0.01) ||
					(ends[i][1] === k && Math.hypot(endOf(p).x - c.x, endOf(p).y - c.y) < 0.01));
				if (hit) { eps[k] = { x: c.x, y: c.y }; break; }
			}
		});
		// 微图元（两端落进同一节点簇，如拉紧产物里 <0.8mil 的切线/小弧）：不计度数，
		// 并入「端点与它精确相接、且该端点不被其它图元共享」的那条段——否则成了
		// 自环，节点度数错乱、段边界漂移
		const micro = new Set<number>();
		ends.forEach(([a, b], i) => { if (a === b && renderedLength([prims[i]]) < 2) micro.add(i); });
		const sharedBy = (q: { x: number; y: number }): number => {
			let n = 0;
			prims.forEach((p, j) => {
				if (micro.has(j)) return;
				if (Math.hypot(startOf(p).x - q.x, startOf(p).y - q.y) < 0.05) n++;
				if (Math.hypot(endOf(p).x - q.x, endOf(p).y - q.y) < 0.05) n++;
			});
			return n;
		};
		const deg = new Map<number, number>();
		ends.forEach(([a, b], i) => {
			if (micro.has(i)) return;
			deg.set(a, (deg.get(a) ?? 0) + 1);
			deg.set(b, (deg.get(b) ?? 0) + 1);
		});
		const viaNodes = new Set<number>();
		for (const v of vias) {
			let best = -1, bd = 2;
			for (let i = 0; i < eps.length; i++) {
				const d = Math.hypot(eps[i].x - v.x, eps[i].y - v.y);
				if (d < bd) { bd = d; best = i; }
			}
			if (best >= 0) viaNodes.add(best);
		}
		const isBoundary = (n: number): boolean => (deg.get(n) ?? 0) !== 2 || viaNodes.has(n);
		const usedPrim = new Set<number>();
		// 从 prim i 的 node 端向外延伸（每步经度-2 节点接下一根图元），
		// 返回 [沿途图元, 终止节点]
		const walkOut = (i: number, node: number): { prims: RenderedPrim[]; end: number } => {
			const seq: RenderedPrim[] = [];
			let cur = node;
			let guard = prims.length + 4;
			// 当前链在 cur 处的精确端点
			let curPt = ends[i][0] === node ? startOf(prims[i]) : endOf(prims[i]);
			const absorb = (n: number): void => {
				for (let again = true; again;) {
					again = false;
					if (sharedBy(curPt) > 1) return;
					for (const j of micro) {
						if (usedPrim.has(j) || ends[j][0] !== n) continue;
						const s0 = startOf(prims[j]), e0 = endOf(prims[j]);
						if (Math.hypot(s0.x - curPt.x, s0.y - curPt.y) < 0.05) curPt = e0;
						else if (Math.hypot(e0.x - curPt.x, e0.y - curPt.y) < 0.05) curPt = s0;
						else continue;
						usedPrim.add(j);
						seq.push(prims[j]);
						again = true;
						break;
					}
				}
			};
			absorb(cur);
			while (!isBoundary(cur) && guard-- > 0) {
				let found = -1, next = -1;
				for (let j = 0; j < prims.length; j++) {
					if (usedPrim.has(j) || micro.has(j)) continue;
					const [ja, jb] = ends[j];
					if (ja === cur) { found = j; next = jb; break; }
					if (jb === cur) { found = j; next = ja; break; }
				}
				if (found < 0) break;
				usedPrim.add(found);
				seq.push(prims[found]);
				curPt = ends[found][0] === cur ? endOf(prims[found]) : startOf(prims[found]);
				cur = next;
				absorb(cur);
			}
			return { prims: seq, end: cur };
		};
		const segments: Array<{ prims: RenderedPrim[]; a: { x: number; y: number }; b: { x: number; y: number }; layer: number; groups?: string[] }> = [];
		const leftover: RenderedPrim[] = [];
		// 先走普通图元，微图元在途中被吸收；孤立的微图元最后按原逻辑成段
		const visitOrder = [...prims.keys()].filter(i => !micro.has(i)).concat([...micro]);
		for (const i of visitOrder) {
			if (usedPrim.has(i)) continue;
			usedPrim.add(i);
			const [pa, pb] = ends[i];
			const left = walkOut(i, pa);
			const right = walkOut(i, pb);
			const seq = [...left.prims, prims[i], ...right.prims];
			if (left.end === right.end) {
				// 独立环：也纳入拉紧（a≈b；worker 对 a≈b 跳过重解，只做拉直+圆润）。
				// 之前整环丢进 leftover 原样保留——GND 这类带环的网 52/84 段没动。
				const ln = eps[left.end];
				const loopLayer = seq[0].layer ?? 1;
				segments.push({ prims: orderRunChain(seq, ln.x, ln.y), a: { x: ln.x, y: ln.y }, b: { x: ln.x, y: ln.y }, layer: loopLayer });
				continue;
			}
			const na = eps[left.end], nb = eps[right.end];
			const layer = seq[0].layer;
			const ordered = orderRunChain(seq, na.x, na.y);
			if (ordered.some(q => q.layer !== ordered[0].layer)) {
				// 混层链（经 TH 焊盘换层、无 via 图元）：按层切段分别处理。
				// 之前整条丢 leftover —— P10/NET_45/P1 这类 100% 不拉紧。
				let curLayer = ordered[0].layer ?? 1;
				let grp: RenderedPrim[] = [];
				const flush = (): void => {
					if (!grp.length) return;
					const s = grp[0], e0 = grp[grp.length - 1];
					const sPt = s.kind === 'line'
						? { x: s.x1!, y: s.y1! }
						: { x: s.cx! + s.r! * Math.cos(s.startAngle!), y: s.cy! + s.r! * Math.sin(s.startAngle!) };
					const ePt = e0.kind === 'line'
						? { x: e0.x2!, y: e0.y2! }
						: { x: e0.cx! + e0.r! * Math.cos(e0.startAngle! + e0.sweep!), y: e0.cy! + e0.r! * Math.sin(e0.startAngle! + e0.sweep!) };
					segments.push({ prims: grp, a: sPt, b: ePt, layer: curLayer });
					grp = [];
				};
				// 2026-12-27 实测：同层也可能不连续（P8 经 TH 焊盘跨层链中，同层分支 A
				// 与远端微图元被 sequence 相邻排在一起，层号相同但相距 ~2000mil）。
				// 只按层分组会产出端点横跨整板的假 run → 世界模型出现幻影桥接线。
				// 同层但接不上（>0.8mil）也必须 flush 成独立段。
				for (const q of ordered) {
					const qLayer = q.layer ?? 1;
					if (qLayer !== curLayer) {
						flush();
						curLayer = qLayer;
					} else if (grp.length) {
						const last = grp[grp.length - 1];
						const le = last.kind === 'line'
							? { x: last.x2!, y: last.y2! }
							: { x: last.cx! + last.r! * Math.cos(last.startAngle! + last.sweep!), y: last.cy! + last.r! * Math.sin(last.startAngle! + last.sweep!) };
						const qs = q.kind === 'line'
							? { x: q.x1!, y: q.y1! }
							: { x: q.cx! + q.r! * Math.cos(q.startAngle!), y: q.cy! + q.r! * Math.sin(q.startAngle!) };
						const qe = q.kind === 'line'
							? { x: q.x2!, y: q.y2! }
							: { x: q.cx! + q.r! * Math.cos(q.startAngle! + q.sweep!), y: q.cy! + q.r! * Math.sin(q.startAngle! + q.sweep!) };
						const gap = Math.min(Math.hypot(qs.x - le.x, qs.y - le.y), Math.hypot(qe.x - le.x, qe.y - le.y));
						if (gap > 0.8) flush();
					}
					grp.push(q);
				}
				flush();
				continue;
			}
			segments.push({
				prims: ordered,
				a: { x: na.x, y: na.y },
				b: { x: nb.x, y: nb.y },
				layer: layer ?? 1,
			});
		}
		return { segments, leftover };
	},

	/**
	 * 图元采样点对异网焊盘（含钻孔）的净距违规计数（1.5mil 采样——4mil
	 * 会漏掉细条重叠，实测 +5V 重写后 EDA 报 7 处 d=0 而计数通过）。
	 * 「不恶化」口径的精确度前提；tier-2 采纳要求新路径计数为 0。
	 */
	countPadViolations(this: PlanningEngine, prims: RenderedPrim[], netName: string): number {
		if (!prims.length) return 0;
		const geo = getGeoWasm();
		if (!geo) return 1;   // 无 TS 回退：WASM 不可用时按「有违规」保守处理
		let memo = this.padGeoMemo;
		if (!memo || memo.pads !== this.allPads || memo.len !== this.allPads.length || memo.shapes !== this.padShapes) {
			memo = {
				pads: this.allPads,
				len: this.allPads.length,
				shapes: this.padShapes,
				byPad: new WeakMap<EnginePad, { gi: GeoPadInput; reach: number }>(),
				byNet: new Map<string, Array<{ gi: GeoPadInput; x: number; y: number; reach: number }>>(),
			};
			this.padGeoMemo = memo;
		}
		let padsIn = memo.byNet.get(netName);
		if (!padsIn) {
			padsIn = [];
			for (const pd of this.allPads) {
				if (pd.net === netName) continue;
				let ent = memo.byPad.get(pd);
				if (!ent) {
					const sf = geoPadShapeFields(this.padDistInfo(pd).shape);
					const through = pd.layer === 12 || pd.padType === 'th';
					const layerMask = through ? 3 : pd.layer === 1 ? 1 : pd.layer === 2 ? 2 : 0;
					const gi = geoPadInput(pd, sf, Math.max(pd.holeDiameter ?? 0, 0), layerMask);
					ent = { gi, reach: this.padHalfExtent(pd) };
					memo.byPad.set(pd, ent);
				}
				padsIn.push({ gi: ent.gi, x: pd.x, y: pd.y, reach: ent.reach });
			}
			memo.byNet.set(netName, padsIn);
		}
		if (!padsIn.length) return 0;
		const primsIn = prims.map(p => geoPrimInput(p, p.layer ?? 1));
		// 粗筛：只把与铜皮包围盒可能相交的焊盘送进 WASM。旧实现每次把全部异网
		// 焊盘（~230 个）× 每个 1.5mil 采样点逐点算精确形状距离（inclusive 1.7s）。
		// reach = 焊盘外包半对角线（padHalfExtent，含旋转/长盘/钻孔上界），
		// need = 间距 + 半线宽；包围盒不相交的焊盘不可能违规，结果等价。
		const halfW = this.netW(netName) / 2;
		let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
		for (let i = 0; i < prims.length; i++) {
			const p = prims[i];
			if (p.kind === 'line') {
				const x1 = p.x1 ?? 0, y1 = p.y1 ?? 0, x2 = p.x2 ?? 0, y2 = p.y2 ?? 0;
				if (x1 < minX) minX = x1; if (x1 > maxX) maxX = x1;
				if (x2 < minX) minX = x2; if (x2 > maxX) maxX = x2;
				if (y1 < minY) minY = y1; if (y1 > maxY) maxY = y1;
				if (y2 < minY) minY = y2; if (y2 > maxY) maxY = y2;
			} else {
				const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
				if (cx - r < minX) minX = cx - r; if (cx + r > maxX) maxX = cx + r;
				if (cy - r < minY) minY = cy - r; if (cy + r > maxY) maxY = cy + r;
			}
		}
		const need = this.drc.trackToPadMil + halfW;
		const near: GeoPadInput[] = [];
		if (Number.isFinite(minX)) {
			for (let i = 0; i < padsIn.length; i++) {
				const e = padsIn[i];
				const r = e.reach + need;
				if (e.x + r < minX || e.x - r > maxX || e.y + r < minY || e.y - r > maxY) continue;
				near.push(e.gi);
			}
		} else {
			for (const e of padsIn) near.push(e.gi);
		}
		if (!near.length) return 0;
		// 采样（1.5mil / 0.3rad）+ 精确焊盘形状距离 + 通孔孔到孔检查全部在 WASM（rb_geo_pad_violations）
		const bad = geo.padViolations(primsIn, near, halfW, this.drc.trackToPadMil);
		return bad === null ? 1 : bad;
	},

	async resolveImportedNet(
		this: PlanningEngine,
		name: string, origVias: PlannedVia[],
	): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null> {
		this.resolveFail = '';
		const fail = (why: string): null => { this.resolveFail = why; return null; };
		const orig0 = this.netRendered.get(name);
		// 带过孔网优先逐段重解（过孔不动、段级采纳/保留）；链断裂才落
		// MST 全网重解。段级复验已做，这里只看整网是否缩短。
		if (orig0 && orig0.length && origVias.length) {
			const runs = await this.solveViaRuns(name, orig0, origVias);
			if (runs) {
				if (renderedLength(runs.prims) < renderedLength(orig0) - 0.5) return runs;
				// 逐段重解没缩短：不要就此判「不够短」直接圆角了事 —— 继续走
				// 下面的 MST 整网重解（带过孔的 L 形/135° 折线单段收益小，但
				// 整网按焊盘对重新最短路径可以真正拉直，2026-12-27 用户反馈）。
			}
			// null = 断链/分支 → MST 路径
		}
		const allP = this.allPads.filter(p => p.net === name);
		// 同坐标重复 pad（getAllPrimitivesByNet 枚举重复，case9 P02/P22/$1N50156
		// 实测）：MST 出零长度边，任一边无解即整网 bail 的口径下直接冤死 ——
		// 按 0.5mil 量化去重
		const pads: EnginePad[] = [];
		for (const p of allP) {
			if (!pads.some(q => Math.abs(q.x - p.x) < 0.5 && Math.abs(q.y - p.y) < 0.5)) pads.push(p);
		}
		if (pads.length < 2) return fail('单焊盘');
		const edges = this.computeMST(pads);
		// 该层世界：其它网铜皮（dynamicObstacles）。routeConnection 不自带同网
		// 过滤——这里必须先剔除本网障碍（自家焊盘/旧迹），否则端点落在自家
		// 焊盘中心直接判侵入。焊盘走「违规数不恶化」口径（见 countPadViolations）
		const obsAt = (ly: number) => this.dynamicObstacles.filter(o =>
			!(o.net && o.net === name) && (o.layer === undefined || o.layer === ly));
		const routeEdgeAt = async (a: EnginePad, b: EnginePad, ly: number): Promise<RenderedPrim[] | null> => {
			const obs = obsAt(ly);
			const obsPad = [...this.padObstacles(this.allPads, name).filter(o =>
				o.layer === undefined || o.layer === ly), ...obs];
			const run = async (o: RBObstacle[]): Promise<RenderedPrim[] | null> => {
				const r = await routeConnection(
					{ x: a.x, y: a.y }, { x: b.x, y: b.y }, o, name,
					[150, 500], 3000, () => this.checkCancelled(),
				);
				if (r.ok && r.prims.length) {
					return r.prims.map(p => ({ ...(p as RenderedPrim), net: name, layer: ly }));
				}
				return null;
			};
			// tier-1：焊盘是墙（合法区首选）；tier-2：无焊盘墙（不恶化门兜底）
			const t1 = await run(obsPad);
			if (t1) return t1;
			let prims = await run(obs);
			// 密集焊盘排里邻盘净距圈吞没焊盘中心：从焊盘轮廓边界出线退避
			if (!prims) prims = await this.candidateEdgeRoute(a, b, name, ly, obs);
			// 并排焊盘排（连接器/LED 排，0.5mm 间距）：排中焊盘唯一合法出线是
			// 排法向冲出（主线同款预留；rowInfo 在本入口开头补建）
			const srcRow = this.rowInfo.get(a.id);
			if (!prims && srcRow && srcRow.depth > 0.4) {
				prims = await this.rowEscapeRoute(a, b, srcRow, name, ly);
			}
			const dstRow = this.rowInfo.get(b.id);
			if (!prims && dstRow && dstRow.depth > 0.4) {
				prims = await this.rowEscapeRoute(b, a, dstRow, name, ly, true);
			}
			return prims;
		};
		const solveEdge = async (a: EnginePad, b: EnginePad): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null> => {
			const layer = getRoutingLayer(a, b);
			const __diag = !!(globalThis as any).__RB_TIGHTEN_DIAG__;
			const stages: string[] = [];
			// 跨层对：一端只能顶层接入、另一端只能底层接入（getRoutingLayer
			// 恒返 1），任何同层直连在几何上都不存在。含通孔的对不在此列
			//——通孔可从顶层接入，先试同层，过孔链只作退避
			const crossLayer = bottomCapable(a) !== bottomCapable(b) && layer === 1 &&
				a.layer !== 12 && b.layer !== 12;
			let prims: RenderedPrim[] | null = null;
			let vias: PlannedVia[] = [];
			if (!crossLayer) {
				prims = await routeEdgeAt(a, b, layer);
				stages.push(`vis${layer}:${prims ? 'OK' : 'x'}`);
				// 同层堵死且两端都能底层接入 → 底层重试（TH/底层盘无需过孔）
				if (!prims && layer === 1 && this.hasBottomLayer &&
					bottomCapable(a) && bottomCapable(b)) {
					prims = await routeEdgeAt(a, b, 2);
					stages.push(`vis2:${prims ? 'OK' : 'x'}`);
				}
			} else {
				stages.push('cross');
			}
			// 可视图全败 → 网格兜底（焊盘内部多点起步，主管线同款；自带双层与过孔）
			if (!prims) {
				let g: { prims: RenderedPrim[]; vias: PlannedVia[] } | null | string = null;
				try { g = await this.gridFallbackEdge(a, b, name); } catch (e) { g = 'THROW:' + String((e as Error)?.message ?? e).slice(0, 90); }
				if (g && typeof g !== 'string' && g.prims.length) { prims = g.prims; vias = g.vias; }
				stages.push(`grid:${typeof g === 'string' ? g : g ? (g.prims.length ? 'OK' : 'x') : 'null'}`);
			}
			// 仍无路 → 过孔换层链。viaEdgeCandidate 用完整世界（静态+焊盘+
			// 其它网铜皮）并自带落点净距校验；拉紧场景世界固定，绝不撕其它网。
			if (!prims && this.hasBottomLayer) {
				let vc: { prims: RenderedPrim[]; vias: PlannedVia[]; length: number } | null | string = null;
				try { vc = await this.viaEdgeCandidate(a, b, name); } catch (e) { vc = 'THROW:' + String(e).slice(0, 60); }
				if (vc && typeof vc !== 'string') { prims = vc.prims; vias = vc.vias; }
				stages.push(`via:${typeof vc === 'string' ? vc : vc ? 'OK' : 'x'}`);
			}
			if (!prims && __diag) {
				// 诊断：走廊两侧 25mil 内的异网障碍按类别计数 + 端点邻域障碍数
				const near = obsAt(layer).filter(o => !o.soft &&
					pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < o.r + 25);
				const byKind = new Map<string, number>();
				for (const o of near) {
					const k = o.group?.startsWith('pad:') ? 'pad'
						: o.group?.startsWith('via:') ? 'via'
						: o.group?.startsWith('fill') ? 'fill'
						: o.group?.startsWith('region') ? 'region'
						: o.group === 'board' ? 'board' : 'trk';
					byKind.set(k, (byKind.get(k) ?? 0) + 1);
				}
				const epNear = (px: number, py: number) =>
					obsAt(layer).filter(o => !o.soft && Math.hypot(o.x - px, o.y - py) < o.r + 20).length;
				this.log(`[拉紧诊断] ${name} (${a.x.toFixed(0)},${a.y.toFixed(0)})L${a.layer}→(${b.x.toFixed(0)},${b.y.toFixed(0)})L${b.layer} L${layer} ${stages.join(' ')} 端点邻域 ${epNear(a.x, a.y)}/${epNear(b.x, b.y)} 走廊: ${[...byKind.entries()].map(([k, n]) => `${k}=${n}`).join(' ') || '无'}`, 'info');
			}
			return prims ? { prims, vias } : null;
		};
		const out: RenderedPrim[] = [];
		const outVias: PlannedVia[] = [];
		const savedVias = this.plannedVias;
		this.plannedVias = savedVias.filter(v => v.net !== name);
		try {
			for (const [ia, ib] of edges) {
				if (this.checkCancelled()) return fail('取消');
				const pa = pads[ia], pb = pads[ib];
				if (Math.hypot(pa.x - pb.x, pa.y - pb.y) < 1) continue;   // 重合 pad 退化边
				const solved = await solveEdge(pa, pb);
				if (!solved) return fail('边无解');   // 任一边解不出 → 整网回退隔点拉直
				const prims = solved.prims;
				const vias = solved.vias;
				if (prims.some(p => p.layer === undefined)) return fail('无层图元');   // 无层图元防御
				out.push(...prims);
				outVias.push(...vias);
				this.plannedVias.push(...vias);   // 跨边互见（同网 hole-to-hole）
			}
			const orig = this.netRendered.get(name);
			if (!orig || !orig.length) return fail('无原图元');
			// 采纳门槛计入过孔代价：铜皮缩短必须覆盖过孔数增量（+1 孔 ≈ 150mil），
			// 既不白加过孔，也允许「多绕铜皮换掉无谓扇出孔」的解
			const viaCost = Math.max(150, this.netW(name) * 22);
			if (renderedLength(out) + outVias.length * viaCost >=
				renderedLength(orig) + origVias.length * viaCost - 0.5) {
				return fail(`不够短(${(renderedLength(orig) - renderedLength(out)).toFixed(0)}mil,孔${outVias.length}/${origVias.length})`);
			}
			// 全量复验：走线逐层 + 过孔净距（两层 + 精确口径）。防「重解路径
			// 合法地压上异网铜皮」——采纳门槛与主管线一致。焊盘走「违规数
			// 不恶化」口径（存量违规区允许不恶化的重解）
			for (const ly of this.hasBottomLayer ? [1, 2] : [1]) {
				const pr = out.filter(p => p.layer === ly);
				if (!pr.length) continue;
				if (!await validatePrimsAgainst(pr as unknown as RBPrimitive[], obsAt(ly), name)) return fail(`复验拒L${ly}`);
			}
			// 焊盘口径与逐段路径一致：新网焊盘违规必须为 0（计数指标可能
			// 漏检，只有 0 才能保证 EDA DRC 不新增；干净区的重解本就该零违规）
			if (this.countPadViolations(out, name) > 0) {
				return fail(`焊盘违规${this.countPadViolations(out, name)}`);
			}
			for (const v of outVias) {
				if (!this.viaObstacleClear(v.x, v.y, obsAt(1), v.dia / 2, name) ||
					!this.viaObstacleClear(v.x, v.y, obsAt(2), v.dia / 2, name)) return fail('过孔净距');
			}
			return { prims: out, vias: outVias };
		} finally {
			this.plannedVias = savedVias;
		}
	},

};

export function installTightenMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
