/**
 * tighten-core - 「拉紧已有布线」的纯几何内核（不依赖 eda.* / PlanningEngine）
 *
 * 三块：
 *  A. 精确世界：外网铜皮（焊盘真实形状/钻孔/过孔/走线（各自线宽）/静态障碍）建成
 *     「有符号距离函数 + 包围盒 + 包络圆」条目，均匀网格索引。候选图元的校验按
 *     中心线对条目的距离场做球面步进（sphere tracing），线/弧对圆盘/胶囊走闭式解，
 *     与圆弧半径、角度采样无关，误差 ≤ 0.002mil；按「条目组」报告最小间距，
 *     支持「既有违规不恶化」口径。
 *  B. 同伦保持的橡皮筋拉紧：把待拉紧链在固定点（端点/穿过的本网焊盘/T 接点）
 *     处切段，每段压平成折线，在「膨胀障碍边界采样点」上做三角形松弛：
 *     顶点 K 的三角形 AKB 内无障碍点 → 删 K；否则用 {A,B}∪三角内点 的 K 侧凸包
 *     链替换 K。只扫过不含障碍点的区域 → 同伦不变（不会跳过外网焊盘/走线）。
 *     收敛后的拐点映射回其来源包络圆 + 绕行方向，按精确切线 + 圆弧渲染。
 *  C. 圆角：剩余线-线 / 线-弧拐角（含偏心穿过焊盘处，切点须留在铜皮内）按「能过
 *     校验 A 的最大切线圆弧」倒角，切掉的角区不得含外网条目（否则同伦改变）。
 *     端点、T 接点、正穿焊盘中心的途经点不倒角（验收口径允许这些固定点上的尖角）。
 *
 * 单位 mil；弧 startAngle/sweep 为弧度，正 sweep = 数学正方向（x 右 y 上）逆时针。
 */

import type { RenderedPrim, EnginePad, PadShape, PlannedVia } from './planning-engine';
import type { RBObstacle } from './rubberband-engine';
import { DRCRules, maxTraceWidth } from './drc-rules';
import {
	pointSegDist, segSegDist, polygonToRect, slotCoverHalfExtents,
	pointInPolygonPx, capsuleToCircles,
} from './rubberband-engine';

// ─────────────────────────────────────────────
// 常量
// ─────────────────────────────────────────────

const TAU = Math.PI * 2;
/**
 * 回写误差预算（mil）：回写器写出的每个图元相对求解器图元最多偏 0.1mil
 * （弧端点吸附 0.1mil 网格、扫角取 0.1° 整倍数、短隔离弧，见 tighten-writeback.ts 头注 E）。
 */
export const WRITER_ERR = 0.1;
/**
 * 校验底线：新采纳的几何离障碍至少 规则 + MIN_MARGIN（原几何本来就更近者例外，见 validatePrims）。
 * = 回写误差 0.1 + EDA 自身算术/取整余量 0.05。0.05 的依据（真机 run-fix1，旧口径渲染余量 0.05、校验底线规则−0.008）：
 * EDA DRC 实测 Track–Pad/Via 间距 5.915…5.946mil（规则 5.9843），即比求解器的位置偏 0.058…0.119mil（≥ 0.1 的那部分
 * 约 0.02 来自 EDA 自身口径）；0.15 − CHECK_TOL(0.008) = 0.142 ≥ 0.119 并留 0.02 余量。
 */
export const MIN_MARGIN = WRITER_ERR + 0.05;
/**
 * 渲染外扩余量：拉紧结果离障碍比规则多留的量。比校验底线再多 0.05，
 * 这 0.05 就是圆角/拟合允许「切进」的余量（与旧口径 0.05 一致），所以圆角容量不变。
 */
export const RENDER_MARGIN = MIN_MARGIN + 0.05;
/**
 * 步进器精度：primShapeMin 在「cap 以下」返回的最小值 m 满足 真值 ≤ m ≤ 真值 + TRACE_TAU。
 * 证明：步长 = v_k − m_k + 2·TRACE_TAU（v_k 当前采样值，m_k 已采样最小值）。距离函数沿弧长 1-Lipschitz，
 * 区间 [s_k, s_k+step] 内 f(t) ≥ max(v_k − (t−s_k), v_{k+1} − (s_k+step−t))，区间最小值 ≥ (v_k + v_{k+1} − step)/2
 * = (v_{k+1} + m_k)/2 − TRACE_TAU ≥ min(v_{k+1}, m_k) − TRACE_TAU。
 * （只用单侧 Lipschitz 会得到 2·TRACE_TAU；两侧夹逼后误差上界是 1·TRACE_TAU，因此 validatePrims 只减一个。）
 */
const TRACE_TAU = 0.002;
/** 校验容差：允许比「规则/既有间距」近这么多（验收口径 0.01，留 0.002 余量） */
const CHECK_TOL = 0.008;
/** 拓扑点相对起始路径的内缩量（起始路径必须严格在拓扑点围成的区域之外） */
/** 起始路径压平的弦高（拓扑内缩量必须大于它） */
/** 拓扑点采样弦高 */
/** 尖角口径（验收标准 1） */
export const SHARP_DEG = 30;
/** 非切向接缝口径 */
const KINK_RAD = (2 * Math.PI) / 180;

// ─────────────────────────────────────────────
// 基础几何
// ─────────────────────────────────────────────

export interface Pt { x: number; y: number }
export interface BBox { x0: number; y0: number; x1: number; y1: number }

const hyp = Math.hypot;
function mod2pi(a: number): number {
	const r = a % TAU;
	return r < 0 ? r + TAU : r;
}
function cross(ax: number, ay: number, bx: number, by: number): number { return ax * by - ay * bx; }
function orient(a: Pt, b: Pt, c: Pt): number { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }

export function primStart(p: RenderedPrim): Pt {
	if (p.kind === 'line') return { x: p.x1 ?? 0, y: p.y1 ?? 0 };
	return { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) };
}
export function primEnd(p: RenderedPrim): Pt {
	if (p.kind === 'line') return { x: p.x2 ?? 0, y: p.y2 ?? 0 };
	const a = (p.startAngle ?? 0) + (p.sweep ?? 0);
	return { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(a), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(a) };
}
export function primLen(p: RenderedPrim): number {
	if (p.kind === 'line') return hyp((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0));
	return Math.abs(p.sweep ?? 0) * (p.r ?? 0);
}
export function chainLength(prims: RenderedPrim[]): number {
	let s = 0;
	for (const p of prims) s += primLen(p);
	return s;
}
/** 起点处的单位行进方向 */
export function primDirStart(p: RenderedPrim): Pt {
	if (p.kind === 'line') {
		const dx = (p.x2 ?? 0) - (p.x1 ?? 0), dy = (p.y2 ?? 0) - (p.y1 ?? 0);
		const l = hyp(dx, dy) || 1;
		return { x: dx / l, y: dy / l };
	}
	const a = p.startAngle ?? 0;
	return (p.sweep ?? 0) >= 0 ? { x: -Math.sin(a), y: Math.cos(a) } : { x: Math.sin(a), y: -Math.cos(a) };
}
/** 终点处的单位行进方向 */
export function primDirEnd(p: RenderedPrim): Pt {
	if (p.kind === 'line') return primDirStart(p);
	const a = (p.startAngle ?? 0) + (p.sweep ?? 0);
	return (p.sweep ?? 0) >= 0 ? { x: -Math.sin(a), y: Math.cos(a) } : { x: Math.sin(a), y: -Math.cos(a) };
}
/** 沿图元弧长 s 处的点 */
function primAt(p: RenderedPrim, s: number): Pt {
	if (p.kind === 'line') {
		const L = primLen(p);
		const t = L > 1e-12 ? s / L : 0;
		return { x: (p.x1 ?? 0) + ((p.x2 ?? 0) - (p.x1 ?? 0)) * t, y: (p.y1 ?? 0) + ((p.y2 ?? 0) - (p.y1 ?? 0)) * t };
	}
	const r = p.r ?? 0;
	const a = (p.startAngle ?? 0) + (r > 1e-12 ? Math.sign(p.sweep ?? 0) * s / r : 0);
	return { x: (p.cx ?? 0) + r * Math.cos(a), y: (p.cy ?? 0) + r * Math.sin(a) };
}
export function reversePrim(p: RenderedPrim): RenderedPrim {
	if (p.kind === 'line') return { ...p, x1: p.x2, y1: p.y2, x2: p.x1, y2: p.y1 };
	return { ...p, startAngle: (p.startAngle ?? 0) + (p.sweep ?? 0), sweep: -(p.sweep ?? 0) };
}
/** 图元在弧长 s 处切成两段 */
function splitPrim(p: RenderedPrim, s: number): [RenderedPrim, RenderedPrim] {
	const m = primAt(p, s);
	if (p.kind === 'line') {
		return [{ ...p, x2: m.x, y2: m.y }, { ...p, x1: m.x, y1: m.y }];
	}
	const r = p.r ?? 1;
	const ds = Math.sign(p.sweep ?? 0) * s / r;
	return [{ ...p, sweep: ds }, { ...p, startAngle: (p.startAngle ?? 0) + ds, sweep: (p.sweep ?? 0) - ds }];
}
function lineP(net: string, layer: number, a: Pt, b: Pt): RenderedPrim {
	return { kind: 'line', net, layer, x1: a.x, y1: a.y, x2: b.x, y2: b.y };
}

/** 点到圆弧（中心线）距离 */
function pointArcDist(x: number, y: number, cx: number, cy: number, r: number, a0: number, sw: number): number {
	const ang = Math.atan2(y - cy, x - cx);
	const d = sw >= 0 ? mod2pi(ang - a0) : mod2pi(a0 - ang);
	if (d <= Math.abs(sw)) return Math.abs(hyp(x - cx, y - cy) - r);
	const a1 = a0 + sw;
	return Math.min(
		hyp(x - cx - r * Math.cos(a0), y - cy - r * Math.sin(a0)),
		hyp(x - cx - r * Math.cos(a1), y - cy - r * Math.sin(a1)),
	);
}
/** 点到图元中心线距离 + 最近点弧长参数 */
export function primProject(p: RenderedPrim, x: number, y: number): { d: number; s: number } {
	if (p.kind === 'line') {
		const x1 = p.x1 ?? 0, y1 = p.y1 ?? 0, dx = (p.x2 ?? 0) - x1, dy = (p.y2 ?? 0) - y1;
		const L2 = dx * dx + dy * dy;
		let t = L2 > 1e-18 ? ((x - x1) * dx + (y - y1) * dy) / L2 : 0;
		t = Math.max(0, Math.min(1, t));
		return { d: hyp(x - x1 - dx * t, y - y1 - dy * t), s: t * Math.sqrt(L2) };
	}
	const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0, a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
	const ang = Math.atan2(y - cy, x - cx);
	const d = sw >= 0 ? mod2pi(ang - a0) : mod2pi(a0 - ang);
	if (d <= Math.abs(sw)) return { d: Math.abs(hyp(x - cx, y - cy) - r), s: d * r };
	const ps = primStart(p), pe = primEnd(p);
	const ds = hyp(x - ps.x, y - ps.y), de = hyp(x - pe.x, y - pe.y);
	return ds <= de ? { d: ds, s: 0 } : { d: de, s: primLen(p) };
}
function rectDist(lx: number, ly: number, hx: number, hy: number): number {
	const qx = Math.abs(lx) - hx, qy = Math.abs(ly) - hy;
	if (qx <= 0 && qy <= 0) return Math.max(qx, qy);
	return hyp(Math.max(qx, 0), Math.max(qy, 0));
}

export function primBBox(p: RenderedPrim): BBox {
	if (p.kind === 'line') {
		return {
			x0: Math.min(p.x1 ?? 0, p.x2 ?? 0), y0: Math.min(p.y1 ?? 0, p.y2 ?? 0),
			x1: Math.max(p.x1 ?? 0, p.x2 ?? 0), y1: Math.max(p.y1 ?? 0, p.y2 ?? 0),
		};
	}
	return arcBBox(p.cx ?? 0, p.cy ?? 0, p.r ?? 0, p.startAngle ?? 0, p.sweep ?? 0);
}
function arcBBox(cx: number, cy: number, r: number, a0: number, sw: number): BBox {
	const s = { x: cx + r * Math.cos(a0), y: cy + r * Math.sin(a0) };
	const e = { x: cx + r * Math.cos(a0 + sw), y: cy + r * Math.sin(a0 + sw) };
	const b: BBox = { x0: Math.min(s.x, e.x), y0: Math.min(s.y, e.y), x1: Math.max(s.x, e.x), y1: Math.max(s.y, e.y) };
	for (let k = 0; k < 4; k++) {
		const ang = (k * Math.PI) / 2;
		const d = sw >= 0 ? mod2pi(ang - a0) : mod2pi(a0 - ang);
		if (d <= Math.abs(sw)) {
			const x = cx + r * Math.cos(ang), y = cy + r * Math.sin(ang);
			b.x0 = Math.min(b.x0, x); b.x1 = Math.max(b.x1, x);
			b.y0 = Math.min(b.y0, y); b.y1 = Math.max(b.y1, y);
		}
	}
	return b;
}
function bboxUnion(a: BBox, b: BBox): BBox {
	return { x0: Math.min(a.x0, b.x0), y0: Math.min(a.y0, b.y0), x1: Math.max(a.x1, b.x1), y1: Math.max(a.y1, b.y1) };
}
function bboxGrow(a: BBox, g: number): BBox { return { x0: a.x0 - g, y0: a.y0 - g, x1: a.x1 + g, y1: a.y1 + g }; }
function bboxGap(a: BBox, b: BBox): number {
	const dx = Math.max(0, a.x0 - b.x1, b.x0 - a.x1);
	const dy = Math.max(0, a.y0 - b.y1, b.y0 - a.y1);
	return hyp(dx, dy);
}
export function chainBBox(prims: RenderedPrim[]): BBox {
	let b: BBox | null = null;
	for (const p of prims) b = b ? bboxUnion(b, primBBox(p)) : primBBox(p);
	return b ?? { x0: 0, y0: 0, x1: 0, y1: 0 };
}

// ─────────────────────────────────────────────
// A. 精确世界
// ─────────────────────────────────────────────

/**
 * 铜皮形状（rho = 铜皮半宽；静态障碍以「骨架 + 预膨胀半径」表示，rho = 0）。
 * dist() 为点到铜皮的有符号距离（内部为负）。
 */
export type Shape =
	| { t: 'disc'; x: number; y: number; rho: number }
	| { t: 'seg'; x1: number; y1: number; x2: number; y2: number; rho: number }
	| { t: 'arc'; cx: number; cy: number; r: number; a0: number; sw: number; rho: number }
	| { t: 'box'; x: number; y: number; hx: number; hy: number; c: number; s: number }
	| { t: 'poly'; pts: Pt[] };

export function shapeDist(sh: Shape, x: number, y: number): number {
	switch (sh.t) {
		case 'disc': return hyp(x - sh.x, y - sh.y) - sh.rho;
		case 'seg': return pointSegDist(x, y, sh.x1, sh.y1, sh.x2, sh.y2) - sh.rho;
		case 'arc': return pointArcDist(x, y, sh.cx, sh.cy, sh.r, sh.a0, sh.sw) - sh.rho;
		case 'box': {
			const dx = x - sh.x, dy = y - sh.y;
			return rectDist(dx * sh.c + dy * sh.s, -dx * sh.s + dy * sh.c, sh.hx, sh.hy);
		}
		case 'poly': {
			let d = Infinity;
			const n = sh.pts.length;
			for (let i = 0; i < n; i++) {
				const a = sh.pts[i], b = sh.pts[(i + 1) % n];
				d = Math.min(d, pointSegDist(x, y, a.x, a.y, b.x, b.y));
			}
			return pointInPolygonPx(x, y, sh.pts) ? -d : d;
		}
	}
}
export function shapeBBox(sh: Shape): BBox {
	switch (sh.t) {
		case 'disc': return { x0: sh.x - sh.rho, y0: sh.y - sh.rho, x1: sh.x + sh.rho, y1: sh.y + sh.rho };
		case 'seg': return bboxGrow({ x0: Math.min(sh.x1, sh.x2), y0: Math.min(sh.y1, sh.y2), x1: Math.max(sh.x1, sh.x2), y1: Math.max(sh.y1, sh.y2) }, sh.rho);
		case 'arc': return bboxGrow(arcBBox(sh.cx, sh.cy, sh.r, sh.a0, sh.sw), sh.rho);
		case 'box': {
			const ex = Math.abs(sh.hx * sh.c) + Math.abs(sh.hy * sh.s);
			const ey = Math.abs(sh.hx * sh.s) + Math.abs(sh.hy * sh.c);
			return { x0: sh.x - ex, y0: sh.y - ey, x1: sh.x + ex, y1: sh.y + ey };
		}
		case 'poly': {
			const b: BBox = { x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity };
			for (const p of sh.pts) { b.x0 = Math.min(b.x0, p.x); b.y0 = Math.min(b.y0, p.y); b.x1 = Math.max(b.x1, p.x); b.y1 = Math.max(b.y1, p.y); }
			return b;
		}
	}
}
/**
 * 形状上的一组探测点（判断「条目是否（部分）落在切角区内」用）：骨架/轮廓的特征点
 * （圆心、线段端点+中点、弧端点+中点、矩形四角+中心、多边形顶点），铜半宽 rho>0 时再加四向极值点。
 */
function shapeProbePts(sh: Shape): Pt[] {
	const out: Pt[] = [];
	const withRho = (c: Pt, rho: number): void => {
		out.push(c);
		if (rho > 0) {
			out.push({ x: c.x + rho, y: c.y }, { x: c.x - rho, y: c.y }, { x: c.x, y: c.y + rho }, { x: c.x, y: c.y - rho });
		}
	};
	switch (sh.t) {
		case 'disc': withRho({ x: sh.x, y: sh.y }, sh.rho); break;
		case 'seg':
			withRho({ x: sh.x1, y: sh.y1 }, sh.rho);
			withRho({ x: sh.x2, y: sh.y2 }, sh.rho);
			withRho({ x: (sh.x1 + sh.x2) / 2, y: (sh.y1 + sh.y2) / 2 }, sh.rho);
			break;
		case 'arc': {
			for (const f of [0, 0.25, 0.5, 0.75, 1]) {
				const a = sh.a0 + sh.sw * f;
				withRho({ x: sh.cx + sh.r * Math.cos(a), y: sh.cy + sh.r * Math.sin(a) }, sh.rho);
			}
			break;
		}
		case 'box': {
			out.push({ x: sh.x, y: sh.y });
			for (const [sx, sy] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) {
				const lx = sx * sh.hx, ly = sy * sh.hy;
				out.push({ x: sh.x + lx * sh.c - ly * sh.s, y: sh.y + lx * sh.s + ly * sh.c });
			}
			break;
		}
		case 'poly':
			for (const p of sh.pts) out.push(p);
			break;
	}
	return out;
}
/** 形状中心（固定点投影参考） */
export function shapeCenter(sh: Shape): Pt {
	switch (sh.t) {
		case 'disc': case 'box': return { x: sh.x, y: sh.y };
		case 'seg': return { x: (sh.x1 + sh.x2) / 2, y: (sh.y1 + sh.y2) / 2 };
		case 'arc': return { x: sh.cx + sh.r * Math.cos(sh.a0 + sh.sw / 2), y: sh.cy + sh.r * Math.sin(sh.a0 + sh.sw / 2) };
		case 'poly': return sh.pts[0];
	}
}

/** 世界条目：中心线到 shape 的距离必须 ≥ R0 + w/2（w = 被校验走线的实际线宽） */
export interface WorldItem {
	id: number;
	/** 条目组：同一物理对象（一条 run 的全部图元 / 一个焊盘）共享，最小间距按组报告 */
	group: string;
	net?: string;
	layer?: number;
	kind: 'track' | 'pad' | 'via' | 'hole' | 'static';
	R0: number;
	shape: Shape;
	bbox: BBox;
}

/** 均匀网格空间索引 */
export class TightenWorld {
	items: Array<WorldItem | undefined> = [];
	maxR0 = 0;
	private cells = new Map<number, number[]>();
	private big: number[] = [];
	private mark: number[] = [];
	private stamp = 1;
	private readonly cell = 40;
	private readonly groups = new Map<string, Set<number>>();

	private key(ix: number, iy: number): number { return ix * 1000003 + iy; }
	private range(b: BBox): [number, number, number, number] {
		const c = this.cell;
		return [Math.floor(b.x0 / c), Math.floor(b.y0 / c), Math.floor(b.x1 / c), Math.floor(b.y1 / c)];
	}

	add(it: Omit<WorldItem, 'id' | 'bbox'> & { bbox?: BBox }): WorldItem {
		const bbox = it.bbox ?? shapeBBox(it.shape);
		if (![bbox.x0, bbox.y0, bbox.x1, bbox.y1, it.R0].every(Number.isFinite)) {
			throw new Error('tighten world: non-finite item');
		}
		const item: WorldItem = { ...it, bbox, id: this.items.length };
		this.items.push(item);
		this.mark.push(0);
		this.maxR0 = Math.max(this.maxR0, item.R0);
		const [ix0, iy0, ix1, iy1] = this.range(bbox);
		if ((ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 4000) {
			this.big.push(item.id);
		} else {
			for (let ix = ix0; ix <= ix1; ix++) {
				for (let iy = iy0; iy <= iy1; iy++) {
					const k = this.key(ix, iy);
					const arr = this.cells.get(k);
					if (arr) arr.push(item.id); else this.cells.set(k, [item.id]);
				}
			}
		}
		let g = this.groups.get(item.group);
		if (!g) { g = new Set(); this.groups.set(item.group, g); }
		g.add(item.id);
		return item;
	}

	remove(id: number): void {
		const it = this.items[id];
		if (!it) return;
		this.items[id] = undefined;
		this.groups.get(it.group)?.delete(id);
		const [ix0, iy0, ix1, iy1] = this.range(it.bbox);
		if ((ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 4000) {
			this.big = this.big.filter(q => q !== id);
			return;
		}
		for (let ix = ix0; ix <= ix1; ix++) {
			for (let iy = iy0; iy <= iy1; iy++) {
				const k = this.key(ix, iy);
				const arr = this.cells.get(k);
				if (!arr) continue;
				const j = arr.indexOf(id);
				if (j >= 0) arr.splice(j, 1);
			}
		}
	}

	removeGroup(group: string): void {
		const g = this.groups.get(group);
		if (!g) return;
		for (const id of [...g]) this.remove(id);
	}

	groupItems(group: string): WorldItem[] {
		const g = this.groups.get(group);
		if (!g) return [];
		const out: WorldItem[] = [];
		for (const id of g) { const it = this.items[id]; if (it) out.push(it); }
		return out;
	}

	groupItemsByNet(net: string): WorldItem[] {
		const out: WorldItem[] = [];
		for (const it of this.items) if (it && it.net === net) out.push(it);
		return out;
	}

	/** 包围盒相交的条目（去重） */
	query(b: BBox, cb: (it: WorldItem) => void): void {
		const st = ++this.stamp;
		const [ix0, iy0, ix1, iy1] = this.range(b);
		const visit = (id: number) => {
			if (this.mark[id] === st) return;
			this.mark[id] = st;
			const it = this.items[id];
			if (!it) return;
			if (it.bbox.x0 > b.x1 || it.bbox.x1 < b.x0 || it.bbox.y0 > b.y1 || it.bbox.y1 < b.y0) return;
			cb(it);
		};
		if ((ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 20000) {
			for (const it of this.items) if (it) visit(it.id);
			return;
		}
		for (let ix = ix0; ix <= ix1; ix++) {
			for (let iy = iy0; iy <= iy1; iy++) {
				const arr = this.cells.get(this.key(ix, iy));
				if (arr) for (const id of arr) visit(id);
			}
		}
		for (const id of this.big) visit(id);
	}
}

/**
 * 线段到矩形的最小有符号距离：到凸集的有符号距离是凸函数，沿线段做三分搜索即得真最小值
 * （比球面步进快得多：贴着/逼近矩形的长线段用步进器要走 L/0.004 步）。返回值是某个采样点的函数值，不会低于真值。
 */
function lineBoxMin(p: RenderedPrim, sh: Extract<Shape, { t: 'box' }>): number {
	const x1 = p.x1 ?? 0, y1 = p.y1 ?? 0, dx = (p.x2 ?? 0) - x1, dy = (p.y2 ?? 0) - y1;
	const f = (t: number): number => shapeDist(sh, x1 + dx * t, y1 + dy * t);
	let lo = 0, hi = 1;
	let best = Math.min(f(0), f(1));
	for (let i = 0; i < 70; i++) {
		const a = lo + (hi - lo) / 3, b = hi - (hi - lo) / 3;
		const fa = f(a), fb = f(b);
		if (fa < best) best = fa;
		if (fb < best) best = fb;
		if (fa < fb) hi = b; else lo = a;
	}
	return best;
}

/**
 * 图元中心线到形状的最小有符号距离（内部为负）。
 *
 * cap = 精度阈值：中心线上距离函数 ≥ cap 的部分只被大步跨过（球面步进，距离函数 1-Lipschitz）。
 *  - 真最小值 < cap：返回 m，真值 ∈ [m − TRACE_TAU, m]（线/弧对圆盘/胶囊走闭式解，精确）；
 *  - 真最小值 ≥ cap：返回值 ≥ cap（具体值不精确，只保证「不低于 cap」）。
 * 因此：
 *  - cap = +Infinity → 全精度，求真最小值（chainShapeMin 等「求值」场合必须这么用）；
 *  - 只想判断「是否低于阈值 T」时传 T（越小越快）；
 *  - 绝不能传很小的负数（如 −1e9）：步长 v − cap 会变成 v + 1e9，一步跳到末端，只采样了两个端点。
 * 迭代守卫（2,000,000 步）耗尽时返回保守下界 min(m, v_last − 剩余弧长)，不会高估。
 */
export function primShapeMin(p: RenderedPrim, sh: Shape, cap: number): number {
	if (p.kind === 'line') {
		if (sh.t === 'disc') return pointSegDist(sh.x, sh.y, p.x1 ?? 0, p.y1 ?? 0, p.x2 ?? 0, p.y2 ?? 0) - sh.rho;
		if (sh.t === 'seg') return segSegDist(p.x1 ?? 0, p.y1 ?? 0, p.x2 ?? 0, p.y2 ?? 0, sh.x1, sh.y1, sh.x2, sh.y2) - sh.rho;
		if (sh.t === 'box') return lineBoxMin(p, sh);
	} else if (sh.t === 'disc') {
		return pointArcDist(sh.x, sh.y, p.cx ?? 0, p.cy ?? 0, p.r ?? 0, p.startAngle ?? 0, p.sweep ?? 0) - sh.rho;
	}
	const L = primLen(p);
	let s = 0, m = Infinity, v = Infinity;
	for (let guard = 0; guard < 2_000_000; guard++) {
		const q = primAt(p, s);
		v = shapeDist(sh, q.x, q.y);
		if (v < m) m = v;
		if (s >= L) return m;
		const step = Math.max(v - cap, v - m + 2 * TRACE_TAU);
		s = Math.min(L, s + step);
	}
	// 守卫耗尽：[s, L] 还没扫过，1-Lipschitz 给出该段下界 v_last − (L − s_last)
	return Math.min(m, v - (L - s));
}

// ─── 条目构建 ───

/** EDA ELLIPSE 单位归一化（与 rubberband-engine.normalizeEllipseUnits 同口径） */
function normalizeEllipse(shape: any[]): any[] {
	if (!Array.isArray(shape) || String(shape[0] ?? '').toUpperCase() !== 'ELLIPSE') return shape;
	const a = shape[1], b = shape[2];
	if (!(a > 0) || !(b > 0)) return shape;
	// 混合单位容差覆盖第一维 0.1mm 量化误差（[1.3,50] 实测，见 rubberband-engine.ts）
	const mm = a * 39.3701;
	if (Math.abs(mm - b) <= Math.max(2.5, b * 0.02)) return ['ELLIPSE', Math.max(b, mm), Math.max(b, mm)];
	if (Math.abs(a - b) <= 0.01 && a < 1) return ['ELLIPSE', a * 39.3701, b * 39.3701];
	return shape;
}

/**
 * 焊盘铜皮 → Shape（与 padShapeDistance 同一套解析；ROUNDRECT 按 RECT 处理——
 * 圆角半径未知，按直角算铜皮只会更保守；非等轴 ELLIPSE 用外包胶囊）。
 */
export function padToShape(pad: EnginePad, ps: PadShape | undefined): Shape {
	const fallback: Shape = { t: 'disc', x: pad.x, y: pad.y, rho: Math.max(0, pad.radius || 0) };
	const raw = ps?.pad;
	if (!Array.isArray(raw)) return fallback;
	const slot = slotCoverHalfExtents({ pad: raw, hole: ps?.hole ?? null, holeRotation: ps?.holeRotation ?? 0 });
	if (slot) {
		const a = (slot.rotDeg * Math.PI) / 180;
		return { t: 'box', x: pad.x, y: pad.y, hx: slot.hx, hy: slot.hy, c: Math.cos(a), s: Math.sin(a) };
	}
	let shape = normalizeEllipse(raw);
	let rotDeg = ps?.rotation ?? pad.rotation ?? 0;
	if (String(shape[0] ?? '').toUpperCase() === 'POLYGON') {
		const rect = polygonToRect(raw);
		if (!rect) return fallback;
		shape = ['RECT', rect.w, rect.h];
		rotDeg = rect.rotationDeg;
	}
	const w = Number(shape[1]), h = Number(shape[2]);
	if (!(w > 0) || !(h > 0)) {
		return { t: 'disc', x: pad.x, y: pad.y, rho: 0 };
	}
	const name = String(shape[0] ?? 'ELLIPSE').toUpperCase();
	const rot = (rotDeg * Math.PI) / 180;
	const c = Math.cos(rot), s = Math.sin(rot);
	if (name === 'RECT' || name === 'ROUNDRECT') return { t: 'box', x: pad.x, y: pad.y, hx: w / 2, hy: h / 2, c, s };
	if (Math.abs(w - h) < 0.01) return { t: 'disc', x: pad.x, y: pad.y, rho: w / 2 };
	// OVAL / 非等轴 ELLIPSE：胶囊（长轴方向的两端帽圆心）
	const r = Math.min(w, h) / 2;
	const half = Math.max(w, h) / 2 - r;
	const ax = h >= w ? { x: 0, y: half } : { x: half, y: 0 };
	const gx = ax.x * c - ax.y * s, gy = ax.x * s + ax.y * c;
	return { t: 'seg', x1: pad.x - gx, y1: pad.y - gy, x2: pad.x + gx, y2: pad.y + gy, rho: r };
}

export function primToShape(p: RenderedPrim, rho: number): Shape {
	if (p.kind === 'line') return { t: 'seg', x1: p.x1 ?? 0, y1: p.y1 ?? 0, x2: p.x2 ?? 0, y2: p.y2 ?? 0, rho };
	return { t: 'arc', cx: p.cx ?? 0, cy: p.cy ?? 0, r: p.r ?? 0, a0: p.startAngle ?? 0, sw: p.sweep ?? 0, rho };
}

/** 焊盘铜皮 + 钻孔条目 */
export function padItems(world: TightenWorld, pads: EnginePad[], padShapes: Record<string, PadShape>, drc: DRCRules): void {
	pads.forEach((p, i) => {
		if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) return;
		const ps = padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
		const allLayers = p.layer === 12 || p.padType === 'th';
		world.add({
			group: `pad:${i}`, net: p.net || undefined, layer: allLayers ? undefined : p.layer,
			kind: 'pad', R0: drc.trackToPadMil, shape: padToShape(p, ps),
		});
		const hd = Math.max(0, Number(p.holeDiameter) || 0);
		if (hd > 0 && allLayers) {
			world.add({
				group: `hole:${i}`, net: p.net || undefined, layer: undefined,
				kind: 'hole', R0: drc.trackToPadMil, shape: { t: 'disc', x: p.x, y: p.y, rho: hd / 2 },
			});
		}
	});
}

export function viaItems(world: TightenWorld, vias: PlannedVia[], drc: DRCRules): void {
	vias.forEach((v, i) => {
		if (!Number.isFinite(v.x) || !Number.isFinite(v.y)) return;
		world.add({
			group: `via:${i}`, net: v.net || undefined, layer: undefined,
			kind: 'via', R0: drc.trackToPadMil, shape: { t: 'disc', x: v.x, y: v.y, rho: Math.max(0, v.dia / 2) },
		});
	});
}

export function trackItems(
	world: TightenWorld, prims: RenderedPrim[], width: number, net: string, layer: number,
	group: string, drc: DRCRules,
): WorldItem[] {
	const out: WorldItem[] = [];
	for (const p of prims) {
		if (primLen(p) < 1e-9 && p.kind === 'arc') continue;
		out.push(world.add({
			group, net: net || undefined, layer, kind: 'track', R0: drc.trackToTrackMil,
			shape: primToShape(p, width / 2),
		}));
	}
	return out;
}

/**
 * 静态障碍（baseWorld，预膨胀圆群）→ 精确条目。
 *
 * baseWorld 的折线/走线障碍是「顶点圆 + 沿线阻挡圆（间距 1.8r）」：两圆之间腰部只有
 * 0.44r 厚——按圆群校验会把真实胶囊中段漏掉。这里按组还原骨架：相邻顶点圆若沿线
 * 阻挡圆齐全（capsuleToCircles 逐个命中）就还原为一条骨架线段（胶囊）；fill 组还原为
 * 闭合多边形（含内部）。其余圆原样保留。
 * isCopy(group, obs) 为真的组（被拉紧走线在 baseWorld 里的旧副本）整体丢弃。
 */
export function staticItems(
	world: TightenWorld, baseWorld: RBObstacle[], drc: DRCRules,
	isCopy: (group: string, obs: RBObstacle[]) => boolean,
): void {
	const tw = maxTraceWidth(drc);
	const groups = new Map<string, RBObstacle[]>();
	baseWorld.forEach((o, i) => {
		if (!o || o.soft) return;
		if (![o.x, o.y, o.r].every(Number.isFinite)) return;
		const g = o.group ?? `__${i}`;
		const arr = groups.get(g);
		if (arr) arr.push(o); else groups.set(g, [o]);
	});
	let gi = 0;
	for (const [g, obs] of groups) {
		gi++;
		if (isCopy(g, obs)) continue;
		const add = (shape: Shape, r: number, o: RBObstacle) => world.add({
			group: `st:${gi}`, net: o.net || undefined, layer: o.layer, kind: 'static',
			R0: r - tw / 2, shape,
		});
		const prefix = g.split(':')[0];
		const polyish = ['line', 'arc', 'poly', 'trk', 'board', 'fill', 'region'].includes(prefix);
		const caps = obs.filter(o => o.kind === 'capsule');
		for (const o of caps) {
			add({ t: 'seg', x1: o.x1 ?? o.x, y1: o.y1 ?? o.y, x2: o.x2 ?? o.x, y2: o.y2 ?? o.y, rho: 0 }, o.r, o);
		}
		const circles = obs.filter(o => o.kind !== 'capsule');
		if (!polyish) {
			for (const o of circles) add({ t: 'disc', x: o.x, y: o.y, rho: 0 }, o.r, o);
			continue;
		}
		const verts = circles.filter(o => !o.blockerOnly);
		const blockers = circles.filter(o => o.blockerOnly);
		const bkey = (x: number, y: number, r: number) => `${x.toFixed(2)},${y.toFixed(2)},${r.toFixed(2)}`;
		const bset = new Set(blockers.map(o => bkey(o.x, o.y, o.r)));
		const edgeOk = (a: RBObstacle, b: RBObstacle): boolean => {
			if (Math.abs(a.r - b.r) > 1e-6) return false;
			for (const c of capsuleToCircles(a.x, a.y, b.x, b.y, a.r)) {
				if (!bset.has(bkey(c.x, c.y, a.r))) return false;
			}
			return true;
		};
		// 圆弧副本：弦→弧外凸补偿（弦高）
		let sag = 0;
		if (prefix === 'arc' && verts.length >= 3) {
			const p0 = verts[0], p1 = verts[Math.floor(verts.length / 2)], p2 = verts[verts.length - 1];
			const a = hyp(p1.x - p0.x, p1.y - p0.y), b = hyp(p2.x - p1.x, p2.y - p1.y), c = hyp(p2.x - p0.x, p2.y - p0.y);
			const area2 = Math.abs(orient(p0, p1, p2));
			if (area2 > 1e-9) {
				const R = (a * b * c) / (2 * area2);
				const chord = hyp(verts[1].x - verts[0].x, verts[1].y - verts[0].y);
				sag = R - Math.sqrt(Math.max(0, R * R - chord * chord / 4));
			}
		}
		const edges: Array<[RBObstacle, RBObstacle]> = [];
		for (let k = 0; k + 1 < verts.length; k++) if (edgeOk(verts[k], verts[k + 1])) edges.push([verts[k], verts[k + 1]]);
		if ((prefix === 'fill' || prefix === 'region') && verts.length >= 3) {
			// 闭合多边形（含内部）：区域 {d < r} = 多边形 ∪ 边胶囊
			const pts = verts.map(o => ({ x: o.x, y: o.y }));
			add({ t: 'poly', pts }, verts[0].r, verts[0]);
			for (const o of blockers) {
				if (pointInPolygonPx(o.x, o.y, pts)) continue;
				let covered = false;
				for (let k = 0; k < pts.length && !covered; k++) {
					const a = pts[k], b = pts[(k + 1) % pts.length];
					if (pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < 1e-3 && o.r <= verts[0].r + 1e-6) covered = true;
				}
				if (!covered) add({ t: 'disc', x: o.x, y: o.y, rho: 0 }, o.r, o);
			}
			continue;
		}
		const used = new Set<RBObstacle>();
		for (const [a, b] of edges) {
			add({ t: 'seg', x1: a.x, y1: a.y, x2: b.x, y2: b.y, rho: 0 }, a.r + sag, a);
			used.add(a); used.add(b);
		}
		for (const o of verts) if (!used.has(o)) add({ t: 'disc', x: o.x, y: o.y, rho: 0 }, o.r, o);
		for (const o of blockers) {
			let covered = false;
			for (const [a, b] of edges) {
				if (o.r <= a.r + sag + 1e-6 && pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < 1e-3) { covered = true; break; }
			}
			if (!covered) add({ t: 'disc', x: o.x, y: o.y, rho: 0 }, o.r, o);
		}
	}
}

// ─────────────────────────────────────────────
// 校验环境
// ─────────────────────────────────────────────

/** 一条待拉紧走线的校验上下文 */
export interface RunEnv {
	world: TightenWorld;
	net: string;
	layer: number;
	width: number;
	/** 自身条目组（不参与校验）；可多个（整网改写时整网排除） */
	selfGroups: Set<string>;
	/** 原始几何（任务开始时）对条目组的最小间距余量（slack = 距离 − R），懒计算 */
	origSlack: (group: string) => number;
}

function relevant(env: RunEnv, it: WorldItem): boolean {
	if (it.net !== undefined && it.net === env.net) return false;
	if (env.selfGroups.has(it.group)) return false;
	if (it.layer !== undefined && it.layer !== env.layer) return false;
	return true;
}

/** 对 items 的余量（按组取最小），只精确计算 < cap 的部分 */
export function slackByGroup(
	world: TightenWorld, prims: RenderedPrim[], width: number, filter: (it: WorldItem) => boolean,
	cap: number, out = new Map<string, number>(),
): Map<string, number> {
	const grow = width / 2 + world.maxR0 + cap + 0.5;
	for (const p of prims) {
		const pb = primBBox(p);
		world.query(bboxGrow(pb, grow), it => {
			if (!filter(it)) return;
			const R = it.R0 + width / 2;
			const lb = bboxGap(pb, it.bbox) - R;
			const prev = out.get(it.group) ?? Infinity;
			if (lb >= Math.min(prev, cap)) {
				if (!out.has(it.group)) out.set(it.group, Math.max(lb, cap));
				return;
			}
			const m = primShapeMin(p, it.shape, R + Math.min(prev, cap)) - R;
			if (m < prev) out.set(it.group, m);
		});
	}
	return out;
}

/** 原始几何对任意 items 组的余量（job 用于 origSlack 的懒计算） */
export function slackOfPrimsVsItems(prims: RenderedPrim[], width: number, items: WorldItem[]): number {
	let best = Infinity;
	for (const p of prims) {
		const pb = primBBox(p);
		for (const it of items) {
			const R = it.R0 + width / 2;
			const lb = bboxGap(pb, it.bbox) - R;
			if (lb >= best || lb > 2) continue;
			const m = primShapeMin(p, it.shape, R + Math.min(best, 2)) - R;
			if (m < best) best = m;
		}
	}
	return Number.isFinite(best) ? best : 1e9;
}

/**
 * 条目额外余量：对方是另一条（也可能被回写、也带 0.1mil 误差）的走线时，两侧误差叠加，再加一份回写误差。
 * 焊盘/过孔/孔/静态铜不会被拉紧回写，不加。
 */
export function itemExtraMargin(it: WorldItem): number {
	return it.kind === 'track' ? WRITER_ERR : 0;
}

/**
 * 校验 A：候选图元对全部外网条目
 *   原余量 so ≥ 0（原几何合规）：余量 ≥ MIN_MARGIN（+ 走线额外 WRITER_ERR） − CHECK_TOL，
 *     即写出后（≤ 0.1mil 误差 + EDA 口径）仍不低于规则；
 *   原余量 so < 0（原几何已违规）：余量 ≥ so − CHECK_TOL（不比原来更糟；回写误差无法再补偿）。
 * 返回失败的条目组。
 */
export function validatePrims(env: RunEnv, prims: RenderedPrim[], early = false): { ok: boolean; bad: Set<string> } {
	const bad = new Set<string>();
	const w = env.width;
	const grow = w / 2 + env.world.maxR0 + MIN_MARGIN + WRITER_ERR + 0.1;
	for (const p of prims) {
		if (p.layer !== undefined && p.layer !== env.layer) { bad.add('layer'); continue; }
		const pb = primBBox(p);
		env.world.query(bboxGrow(pb, grow), it => {
			if (early && bad.size) return;
			if (!relevant(env, it) || bad.has(it.group)) return;
			const R = it.R0 + w / 2;
			const T0 = R + MIN_MARGIN + itemExtraMargin(it) - CHECK_TOL;
			if (bboxGap(pb, it.bbox) >= T0 + 0.01) return;
			const m = primShapeMin(p, it.shape, T0) - TRACE_TAU;
			if (m >= T0) return;
			const so = env.origSlack(it.group);
			// 原几何已违规：不比原来更糟即可；合规：必须达到 T0
			if (so < 0 && m >= R + so - CHECK_TOL) return;
			bad.add(it.group);
		});
		if (early && bad.size) break;
	}
	return { ok: bad.size === 0, bad };
}

// ─────────────────────────────────────────────
// 链工具
// ─────────────────────────────────────────────

/**
 * 把一段图元链按连通性从 a 排序、逐根定向；接缝空隙（≤0.8）用短线桥接，
 * 保证输出首尾相接（不移动任何原图元）。
 */
export function normalizeChain(prims: RenderedPrim[], a: Pt, b: Pt | null, net: string, layer: number): RenderedPrim[] {
	const rest = prims.filter(p => primLen(p) > 1e-9 || p.kind === 'line');
	const out: RenderedPrim[] = [];
	let cur: Pt = a;
	const used = new Set<number>();
	while (used.size < rest.length) {
		let pick = -1, rev = false, best = 0.8;
		for (let i = 0; i < rest.length; i++) {
			if (used.has(i)) continue;
			const s = primStart(rest[i]), e = primEnd(rest[i]);
			const ds = hyp(s.x - cur.x, s.y - cur.y), de = hyp(e.x - cur.x, e.y - cur.y);
			if (ds < best) { best = ds; pick = i; rev = false; }
			if (de < best) { best = de; pick = i; rev = true; }
		}
		if (pick < 0) break;
		used.add(pick);
		const q = rev ? reversePrim(rest[pick]) : rest[pick];
		const qs = primStart(q);
		if (hyp(qs.x - cur.x, qs.y - cur.y) > 1e-9) out.push(lineP(net, layer, cur, qs));
		out.push({ ...q, net, layer });
		cur = primEnd(q);
	}
	// 断开的残余：按原序追加——不丢任何图元，但**绝不跨大间隙补桥接线**。
	// 2026-12-27 实测：P8 混层链被 splitIntoRuns 错误塞进同层的远端微图元，
	// 这里无条件补了一条 ~2000mil 的桥接线（画布上并不存在），世界模型里
	// 多出的幻影 P8 铜与 P10 原走线相交 → P10 的 origSlack 变负 →
	// validatePrims「不比原来更糟」放行 P10 穿过真实 P8。只允许 ≤0.8mil 接缝。
	const BRIDGE_MAX = 0.8;
	for (let i = 0; i < rest.length; i++) {
		if (used.has(i)) continue;
		const q = rest[i];
		const qs = primStart(q);
		const gap = hyp(qs.x - cur.x, qs.y - cur.y);
		if (gap > 1e-9 && gap <= BRIDGE_MAX) out.push(lineP(net, layer, cur, qs));
		out.push({ ...q, net, layer });
		cur = primEnd(q);
	}
	if (b) {
		const gap = hyp(b.x - cur.x, b.y - cur.y);
		if (gap > 1e-9 && gap <= BRIDGE_MAX) out.push(lineP(net, layer, cur, b));
	}
	return out;
}

/** 合并共线相邻直线 / 同圆同向相邻弧，丢弃零长图元（不改变几何） */
export function mergeChain(prims: RenderedPrim[]): RenderedPrim[] {
	const out: RenderedPrim[] = [];
	for (const p of prims) {
		if (primLen(p) < 1e-7) {
			// 零长：若它造成空隙则用于桥接（几乎不会）
			continue;
		}
		const last = out[out.length - 1];
		if (last && last.kind === 'line' && p.kind === 'line') {
			const e = primEnd(last), s = primStart(p);
			if (hyp(e.x - s.x, e.y - s.y) < 1e-7) {
				const u = primDirStart(last), v = primDirStart(p);
				if (Math.abs(cross(u.x, u.y, v.x, v.y)) < 1e-9 && u.x * v.x + u.y * v.y > 0) {
					out[out.length - 1] = { ...last, x2: p.x2, y2: p.y2 };
					continue;
				}
			}
		}
		if (last && last.kind === 'arc' && p.kind === 'arc' &&
			Math.abs((last.cx ?? 0) - (p.cx ?? 0)) < 1e-7 && Math.abs((last.cy ?? 0) - (p.cy ?? 0)) < 1e-7 &&
			Math.abs((last.r ?? 0) - (p.r ?? 0)) < 1e-7 && Math.sign(last.sweep ?? 0) === Math.sign(p.sweep ?? 0)) {
			const e = primEnd(last), s = primStart(p);
			if (hyp(e.x - s.x, e.y - s.y) < 1e-7 && Math.abs((last.sweep ?? 0) + (p.sweep ?? 0)) < TAU - 1e-6) {
				out[out.length - 1] = { ...last, sweep: (last.sweep ?? 0) + (p.sweep ?? 0) };
				continue;
			}
		}
		out.push(p);
	}
	return out;
}

/** 链的最大接缝空隙 */
export function chainMaxGap(prims: RenderedPrim[]): number {
	let g = 0;
	for (let i = 1; i < prims.length; i++) {
		const e = primEnd(prims[i - 1]), s = primStart(prims[i]);
		g = Math.max(g, hyp(e.x - s.x, e.y - s.y));
	}
	return g;
}

/**
 * 固定点。pad 类：anchor = 焊盘（或本网静态铜）形状，该处允许圆角，但两个切点都须
 * 在铜皮内（≥0.5mil）或不比接缝处更远——走线仍穿过它。
 * （任务内对每段迭代到不动点，反复拉紧不会让走线一点点滑出焊盘。）
 */
export interface FixedPt { x: number; y: number; kind: 'end' | 'junction' | 'pad'; anchor?: Shape }

function nearFixed(fixed: FixedPt[], p: Pt, tol: number): FixedPt | null {
	let best: FixedPt | null = null, bd = tol;
	for (const f of fixed) {
		const d = hyp(f.x - p.x, f.y - p.y);
		if (d <= bd) { bd = d; best = f; }
	}
	return best;
}

/** 接缝统计：sharp = 转角 ≥30° 的非固定点接缝；kinks = 转角 ≥2° 的非固定点接缝 */
export function cornerStats(prims: RenderedPrim[], fixed: FixedPt[]): { sharp: number; kinks: number } {
	let sharp = 0, kinks = 0;
	for (let i = 1; i < prims.length; i++) {
		const J = primStart(prims[i]);
		if (nearFixed(fixed, J, 0.05)) continue;
		const u = primDirEnd(prims[i - 1]), v = primDirStart(prims[i]);
		const t = Math.abs(Math.atan2(cross(u.x, u.y, v.x, v.y), u.x * v.x + u.y * v.y));
		if (t >= (SHARP_DEG * Math.PI) / 180 - 1e-9) sharp++;
		if (t >= KINK_RAD) kinks++;
	}
	return { sharp, kinks };
}

/** 链上离点最近的位置 */
export function locateOnChain(prims: RenderedPrim[], x: number, y: number): { i: number; s: number; d: number } {
	let best = { i: 0, s: 0, d: Infinity };
	prims.forEach((p, i) => {
		const pr = primProject(p, x, y);
		if (pr.d < best.d - 1e-12) best = { i, s: pr.s, d: pr.d };
	});
	return best;
}

/** 链中心线到形状的最小有符号距离（全精度，真最小值；内部为负） */
export function chainShapeMin(prims: RenderedPrim[], sh: Shape): number {
	let m = Infinity;
	for (const p of prims) m = Math.min(m, primShapeMin(p, sh, Infinity));
	return m;
}

/**
 * 在固定点处切链：返回各子链（首尾即固定点位置）以及切点（joints.length = subs.length - 1）。
 * 不在链上的固定点（焊盘点经上轮圆角后偏离）投影到链上最近处。
 */
export function splitAtFixed(prims: RenderedPrim[], fixed: FixedPt[]): { subs: RenderedPrim[][]; joints: FixedPt[] } {
	const locs: Array<{ i: number; s: number; f: FixedPt }> = [];
	for (const f of fixed) {
		if (f.kind === 'end') continue;
		const l = locateOnChain(prims, f.x, f.y);
		if (!Number.isFinite(l.d)) continue;
		locs.push({ i: l.i, s: l.s, f });
	}
	locs.sort((p, q) => p.i - q.i || p.s - q.s);
	const subs: RenderedPrim[][] = [];
	const joints: FixedPt[] = [];
	let curSub: RenderedPrim[] = [];
	const cut = (f: FixedPt, at: Pt): void => {
		if (!curSub.length) return; // 与链首/上一切点重合
		subs.push(curSub);
		curSub = [];
		joints.push({ ...f, x: at.x, y: at.y });
	};
	let li = 0;
	for (let i = 0; i < prims.length; i++) {
		let p: RenderedPrim | null = prims[i];
		let off = 0;
		while (li < locs.length && locs[li].i === i) {
			const { s, f } = locs[li++];
			if (!p) continue;
			const sl = s - off;
			const L = primLen(p);
			if (sl <= 1e-6) { cut(f, primStart(p)); continue; }
			if (sl >= L - 1e-6) {
				curSub.push(p);
				cut(f, primEnd(p));
				p = null;
				continue;
			}
			const [h, t] = splitPrim(p, sl);
			curSub.push(h);
			cut(f, primEnd(h));
			p = t;
			off = s;
		}
		if (p && (primLen(p) > 1e-9 || !curSub.length)) curSub.push(p);
	}
	if (curSub.length) subs.push(curSub);
	else if (subs.length) joints.pop(); // 最后一个切点就是链尾
	return { subs, joints };
}

// ─────────────────────────────────────────────
// 拉紧结果类型（算法内核在 WASM rb_tw_*；本文件不再保留 TS 拉紧实现）
// ─────────────────────────────────────────────

export interface TightenResult {
	prims: RenderedPrim[];
	/** 拉紧阶段是否改变了几何（否则只是圆角） */
	taut: boolean;
}
