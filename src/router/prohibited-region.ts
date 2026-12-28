/**
 * 禁止布线区域（PCB_PrimitiveRegion）归一化与静态障碍构建。
 *
 * EasyEDA Pro 中 PCB_PrimitiveRegion 同时承载禁止区域与约束区域，
 * 仅当 ruleType 包含 NO_WIRES(5) 时阻挡走线；仅禁覆铜/禁元件/禁填充（2/6/7/8）
 * 或约束区域（FOLLOW_REGION_RULE=9）不作为走线障碍。
 * 多层（layer=12）映射为 undefined，使顶/底层布线、拉紧与过孔校验统一避让。
 */

import {
	RBObstacle,
	nextObsId,
	capsuleToCircles,
	pointSegDist,
	pointInPolygonPx,
} from './rubberband-engine';
import { DRCRules, maxTraceWidth } from './drc-rules';
import { parsePolygonPath } from './polygon-parse';

const REGION_RULE_NO_WIRES = 5;
const MAX_INTERIOR_SPLIT_DEPTH = 14;

export interface NormalizedRegion {
	primitiveId: string;
	layer: number;
	lineWidth: number;
	ruleType: unknown;
	prohibitType: unknown;
	regionType: string | undefined;
	polygonSource: unknown;
}

function callState(obj: any, method: string): unknown {
	const fn = obj?.[method];
	if (typeof fn !== 'function') return undefined;
	try {
		return fn.call(obj);
	} catch {
		return undefined;
	}
}

function readState(obj: any, prop: string, stateName: string): unknown {
	if (!obj) return undefined;
	const direct = obj[prop];
	if (direct !== undefined && direct !== null) return direct;
	return callState(obj, `getState_${stateName}`);
}

function unwrapPolygonSource(raw: unknown): unknown {
	let cur: any = raw;
	for (let k = 0; k < 4 && cur && typeof cur === 'object' && !Array.isArray(cur); k++) {
		if (typeof cur.getSourceStrictComplex === 'function') {
			try { cur = cur.getSourceStrictComplex(); continue; } catch { /* 回退 getSource */ }
		}
		if (typeof cur.getSource === 'function') {
			try { cur = cur.getSource(); continue; } catch { break; }
		}
		if (cur.complexPolygon !== undefined) { cur = cur.complexPolygon; continue; }
		if (cur.polygon !== undefined) { cur = cur.polygon; continue; }
		break;
	}
	return cur;
}

function isNoWiresRule(entry: unknown): boolean {
	if (entry === REGION_RULE_NO_WIRES) return true;
	if (typeof entry !== 'string') return false;
	const normalized = entry.trim().toUpperCase();
	return normalized === '5' || normalized === 'NO_WIRES' || normalized === 'TRACK';
}

export function normalizeRegionObj(raw: any): NormalizedRegion {
	const rawId = readState(raw, 'primitiveId', 'PrimitiveId');
	const rawLayer = readState(raw, 'layer', 'Layer') ?? readState(raw, 'layerId', 'Layer');
	const rawWidth = readState(raw, 'lineWidth', 'LineWidth');
	const widthNum = Number(rawWidth);
	const rawPoly = readState(raw, 'complexPolygon', 'ComplexPolygon')
		?? readState(raw, 'polygon', 'Polygon')
		?? raw?.path;
	return {
		primitiveId: rawId !== undefined && rawId !== null ? String(rawId) : '',
		layer: Number(rawLayer),
		lineWidth: Number.isFinite(widthNum) && widthNum > 0 ? widthNum : 0,
		ruleType: readState(raw, 'ruleType', 'RuleType'),
		prohibitType: raw?.prohibitType,
		regionType: typeof raw?.regionType === 'string' ? raw.regionType : undefined,
		polygonSource: unwrapPolygonSource(rawPoly),
	};
}

export function isTrackProhibitedRegion(region: NormalizedRegion): boolean {
	if (region.regionType && region.regionType.trim().toUpperCase() !== 'PROHIBIT') return false;
	const rules = Array.isArray(region.ruleType)
		? region.ruleType
		: Array.isArray(region.prohibitType)
			? region.prohibitType
			: null;
	if (!rules || !rules.length) return false;
	return rules.some(isNoWiresRule);
}

export function parseRegionContours(source: unknown): Array<Array<{ x: number; y: number }>> {
	const unwrapped = unwrapPolygonSource(source);
	if (!Array.isArray(unwrapped) || !unwrapped.length) return [];
	const rawContours: any[] = Array.isArray(unwrapped[0]) ? unwrapped : [unwrapped];
	const contours: Array<Array<{ x: number; y: number }>> = [];
	for (const contour of rawContours) {
		const rawPts = parsePolygonPath(contour);
		const pts: Array<{ x: number; y: number }> = [];
		for (const p of rawPts) {
			if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) continue;
			const prev = pts[pts.length - 1];
			if (prev && Math.hypot(p.x - prev.x, p.y - prev.y) < 1e-6) continue;
			pts.push(p);
		}
		if (pts.length > 1 && Math.hypot(pts[pts.length - 1].x - pts[0].x, pts[pts.length - 1].y - pts[0].y) < 1e-6) {
			pts.pop();
		}
		if (pts.length < 3) continue;
		// 顶点与边循环以 pts.length - 1 为上界，必须确保首尾闭合
		pts.push({ ...pts[0] });
		contours.push(pts);
	}
	return contours;
}

function polygonEdgeDist(px: number, py: number, pts: Array<{ x: number; y: number }>): number {
	let best = Infinity;
	for (let i = 0; i < pts.length - 1; i++) {
		const d = pointSegDist(px, py, pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y);
		if (d < best) best = d;
	}
	return best;
}

/**
 * 自适应内切圆覆盖多边形内部：任一内点 P 到边界距为 d 时，圆 D(P, d+r) 严格落在
 * 多边形 r 外扩包络内（零外凸），同时避免大尺寸天线/隔离禁布区按固定步长打网产生数万个圆。
 */
function buildInteriorBlockers(
	pts: Array<{ x: number; y: number }>,
	r: number,
): Array<{ x: number; y: number; r: number }> {
	let mnX = Infinity, mxX = -Infinity, mnY = Infinity, mxY = -Infinity;
	for (let i = 0; i < pts.length - 1; i++) {
		const p = pts[i];
		if (p.x < mnX) mnX = p.x;
		if (p.x > mxX) mxX = p.x;
		if (p.y < mnY) mnY = p.y;
		if (p.y > mxY) mxY = p.y;
	}
	const minHalfDiag = Math.max(r * 0.6, 0.5);
	const out: Array<{ x: number; y: number; r: number }> = [];
	const stack: Array<[number, number, number, number, number]> = [[mnX, mnY, mxX, mxY, 0]];

	while (stack.length) {
		const [x0, y0, x1, y1, depth] = stack.pop()!;
		const cx = (x0 + x1) / 2;
		const cy = (y0 + y1) / 2;
		const w = x1 - x0;
		const h = y1 - y0;
		const halfDiag = Math.hypot(w, h) / 2;
		const inside = pointInPolygonPx(cx, cy, pts);
		const de = polygonEdgeDist(cx, cy, pts);

		if (!inside && de >= halfDiag) continue;
		if (inside && de + r >= halfDiag) {
			out.push({ x: cx, y: cy, r: de + r });
			continue;
		}
		if (halfDiag <= minHalfDiag || depth >= MAX_INTERIOR_SPLIT_DEPTH) {
			if (inside) out.push({ x: cx, y: cy, r: de + r });
			continue;
		}
		if (w >= h) {
			stack.push([x0, y0, cx, y1, depth + 1], [cx, y0, x1, y1, depth + 1]);
		} else {
			stack.push([x0, y0, x1, cy, depth + 1], [x0, cy, x1, y1, depth + 1]);
		}
	}
	return out;
}

function buildRegionPolygonObstacle(
	pts: Array<{ x: number; y: number }>,
	r: number,
	layer: number | undefined,
	group: string,
): RBObstacle[] {
	const out: RBObstacle[] = [];
	for (let i = 0; i < pts.length - 1; i++) {
		out.push({ id: nextObsId('w'), kind: 'circle', x: pts[i].x, y: pts[i].y, r, net: undefined, layer, group, noPrune: true });
	}
	for (let i = 0; i < pts.length - 1; i++) {
		for (const c of capsuleToCircles(pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, r)) {
			out.push({ id: nextObsId('b'), kind: 'circle', x: c.x, y: c.y, r, net: undefined, layer, group, noPrune: true, blockerOnly: true });
		}
	}
	for (const c of buildInteriorBlockers(pts, r)) {
		out.push({ id: nextObsId('b'), kind: 'circle', x: c.x, y: c.y, r: c.r, net: undefined, layer, group, noPrune: true, blockerOnly: true });
	}
	return out;
}

export function buildProhibitedRegionObstacles(
	rawRegions: any[],
	drc: DRCRules,
	tighten: boolean,
): RBObstacle[] {
	const obstacles: RBObstacle[] = [];
	// 拉紧阶段 TightenWorld 会按精确多边形重建，无需额外放大；
	// 布线阶段依赖圆群包络（腰部 0.436r），沿用 lineClear+copperMargin 保证腰部覆盖线半宽。
	const regionClear = tighten ? drc.trackToTrackMil : Math.max(drc.trackToLineMil, 8);
	const copperMargin = tighten ? 0.5 : 2;
	const halfTrace = maxTraceWidth(drc) / 2;

	for (let idx = 0; idx < rawRegions.length; idx++) {
		const reg = normalizeRegionObj(rawRegions[idx]);
		if (!isTrackProhibitedRegion(reg)) continue;
		if (reg.layer !== 1 && reg.layer !== 2 && reg.layer !== 12) continue;
		const obsLayer = reg.layer === 12 ? undefined : reg.layer;
		const r = reg.lineWidth / 2 + regionClear + halfTrace + copperMargin;
		const contours = parseRegionContours(reg.polygonSource);
		const key = reg.primitiveId || 'anon';
		for (let ci = 0; ci < contours.length; ci++) {
			obstacles.push(...buildRegionPolygonObstacle(
				contours[ci],
				r,
				obsLayer,
				`region:${idx}:${key}:${ci}`,
			));
		}
	}
	return obstacles;
}

export async function collectProhibitedRegionObstacles(
	edaApi: any,
	drc: DRCRules,
	tighten: boolean,
): Promise<RBObstacle[]> {
	const regionApi = edaApi?.pcb_PrimitiveRegion;
	if (typeof regionApi?.getAll !== 'function') return [];
	const rawRegions = (await regionApi.getAll()) ?? [];
	return buildProhibitedRegionObstacles(rawRegions, drc, tighten);
}
