/**
 * 拓扑橡皮筋路由器（EDA 宿主侧）
 *
 * 职责划分：
 *  - 主线程：读取 DRC/焊盘/障碍、创建与删除画布图元、统计、进度回调
 *  - Worker：纯几何规划（MST、逃逸点、可视图 Dijkstra、撕毁重布、圆角）
 *
 * 规划每完成一个网络就把结果 postMessage 回主线程，主线程立即写入画布，
 * 因此用户可以在布线过程中看到走线逐步出现（动态刷新）。
 */

import {
	RBObstacle,
	buildPolylineObstacle, buildPolygonObstacle,
} from './rubberband-engine';
import { DRCRules, fetchDRCRules, applyRouterOptionsToDRC, traceWidthForNet, maxTraceWidth, countDrcViolations } from './drc-rules';
import {
	Pt, WbRunState, WritebackApi, TightenWriteback, SerialQueue, splitRunByWidth,
	RepresentedSet, isRepresentedExactly, lineEndpointsUsable, formatTightenReport, startWorkerSession,
	widthOrDefault, mergeIssues,
	CopperIssue, StaticCopper, canvasArcToRendered, isNetPadEntry,
} from './tighten-writeback';
import {
	PlanningEngine, PlanningInput, PlanningResult,
	RenderedPrim, PlannedVia, PadShape, EnginePad,
	mergePrims, isGroundNetName, isPowerNetName, renderedLength,
} from './planning-engine';
import { createPlanningWorker } from './worker-source';
import { parsePolygonPath } from './polygon-parse';
import { collectProhibitedRegionObstacles } from './prohibited-region';
import { setPathSolver } from './path-solver';
import {
	RouterUiOptions, RouteStats, RouteSummary, BoardInspection,
} from '../types/router-params';
import { RoutingProgress } from '../types';

/** 拉紧：随消息发给 Worker 的「不属于任何 run 的带网络走线」 */
interface TightenTrack { net: string; layer: number; width: number; prim: RenderedPrim }

/** 拉紧：一个连续导线段（回写单元，线宽一致） */
interface TightenRunUnit extends WbRunState {
	a: Pt;
	b: Pt;
	/** 原图元 id（只用于判断哪些图元已归入 run；回写从不按 id 删） */
	ids: string[];
}

/** 拉紧入口的可选参数：J/H 委托布线后只对已布网络做「读取 → 拉紧 → 回写」 */
interface TightenOptions {
	/** 只拉紧这些网络；未列出的网保持画布原样并作为静态障碍 */
	onlyNets?: Set<string>;
	/** 保留常驻 Worker（route() 内后处理复用已有握手实例，完成后可继续重跑） */
	keepWorker?: boolean;
	/** 不清空已有的取消信号（嵌套在 route() 内时用户可能已经点过停止） */
	preserveCancel?: boolean;
	/** 复用 route() 已读取的焊盘，避免重复 collectPads（EDA API 逐网读取很慢） */
	padMap?: Map<string, EnginePad[]>;
	allPads?: EnginePad[];
	/** 嵌套在 route() 后处理里：把拉紧进度 0..100 映射到 90..100，避免进度条从 88% 跳回 5% */
	nestedProgress?: boolean;
}

export type ProgressCallback = (progress: RoutingProgress) => void;
export type LogCallback = (message: string, level: string) => void;
export type StatsCallback = (stats: RouteStats) => void;

interface PrimIdRecord {
	lines: any[];
	arcs: any[];
	vias: any[];
}

/**
 * 从扩展安装目录读取文件字节（WASM 求解内核用）
 *
 * 为什么不用 fetch：扩展沙箱内 fetch() 被客户端明确禁用（"[ERROR][pro-api]
 * 扩展内 fetch() 方法已被禁用"），XMLHttpRequest 也未定义。唯一可行路径是
 * EDA 的文件 API：eda.sys_FileSystem.getExtensionFile 读扩展安装目录下的文件。
 *
 * @param relativePath 相对扩展安装目录的路径，如 'dist/rb-solver.wasm'
 * @returns 字节；读不到时返回 null（调用方直接中止，无 TS 回退）
 */
async function readExtensionFileBytes(relativePath: string): Promise<Uint8Array | null> {
	const fs = (eda as any)?.sys_FileSystem;
	if (!fs || typeof fs.getExtensionFile !== 'function') {
		console.warn('[RRouter] [WASM] 当前环境无 sys_FileSystem.getExtensionFile');
		return null;
	}
	// 不同客户端对「扩展内相对路径」的写法可能有差异：依次尝试几种等价写法
	const candidates = [relativePath, './' + relativePath, '/' + relativePath];
	let lastErr: unknown = null;
	for (const uri of candidates) {
		try {
			const file = await fs.getExtensionFile(uri);
			if (!file) {
				console.warn(`[RRouter] [WASM] 扩展内找不到 ${uri}`);
				continue;
			}
			const buf = new Uint8Array(await file.arrayBuffer());
			if (buf.byteLength) return buf;
			console.warn(`[RRouter] [WASM] 扩展内文件为空: ${uri}`);
		} catch (err) {
			lastErr = err;
			console.warn(`[RRouter] [WASM] 读取 ${uri} 失败:`, err);
		}
	}
	if (lastErr) console.warn(`[RRouter] [WASM] 读取 ${relativePath} 失败（全部候选路径）:`, lastErr);
	return null;
}

function primitiveIdOf(created: unknown): string {
	const c = created as any;
	try {
		const id = c?.getState_PrimitiveId?.();
		if (typeof id === 'string' && id) return id;
	} catch { /* ignore */ }
	const fallback = c?.primitiveId ?? c?.id ?? c?.uuid ?? '';
	return typeof fallback === 'string' ? fallback : '';
}

function viaStateCall(v: any, name: string): unknown {
	try {
		const fn = v?.[name];
		return typeof fn === 'function' ? fn.call(v) : undefined;
	} catch { return undefined; }
}

function finiteNum(...vals: unknown[]): number | undefined {
	for (const val of vals) {
		if (typeof val === 'number' && Number.isFinite(val)) return val;
		if (typeof val === 'string' && val.trim() !== '') {
			const n = Number(val);
			if (Number.isFinite(n)) return n;
		}
	}
	return undefined;
}

/**
 * 画布过孔对象统一口径（2026-12-27）：真机 pcb_PrimitiveVia.getAll() 返回的
 * IPCB_PrimitiveVia 通过 getState_X()/getState_Y()/getState_Net() 等方法暴露字段，
 * 测试夹具/部分版本则是普通属性。两套都读，缺失 x/y 的过孔直接跳过。
 * 另：via 挪孔优先走 pcb_PrimitiveVia.modify(id, { x, y })（官方 API），
 * 不必删旧建新，避免换 id / 合并 / 格式差异导致回写判定失败。
 */
function normalizeViaObj(v: any): {
	primitiveId: string; net: string; x: number | undefined; y: number | undefined;
	diameter: number | undefined; holeDiameter: number | undefined;
} {
	const netRaw = v?.net ?? viaStateCall(v, 'getState_Net');
	return {
		primitiveId: primitiveIdOf(v),
		net: typeof netRaw === 'string' ? netRaw : String(netRaw ?? ''),
		x: finiteNum(v?.x, v?.center?.x, v?.centerX, viaStateCall(v, 'getState_X')),
		y: finiteNum(v?.y, v?.center?.y, v?.centerY, viaStateCall(v, 'getState_Y')),
		diameter: finiteNum(v?.diameter, v?.viaDiameter, viaStateCall(v, 'getState_Diameter')),
		holeDiameter: finiteNum(v?.holeDiameter, v?.hole, viaStateCall(v, 'getState_HoleDiameter')),
	};
}

/**
 * 画布图元字段统一读取（浏览器/客户端兼容）：pcb_Primitive*.getAll() 在
 * 浏览器版（同进程 IPCB 对象）只暴露 getState_*() 方法，桌面版/桩对象则
 * 直接带普通属性。旧代码大量直接读 `l.net`/`p.primitiveId` 等，浏览器下
 * 读到 undefined → purge/reconcile 找不到旧图元（删不掉）且 count 恒 0，
 * 于是反复重写全部网络、新旧铜叠画（DRC 重叠）且非常慢。
 */
function stateField(o: any, prop: string, stateName?: string): any {
	if (!o) return undefined;
	const v = o[prop];
	if (v !== undefined && v !== null) return v;
	return viaStateCall(o, 'getState_' + (stateName ?? (prop.charAt(0).toUpperCase() + prop.slice(1))));
}

function canvasObjNet(o: any): string {
	const v = stateField(o, 'net', 'Net');
	return typeof v === 'string' ? v : String(v ?? '');
}

function normalizeLineObj(l: any): any {
	return {
		...l,
		primitiveId: primitiveIdOf(l),
		net: canvasObjNet(l),
		layer: Number(stateField(l, 'layer', 'Layer') ?? stateField(l, 'layerId', 'Layer') ?? 1),
		layerId: Number(stateField(l, 'layer', 'Layer') ?? stateField(l, 'layerId', 'Layer') ?? 1),
		startX: finiteNum(l?.startX, viaStateCall(l, 'getState_StartX'), l?.x, viaStateCall(l, 'getState_X')),
		startY: finiteNum(l?.startY, viaStateCall(l, 'getState_StartY'), l?.y, viaStateCall(l, 'getState_Y')),
		endX: finiteNum(l?.endX, viaStateCall(l, 'getState_EndX')),
		endY: finiteNum(l?.endY, viaStateCall(l, 'getState_EndY')),
		lineWidth: finiteNum(l?.lineWidth, viaStateCall(l, 'getState_LineWidth')),
	};
}

function normalizeArcObj(a: any): any {
	return {
		...a,
		primitiveId: primitiveIdOf(a),
		net: canvasObjNet(a),
		layer: Number(stateField(a, 'layer', 'Layer') ?? stateField(a, 'layerId', 'Layer') ?? 1),
		layerId: Number(stateField(a, 'layer', 'Layer') ?? stateField(a, 'layerId', 'Layer') ?? 1),
		startX: finiteNum(a?.startX, viaStateCall(a, 'getState_StartX')),
		startY: finiteNum(a?.startY, viaStateCall(a, 'getState_StartY')),
		endX: finiteNum(a?.endX, viaStateCall(a, 'getState_EndX')),
		endY: finiteNum(a?.endY, viaStateCall(a, 'getState_EndY')),
		arcAngle: finiteNum(a?.arcAngle, viaStateCall(a, 'getState_ArcAngle'), a?.sweep),
		sweep: finiteNum(a?.arcAngle, viaStateCall(a, 'getState_ArcAngle'), a?.sweep),
		lineWidth: finiteNum(a?.lineWidth, viaStateCall(a, 'getState_LineWidth')),
	};
}

/** IPCB_Polygon 对象 → 原始源数组（getSource()）；普通数组/对象原样返回 */
function polygonSource(v: any): any {
	let cur = v;
	for (let k = 0; k < 2 && cur && typeof cur === 'object' && !Array.isArray(cur); k++) {
		const fn = cur.getSource;
		if (typeof fn !== 'function') break;
		try { cur = fn.call(cur); } catch { break; }
	}
	return cur;
}

function normalizePolylineObj(pl: any): any {
	const layer = Number(stateField(pl, 'layer', 'Layer') ?? stateField(pl, 'layerId', 'Layer') ?? 1);
	const rawPoly = stateField(pl, 'polygon', 'Polygon');
	return {
		...pl,
		primitiveId: primitiveIdOf(pl),
		net: canvasObjNet(pl),
		layer, layerId: layer,
		lineWidth: finiteNum(pl?.lineWidth, viaStateCall(pl, 'getState_LineWidth')),
		polygon: polygonSource(rawPoly?.polygon ?? rawPoly),
	};
}

function normalizeFillObj(f: any): any {
	const layer = Number(stateField(f, 'layer', 'Layer') ?? stateField(f, 'layerId', 'Layer') ?? 1);
	const rawPoly = stateField(f, 'complexPolygon', 'ComplexPolygon');
	const rawPoly2 = stateField(f, 'polygon', 'Polygon');
	return {
		...f,
		primitiveId: primitiveIdOf(f),
		net: canvasObjNet(f),
		layer, layerId: layer,
		lineWidth: finiteNum(f?.lineWidth, viaStateCall(f, 'getState_LineWidth')),
		complexPolygon: polygonSource(rawPoly?.complexPolygon ?? rawPoly),
		polygon: polygonSource(rawPoly2?.polygon ?? rawPoly2),
	};
}

/**
 * 当前是否是浏览器版 EDA（非桌面客户端）。
 * 2026-12-27 对比实测：同一份代码 diptrace 客户端稳定 26s；Edge 浏览器 10min 且残留
 * 重叠 DRC，Chrome 首次 39s 无 DRC、再次 1m38s 有 13 个 DRC。浏览器 EDA 的
 * canvas create/delete 走 JS 侧异步管线，主线程一次性灌入几十个并发调用 + 5s 一波
 * 全量重写会让其队列排队/来不及清理（旧导线残留叠画）。浏览器下降低并发与预览
 * 插入频率，给画布管线留出应用/清理时间。
 */
let browserRuntimeCached: boolean | null = null;
function isBrowserRuntime(): boolean {
	if (browserRuntimeCached !== null) return browserRuntimeCached;
	let result = false;
	try {
		const env = (eda as any)?.sys_Environment;
		if (env && typeof env.isClient === 'function') {
			result = env.isClient() === false;
			browserRuntimeCached = result;
		}
	} catch { /* 环境查询失败按桌面端处理 */ }
	return result;
}

/**
 * 画布节拍让出：浏览器下每写一个网/每个并发槽让出一次事件循环（MessageChannel，
 * 不受后台定时器节流），让 EDA 画布管线有机会应用上一批 delete/create。
 */
async function paceCanvas(): Promise<void> {
	if (isBrowserRuntime()) await breathe();
}

/**
 * 让出主线程，保证写入过程中画布可重绘。
 * 用 MessageChannel 而非 setTimeout(0)：浏览器/扩展沙箱的后台标签页会把
 * 定时器节流到 ~1s（扩展环境实测约 15ms 起），写入/拉紧循环的每次让出
 * 都会被放大；postMessage 宏任务不受定时器节流影响。
 */
function breathe(): Promise<void> {
	const MC = (globalThis as any).MessageChannel;
	if (typeof MC === 'function') {
		return new Promise<void>(resolve => {
			try {
				const ch = new MC();
				ch.port1.onmessage = () => {
					try { ch.port1.close(); ch.port2.close(); } catch { /* ignore */ }
					resolve();
				};
				ch.port2.postMessage(0);
				return;
			} catch { /* 构造失败退回 setTimeout */ }
			setTimeout(resolve, 0);
		});
	}
	return new Promise<void>(resolve => setTimeout(resolve, 0));
}

export class TopologicalRouter {
	private onProgress?: ProgressCallback;
	private onLog?: LogCallback;
	private onStats?: StatsCallback;

	private isRouting = false;
	/** 拉紧已有布线进行中（独立菜单，不占 isRouting） */
	private tightening = false;
	/** 拉紧 Worker（求解在此，主线程只读写画布） */
	private tightenWorker: Worker | null = null;
	/** 取消时唤醒等待 Worker 的 Promise（否则终止 worker 后 await 永挂） */
	private tightenCancel: (() => void) | null = null;
	private shouldCancel = false;

	/** 焊盘原始形状缓存（按位置键，含 pad 与 hole 与 rotation） */
	private padShapeCache = new Map<string, PadShape>();

	/** 每网络已写入画布的图元 ID（用于实时替换/撕毁） */
	private netPrimIds = new Map<string, PrimIdRecord>();
	/** 本轮真正写过画布的网络（用于残留清理判断） */
	private touchedNets = new Set<string>();
	/** 每网络最终图形规模（统计用） */
	private netGeom = new Map<string, { segments: number; vias: number }>();
	/** 非实时预览模式下暂存的规划结果 */
	private pendingPlanned = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();

	/** 已布成功的网络（仅用于实时统计） */
	private routedNames = new Set<string>();
	private failedNames = new Set<string>();
	/** 每网络焊盘级飞线进度（total = 参与布线焊盘数，routed = 已消除全部飞线） */
	private netPadStats = new Map<string, { total: number; routed: number }>();
	private totalPads = 0;
	/** 最近一次 EDA DRC 检查的违规总数（null = 尚未检查/检查失败） */
	private drcViolations: number | null = null;
	/**
	 * 写入异常标记：create 静默失败或按 ID 删除失败时置 true，收尾才跑一次
	 * 画布核对（reconcileCanvas）兜底。正常路径跳过核对 —— getAll 全量读 + 逐网
	 * 计数在真机约 4.6s、浏览器版更慢，且正常写入不需要它（2026-12-27 用户确认）。
	 */
	private needsCanvasAudit = false;

	/**
	 * 主线程写入调度器（差量合并 + 限速）：引擎在 worker 里只管输出，
	 * 这里的写入绝不反压引擎。同网合并 = 队列中该网只保留最新任务
	 * （任务自含「删旧写新」语义，最新状态覆盖旧状态）；写入间隔让出
	 * 30ms CPU，避免 EDA 写盘的同步开销挤占 worker 的算力
	 * （实测不节流时快扫 26s → 56s）。
	 */
	/** 定稿闸门：收尾对账开始后，在途的逐网消息一律忽略（否则旧几何会把终态覆盖回去） */
	private finalizing = false;
	/** 单网最后写入时刻（限频用） */
	private lastWriteAt = new Map<string, number>();
	/** 单网已写入几何的签名（收尾时跳过无变化的重写） */
	private netWrittenSig = new Map<string, string>();
	/** 节拍刷新的待写队列（name → 最新几何；prims 为空表示该网要删除） */
	private livePending = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();
	private liveTimer: ReturnType<typeof setInterval> | null = null;
	/**
	 * 画布刷新间隔：桌面端 5 秒一次（用户指定）；浏览器版延长到 12 秒。
	 * 浏览器 EDA 的 create/delete 需要时间应用，节拍过密会让多批中间态排队叠加
	 * （2026-12-27 Edge 10min / Chrome 1m38s 且残留重叠 DRC）。降低插入频率后
	 * 中间态重写次数更少，终态收尾也更容易一次落盘。
	 */
	private liveIntervalMs(): number {
		return isBrowserRuntime() ? 12000 : 5000;
	}

	private ensureLiveTimer(): void {
		if (this.liveTimer) return;
		this.liveTimer = setInterval(() => { void this.flushLive(); }, this.liveIntervalMs());
	}

	/** 节拍到点：把累积的最新几何批量写入画布 */
	private liveFlushing = false;
	/** 当前在途的实时预览写入 Promise（收尾必须先等它结束，不能与 purge/rewrite 并发） */
	private liveFlushPromise: Promise<void> | null = null;
	private async flushLive(): Promise<void> {
		// 防重入：写入慢于节拍时，上一批没写完就跳过本拍（否则多个 flush
		// 并发 delete/create 同一批网络，画布反复闪烁且 create 调用量翻倍）。
		if (this.liveFlushing || this.finalizing || !this.livePending.size) return;
		this.liveFlushing = true;
		this.liveFlushPromise = this.flushLiveInner();
		try {
			await this.liveFlushPromise;
		} finally {
			this.liveFlushPromise = null;
			this.liveFlushing = false;
		}
	}

	/** 等待在途实时预览写入结束（调用前应已置 finalizing=true / stopLiveTimer） */
	private async waitLiveFlush(): Promise<void> {
		const p = this.liveFlushPromise;
		if (!p) return;
		try { await p; } catch { /* 单批写入异常已在内部 warn */ }
	}

	private async flushLiveInner(): Promise<void> {
		try {
			const batch = [...this.livePending.entries()];
			this.livePending.clear();
			// 整批网放进同一个 EDA 命令组：之前逐网 writeNet 各开关一次事务，
			// 每个网提交都会触发画布重绘/飞线重算；合并后一批只提交一次。
			// 无几何变化的网按签名跳过；失败网（prims 空）只是删除，同样在组内。
			const todo = batch.filter(([name, g]) =>
				!g.prims.length || this.netWrittenSig.get(name) !== this.netSig(mergePrims(g.prims), g.vias));
			if (todo.length) {
				await this.withCanvasLock(() => this.withCommandGroup('RRouter 实时预览批量写入', async () => {
					for (const [name, g] of todo) {
						if (this.finalizing || this.shouldCancel) { this.livePending.clear(); return; }
						try {
							if (!g.prims.length) {
								await this.deleteNetLocked(name);
							} else {
								await this.deleteNetLocked(name);
								if (this.currentOptions?.livePreview !== false) {
									await this.createNetPrimitivesLocked(name, g.prims, g.vias);
								}
							}
						} catch (err) {
							console.warn('[RRouter] 节拍写入失败:', err);
						}
						// 浏览器版：每个网之间让出一次，给画布管线应用/清理的时间
						await paceCanvas();
					}
				}));
			}
		} catch (err) {
			console.warn('[RRouter] 实时预览批次异常:', err);
		}
	}

	private stopLiveTimer(): void {
		if (this.liveTimer) {
			clearInterval(this.liveTimer);
			this.liveTimer = null;
		}
		this.livePending.clear();
	}

	private applyPending = new Map<string, () => Promise<void>>();
	private applyDraining = false;
	private applyWaiters: Array<() => void> = [];

	private enqueueWrite(key: string, task: () => Promise<void>): void {
		this.applyPending.set(key, task);   // 同 key 合并：引擎最新状态覆盖旧任务
		void this.drainApplies();
	}

	private async drainApplies(): Promise<void> {
		if (this.applyDraining) return;
		this.applyDraining = true;
		for (;;) {
			// 停止后（worker terminate 与清队列之间的窗口里可能还有迟到消息入队）
			// 彻底排空任务表并退出循环：停止 = 画布零写入
			if (this.shouldCancel) { this.applyPending.clear(); break; }
			const next = this.applyPending.entries().next();
			if (next.done || !next.value) break;
			const key = next.value[0];
			const task = next.value[1];
			this.applyPending.delete(key);
			try {
				await task();
			} catch (err) {
				console.warn('[RRouter] 写入任务失败:', err);
				this.onLog?.('写入图元失败：' + (err instanceof Error ? err.message : String(err)), 'error');
			}
			// 2026-12-27：这里每处理一条 Worker 消息都让出一次事件循环。预览写入
			// 已改为 5s 节拍批量提交，applyNet/applyRipup 绝大多数只更新内存队列，
			// 不再原地写画布；旧的 setTimeout(30ms) 既无谓拖慢消息消费，在浏览器
			// 后台标签页还会被节流到 ~1s/条。用 breathe()（MessageChannel）让出。
			if (this.applyPending.size) await breathe();
		}
		this.applyDraining = false;
		const waiters = this.applyWaiters.splice(0);
		for (const w of waiters) w();
	}

	/** 等待写入队列排空（run 收尾/finish 前调用） */
	private applyIdle(): Promise<void> {
		if (!this.applyDraining && !this.applyPending.size) return Promise.resolve();
		return new Promise<void>(resolve => this.applyWaiters.push(resolve));
	}

	private worker: Worker | null = null;
	/**
	 * 已完成 init-wasm 握手的 Worker 引用（同一个 worker 只握手/实例化一次）。
	 * 为什么常驻复用：EDA 沙箱里每次重新布线都新建 Worker 时，第二次握手会
	 * wasm-ready 超时（2026-12-27 实测），且重跑时重复编译 wasm 无意义 ——
	 * 路由/拉紧共用同一个 Worker，只有取消/出错才 terminate 重建。
	 */
	/** 本轮生效的 DRC（含网络线宽/过孔规则）；writeNet 按网络取线宽 */
	private routeDrc: DRCRules | null = null;
	private wasmWorker: Worker | null = null;
	/** 主线程 IO 耗时明细（route 开头清零，结束打一条 [耗时] 汇总） */
	private ioTiming = { drcMs: 0, padMs: 0, clearMs: 0, staticMs: 0, planMs: 0, flushMs: 0, writeMs: 0, createMs: 0, deleteMs: 0, purgeMs: 0, finalizeMs: 0, reconcileMs: 0, writes: 0, prims: 0, finalRewrites: 0, finalSkips: 0 };
	private engine: PlanningEngine | null = null;
	private forceFinish: (() => void) | null = null;
	private cancelTimer: ReturnType<typeof setTimeout> | null = null;

	/** 取常驻 Worker（没有则创建）；WASM 状态由 tryInitWasm 对同一个 worker 只握手一次 */
	private acquireWorker(): Worker | null {
		if (this.worker) return this.worker;
		const worker = createPlanningWorker();
		if (!worker) return null;
		this.worker = worker;
		if (this.wasmWorker !== worker) this.wasmWorker = null;
		return worker;
	}

	/** 终止并丢弃 Worker（取消/错误时用）；下次 acquireWorker 会重建并重新握手 */
	private dropWorker(): void {
		if (this.worker) {
			try { this.worker.terminate(); } catch { /* ignore */ }
		}
		this.worker = null;
		this.wasmWorker = null;
	}

	private startedAt = 0;
	private totalNets = 0;
	private currentOptions: RouterUiOptions | null = null;

	constructor(
		onProgress?: ProgressCallback,
		onLog?: LogCallback,
		onStats?: StatsCallback,
	) {
		this.onProgress = onProgress;
		this.onLog = onLog;
		this.onStats = onStats;
	}

	// ── 0. 收集焊盘与静态障碍 ────────────────────

	/** 缓存焊盘原始形状（pcb_PrimitivePad.getAll 的 pad/hole 数组，按位置键） */
	private async cachePadShapes(): Promise<void> {
		this.padShapeCache.clear();
		try {
			const padPrims = await eda.pcb_PrimitivePad.getAll();
			for (const sp of padPrims) {
				const p = sp as any;
				const padArr = stateField(p, 'pad', 'Pad');
				if (Array.isArray(padArr)) {
					const px = finiteNum(p.x, viaStateCall(p, 'getState_X')) ?? 0;
					const py = finiteNum(p.y, viaStateCall(p, 'getState_Y')) ?? 0;
					const holeArr = stateField(p, 'hole', 'Hole');
					const key = `${px.toFixed(2)},${py.toFixed(2)}`;
					this.padShapeCache.set(key, {
						pad: padArr,
						hole: Array.isArray(holeArr) ? holeArr : null,
						rotation: finiteNum(p.rotation, viaStateCall(p, 'getState_Rotation')) ?? 0,
						holeRotation: finiteNum(p.holeRotation, viaStateCall(p, 'getState_HoleRotation')) ?? 0,
					});
				}
			}
		} catch { /* 形状缓存失败则用默认圆 */ }
	}

	/**
	 * 拉紧已有布线（独立菜单命令）：对当前 PCB 上所有已布网络做
	 * 真拉紧（可视图逐边重解）+ 切线圆角圆润，然后回写画布。
	 * J/H 委托布线完成后也复用它（onlyNets=已布网络）做拉紧/圆润，
	 * 与 RRouter 的逐网规划/画布写入路径分开。
	 */
	/** 拉紧在收集阶段被停止/关闭时的空结果 */
	private tightenCancelledSummary(nets: number): {
		nets: number; changed: number; savedMil: number; total: number; failed: number;
		aborted: boolean; verified: number; issues: CopperIssue[]; message: string; cancelled: boolean;
		segments?: number; vias?: number;
	} {
		return {
			nets, changed: 0, savedMil: 0, total: 0, failed: 0,
			aborted: false, verified: 0, issues: [], message: '拉紧已停止（尚未写入）', cancelled: true,
		};
	}

	public async tightenExistingRouting(opts?: TightenOptions): Promise<{
		nets: number; changed: number; savedMil: number; total: number;
		/** 回写失败的段数 */
		failed: number;
		/** 因回写失败而中止 */
		aborted: boolean;
		/** 写后现读校验通过的段数 */
		verified: number;
		/** 失败后未能恢复的差异 + 结束核对发现的画布与模型差异（缺铜/多余铜，各带一个坐标） */
		issues: CopperIssue[];
		/** 终态汇报文案（已按「段」口径如实汇报） */
		message: string;
		/** 用户取消（停止）；中止（aborted）优先于取消 */
		cancelled: boolean;
		/** 拉紧后目标网络的模型中导线图元数（J/H 委托后统计用） */
		segments?: number;
		/** 拉紧后目标网络的过孔数 */
		vias?: number;
		/** 拉紧后 DRC 违规总数（null = 未检查/检查失败；用户取消的批次不检查） */
		drcViolations?: number | null;
	}> {
		if (!opts?.preserveCancel) this.shouldCancel = false;
		this.tightening = true;
		const rawProgress = this.onProgress;
		const emitProgress = (p: RoutingProgress): void => {
			if (!rawProgress) return;
			if (!opts?.nestedProgress) { rawProgress(p); return; }
			const pct = Math.max(0, Math.min(100, Number(p.percentage) || 0));
			rawProgress({ ...p, percentage: 90 + Math.round(pct * 0.10) });
		};
		// 主线程不做求解（2026-12-27 起无 Worker 直接报错，避免同步 WASM 卡死界面）；
		// 这里只重置主线程侧默认注入点，求解策略由 Worker 的 init-wasm 握手设定。
		setPathSolver(null);
		try {
			const onlyNets = opts?.onlyNets;
			emitProgress({ stage: '读取规则', percentage: 5, message: '正在读取 DRC 规则与画布几何...' });
			// 用板子真实规则；每段回写用其真实线宽（见 splitRunByWidth），不再强制 10mil
			const drc = await fetchDRCRules(this.onLog);
			const _tp0 = Date.now();
			let padMap: Map<string, EnginePad[]>;
			let allPads: EnginePad[];
			if (opts?.padMap && opts?.allPads) {
				// 布线后处理：复用路由前已读好的焊盘（避免重复逐网 getAllPrimitivesByNet）
				padMap = opts.padMap;
				allPads = opts.allPads;
			} else {
				await this.cachePadShapes();
				const loaded = await this.collectPads();
				padMap = loaded.padMap;
				allPads = loaded.allPads;
			}
			this.ioTiming.padMs += Date.now() - _tp0;
			if (!padMap.size) throw new Error('当前 PCB 没有网络');

			const lines = ((await eda.pcb_PrimitiveLine.getAll()) ?? []).map(normalizeLineObj);
			const arcs = ((await eda.pcb_PrimitiveArc.getAll()) ?? []).map(normalizeArcObj);
			const viaPrims = (await eda.pcb_PrimitiveVia.getAll()) ?? [];
			// 只有铜层（1/2）上带网络的线/弧才是「走线」；其余层不拉紧
			const isCu = (ly: number): boolean => ly === 1 || ly === 2;
			const byNet = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();
			// 已转成 run / track 精确表示的画布图元 id；只有这些才从静态世界里排除
			const represented = new RepresentedSet();
			// 带网络但不属于任何 run 的走线（网络没有焊盘/被跳过），作为 tracks 随消息发给 Worker
			const looseTracks: TightenTrack[] = [];
			const toTrack = (net: string, layer: number, width: number, prim: RenderedPrim): TightenTrack =>
				({ net, layer, width, prim });
			// 线宽统一口径（与回写现读 readNetCopper 相同）：lineWidth 读成 0/缺失时取 maxTraceWidth(drc)
			const trackWidth = (raw: unknown): number => widthOrDefault(raw, maxTraceWidth(drc));
			for (const l of lines as any[]) {
				const net = String(l.net ?? '');
				const layer: number = l.layer ?? l.layerId ?? 1;
				if (!net || !isCu(layer)) continue;
				// 只处理目标网络（J/H 后处理只拉紧已布网）；其余网的走线不登记 represented，
				// 留在 baseWorld 里作为静态障碍，画布原样不动
				if (onlyNets && !onlyNets.has(net)) continue;
				// 坐标无效的线转不成引擎图元：不登记为「已精确表示」，留在 baseWorld 里当障碍
				if (!lineEndpointsUsable(l)) continue;
				const prim = {
					kind: 'line', net, layer,
					x1: l.startX ?? l.x, y1: l.startY ?? l.y, x2: l.endX, y2: l.endY,
				} as RenderedPrim;
				represented.add('line', l.primitiveId);
				if (!padMap.has(net)) { looseTracks.push(toTrack(net, layer, trackWidth(l.lineWidth), prim)); continue; }
				const e = byNet.get(net) ?? { prims: [], vias: [] };
				(prim as any).__id = String(l.primitiveId ?? '');
				(prim as any).__width = trackWidth(l.lineWidth);
				e.prims.push(prim);
				byNet.set(net, e);
			}
			for (const a of arcs as any[]) {
				const net = String(a.net ?? '');
				const layer: number = a.layer ?? a.layerId ?? 1;
				if (!net || !isCu(layer)) continue;
				if (onlyNets && !onlyNets.has(net)) continue;
				// 读回扫角为 0 的弧（真机 |arcAngle| < 0.05° 读回即 0）按端点间直线处理，不能从 run 链上丢掉
				const prim = canvasArcToRendered(a, net);
				// 转换失败的弧不登记：留在 baseWorld 里当静态障碍（不能从世界里消失）
				if (!prim) continue;
				represented.add('arc', a.primitiveId);
				if (!padMap.has(net)) { looseTracks.push(toTrack(net, layer, trackWidth(a.lineWidth), prim)); continue; }
				const e = byNet.get(net) ?? { prims: [], vias: [] };
				(prim as any).__id = String(a.primitiveId ?? '');
				(prim as any).__width = trackWidth(a.lineWidth);
				e.prims.push(prim);
				byNet.set(net, e);
			}
			// 全板过孔（含无网络/网络被跳过的）：静态世界不再收过孔，统一经 vias 字段发送
			const allVias: PlannedVia[] = [];
			for (const raw of viaPrims as any[]) {
				const v = normalizeViaObj(raw);
				const { x, y } = v;
				if (x === undefined || y === undefined) continue;
				const net = v.net;
				const via: PlannedVia = {
					net, x, y,
					dia: v.diameter || 24,
					hole: v.holeDiameter || 12,
				};
				allVias.push(via);
				if (net && padMap.has(net) && (!onlyNets || onlyNets.has(net))) {
					const e = byNet.get(net) ?? { prims: [], vias: [] };
					e.vias.push(via);
					byNet.set(net, e);
				}
			}
			const targetViaCount = onlyNets
				? allVias.filter(v => !!v.net && onlyNets.has(v.net)).length
				: allVias.length;
			const entries = [...byNet.entries()].map(([name, e]) => ({ name, ...e })).filter(e => e.prims.length);
			if (!entries.length) throw new Error('画布上没有可拉紧的走线');
			if (this.shouldCancel) return this.tightenCancelledSummary(entries.length);

			emitProgress({ stage: '收集世界', percentage: 25, message: `收集静态世界与 ${entries.length} 个网络的走线...` });
			// 静态世界不含「已精确表示」的带网络铜层走线（run / tracks 字段）与过孔；
			// 没转换成功的图元（无效弧/线、折线不足两点等）仍留在 baseWorld 里当障碍
			looseTracks.push(...(await this.collectPolylineTracks(drc, represented, onlyNets)));
			const baseWorld = await this.collectStaticObstacles(drc, true, represented);

			// ── 切成「连续导线段」（分支点/过孔为边界），再按线宽变化处拆开 ──
			const splitEngine = new PlanningEngine();
			splitEngine.initTightenWorld(drc, allPads, [], Object.fromEntries(this.padShapeCache));
			const runs: TightenRunUnit[] = [];
			const widthOf = (p: RenderedPrim): number => trackWidth((p as any).__width);
			for (const e of entries) {
				for (const seg of splitEngine.splitRunsForTighten(e.prims, e.vias)) {
					for (const piece of splitRunByWidth(seg, widthOf)) {
						const ids = piece.prims.map(p => String((p as any).__id ?? '')).filter(x => !!x);
						runs.push({
							id: runs.length, net: e.name, layer: piece.layer, width: piece.width,
							prims: piece.prims, a: piece.a, b: piece.b, ids,
							origLen: renderedLength(piece.prims),
						});
					}
				}
			}
			if (!runs.length) throw new Error('没有可拉紧的连续导线段');
			// 兜底：切段若丢了某些带 id 的图元，它们既不在 run 也不在静态世界里，
			// 会从世界中凭空消失；改作只读 tracks 发给 Worker
			const runIds = new Set(runs.flatMap(r => r.ids));
			// 有 run 的网里不属于任何 run 的线/弧：回写时作为该网的只读模型铜（必须保住、核对时计入）
			const statics: StaticCopper[] = [];
			for (const e of entries) {
				for (const p of e.prims) {
					const id = String((p as any).__id ?? '');
					if (id && !runIds.has(id)) {
						const w = trackWidth((p as any).__width);
						looseTracks.push(toTrack(e.name, p.layer, w, p));
						statics.push({ net: e.name, layer: p.layer, width: w, prim: p });
					}
				}
			}
			const total = runs.length;

			// ── 回写：现读按几何匹配 → 先删旧 → 建新 → 现读校验，失败恢复原走线；消息严格按到达顺序串行处理 ──
			// 【仅测试用】故障注入钩子（bench/tighten-e2e 真机端到端用来验证失败恢复）：
			// 设置 (globalThis as any).__RB_TIGHTEN_FAULT__ = { createFailAt: n } 时，本次拉紧的第 n 次 create 调用
			// （从 1 计，含恢复原走线时的创建）抛 Error('fault injection')。生产环境不会设置该全局，未设置时无任何影响；
			// 项目没有可用的构建期开关（esbuild 配置未定义 define 标志），所以只在这里注明，不做编译期裁剪。
			let createCount = 0;
			const faultCheck = (): void => {
				createCount++;
				const fault = (globalThis as any).__RB_TIGHTEN_FAULT__;
				if (fault && Number(fault.createFailAt) === createCount) throw new Error('fault injection');
			};
			const api: WritebackApi = {
				createLine: async (net, layer, sx, sy, ex, ey, width) => {
					faultCheck();
					return primitiveIdOf(await eda.pcb_PrimitiveLine.create(net, layer, sx, sy, ex, ey, width, false));
				},
				createArc: async (net, layer, sx, sy, ex, ey, deg, width) => {
					faultCheck();
					return primitiveIdOf(await eda.pcb_PrimitiveArc.create(net, layer, sx, sy, ex, ey, deg, width));
				},
				deleteLines: (ids) => this.deleteExisting('pcb_PrimitiveLine', ids),
				deleteArcs: (ids) => this.deleteExisting('pcb_PrimitiveArc', ids),
				// getAll(net) 按网过滤：真机 4.1.99 上观察到的行为（e2e 按网读、得到的就是该网图元，≈14ms），非文档保证；
				// readNetCopper 会再按 net 字段过滤一遍兜底（客户端若忽略参数返回全板，结果仍正确，只是更慢）
				listLines: async (net) => ((await eda.pcb_PrimitiveLine.getAll(net)) ?? []).map(normalizeLineObj).filter((x: any) => x.net === net),
				listArcs: async (net) => ((await eda.pcb_PrimitiveArc.getAll(net)) ?? []).map(normalizeArcObj).filter((x: any) => x.net === net),
				// 过孔（阶段 1.5 挪孔）：create(net,x,y,hole,dia)；getAll 不带参数现读后按 net 过滤（不确定 via 的 getAll 是否支持按网过滤）
				createVia: async (net, x, y, hole, dia) => {
					faultCheck();
					return primitiveIdOf(await eda.pcb_PrimitiveVia.create(net, x, y, hole, dia));
				},
				deleteVias: (ids) => this.deleteExisting('pcb_PrimitiveVia', ids),
				listVias: async (net) => ((await eda.pcb_PrimitiveVia.getAll()) ?? [])
					.map((x: any) => normalizeViaObj(x))
					.filter(v => v.net === net && v.x !== undefined && v.y !== undefined),
				// 官方 modify 优先（原地改 x/y，保留 id/网络/尺寸；真机 4.1.99+ 提供）
				modifyVia: async (id, x, y) => {
					const api: any = (eda as any)?.pcb_PrimitiveVia;
					if (typeof api?.modify !== 'function') return false;
					await api.modify(id, { x, y });
					return true;
				},
				isBrowser: isBrowserRuntime(),
			};
			// 第一次回写失败即中止整个拉紧（见 TightenWriteback）：终止 Worker / 让回退任务退出
			let session: { halt(): void } | null = null;
			const wb = new TightenWriteback(api, runs.map((r): WbRunState => ({
				id: r.id, net: r.net, layer: r.layer, width: r.width, prims: r.prims, origLen: r.origLen,
			})), this.onLog, () => { session?.halt(); }, statics, maxTraceWidth(drc));
			const queue = new SerialQueue();
			const reportProgress = (message: string): void => {
				emitProgress({
					stage: '逐段拉紧', percentage: 30 + Math.round((wb.done / total) * 65),
					message, done: wb.done, total, changed: wb.adopted, savedMil: wb.savedMil,
				});
			};

			emitProgress({
				stage: '逐段拉紧', percentage: 30,
				message: `共 ${total} 个连续导线段，按可回收余量排序处理...`,
				done: 0, total, changed: 0, savedMil: 0,
			});

			const jobMsg = {
				type: 'tighten' as const, drc, allPads, baseWorld,
				padShapes: Object.fromEntries(this.padShapeCache),
				vias: allVias, tracks: looseTracks,
				runs: runs.map(r => ({ id: r.id, net: r.net, layer: r.layer, width: r.width, a: r.a, b: r.b, prims: r.prims })),
			};

			// 多条一起拉紧：Worker 连续发来的 tightenRun/tightenBatch 先攒在
			// pendingRunMsgs，串行队列的下一个任务一次性 applyBatch 全部回写；
			// 主线程写上一批期间新到的段自动并入下一批，同网同层同宽合并现读/校验。
			const pendingRunMsgs: any[] = [];
			let batchScheduled = false;
			const scheduleBatchFlush = (): void => {
				if (batchScheduled || wb.halted) return;
				batchScheduled = true;
				void queue.push(async () => {
					batchScheduled = false;
					const items = pendingRunMsgs.splice(0, pendingRunMsgs.length);
					if (!items.length || wb.halted) return;
					const beforeDone = wb.done;
					// 整批放进一个 EDA 命令组：组内先删旧再建新，commit 时一次提交生效。
					// 之前逐网直接删/建（每段多次 await RPC），主线程在 await 间让出，
					// 画布会一批批逐段重绘，观感上仍像「一条条拉紧」。
					const out = await this.withCommandGroup(
						`RRouter 拉紧 ${items.length} 条线段`,
						() => wb.applyBatch(items),
					);
					if (out.ignored) return;
					const applied = out.appliedCount ?? 0;
					const rbTail = out.rolledBack ? '，回写失败' : '';
					if (items.length > 1) {
						if (wb.done > beforeDone || applied > 0 || out.rolledBack) {
							reportProgress(`同时拉紧 ${items.length} 条线段（采纳 ${applied}）${wb.done}/${total}${rbTail}`);
						}
					} else {
						const m = items[0];
						const name = runs[m.id]?.net ?? m.net ?? '';
						reportProgress(`${name} ${wb.done}/${total}（${Number(m.newLen ?? m.oldLen ?? 0).toFixed(0)}mil${rbTail}）`);
					}
					if (!wb.halted) await breathe();
				});
			};
			/** 处理一条 Worker / 回退任务的事件；入串行队列，保证按到达顺序逐条回写 */
			const handle = (m: any): void => {
				if (!m) return;
				if (m.type === 'tightenRun') {
					if (wb.halted) return;   // 已中止：不再入队
					pendingRunMsgs.push(m);
					scheduleBatchFlush();
				} else if (m.type === 'tightenBatch') {
					if (wb.halted) return;
					const items = Array.isArray(m.items) ? m.items : [];
					if (!items.length) return;
					for (const it of items) pendingRunMsgs.push(it);
					scheduleBatchFlush();
				} else if (m.type === 'viaMove') {
					if (wb.halted) return;
					void queue.push(async () => {
						const out = await wb.applyViaMove(m);
						if (out.ignored) return;
						if (out.applied) {
							reportProgress(`过孔 ${m.net}：(${Number(m.oldX).toFixed(1)},${Number(m.oldY).toFixed(1)}) → (${Number(m.x).toFixed(1)},${Number(m.y).toFixed(1)})`);
						} else if (out.reason) {
							this.onLog?.(`过孔移动未采纳（${m.net}）：${out.reason}`, 'warn');
						}
						if (!wb.halted) await breathe();
					});
				} else if (m.type === 'netRewrite') {
					if (wb.halted) return;
					void queue.push(async () => {
						const out = await wb.applyNetRewrite(m);
						if (out.ignored) return;
						if (out.applied) {
							reportProgress(`整网重布 ${m.net}：${Number(m.oldLen ?? 0).toFixed(0)} → ${Number(m.newLen ?? 0).toFixed(0)}mil`);
						}
						if (!wb.halted) await breathe();
					});
				} else if (m.type === 'log') {
					// Worker 运行日志（含 WASM 求解器状态/首个求解/统计）→ 宿主 onLog（console + 日志面板）
					this.onLog?.(m.message, m.level);
				} else if (m.type === 'tightenDone') {
					this.onLog?.(
						`重解阶段：尝试 ${m.solveAttempts ?? 0} 段，采纳 ${m.solved ?? 0} 段，整网重布 ${m.rewritten ?? 0} 网，耗时 ${m.solveMs ?? 0}ms`,
						'info',
					);
					// 收尾由 startWorkerSession 排在所有已到达消息之后
				}
			};

			// ── 求解在 Worker（不卡主线程）；主线程只做写入/刷新 ──
			// 关闭弹窗/停止可能发生在读取几何期间：不再创建 Worker / WASM 实例
			if (this.shouldCancel) return this.tightenCancelledSummary(entries.length);
			const worker = this.acquireWorker();
			if (worker) {
				this.tightenWorker = worker;
				// WASM 求解内核：首次使用时握手（已握手过的同一个 Worker 直接跳过）
				await this.tryInitWasm(worker);
				if (this.worker !== worker) {
					// 握手超时/Worker 出错已被丢弃：不回退主线程同步求解（会卡死编辑器）
					this.tightenWorker = null;
					this.tightenCancel = null;
					throw new Error('规划 Worker 无响应（握手超时或 Worker 出错），已中止拉紧');
				} else {
					const ws = startWorkerSession(worker as any, queue, jobMsg, handle, {
						// 独立菜单：完成后 terminate（EDA 每次菜单调用可能重建扩展模块，遗留 Worker
						// 无法被后续实例复用，只会泄漏）。route() 内后处理传 keepWorker=true 复用常驻实例。
						keepAlive: !!opts?.keepWorker,
						onTerminate: () => {
							this.tightenWorker = null;
							this.tightenCancel = null;
							if (this.worker === worker) { this.worker = null; this.wasmWorker = null; }
						},
					});
					session = ws;
					// 取消：Worker 已被 cancel() 终止；等已入队的回写落盘再返回
					this.tightenCancel = () => ws.cancel();
					// Worker 出错：startWorkerSession 等写入队列排空后才 reject，
					// 保证本方法返回（tightening 复位）时画布已不再被写
					await ws.done;
					this.tightenWorker = null;
					this.tightenCancel = null;
				}
			} else {
				// Worker 创建失败/环境不支持：不回退主线程同步求解（会卡死编辑器）
				throw new Error('无法创建规划 Worker（当前环境不支持或创建失败），已中止拉紧');
			}
			await queue.idle();

			// 结束核对：写过的每个网现读一次，画布 ≠ 模型的地方（缺铜/多余铜）如实上报
			emitProgress({ stage: '核对画布', percentage: 97, message: `核对 ${wb.touchedNets().length} 个已写入网络...` });
			const auditIssues = await wb.audit();
			const cancelled = this.shouldCancel;
			const sum = wb.summary();
			const report = formatTightenReport(sum, cancelled);
			// 拉紧后重新跑 EDA DRC：布线后处理（J/H）的进度窗 DRC 统计与独立菜单的结果
			// 都必须反映拉紧后的真实画布（之前 J/H 只在拉紧前检查过一次，拉紧写坏的
			// 交叉会被旧值 0 掩盖；2026-12-27 P8/P10 实测踩中）。
			let drcViolations: number | null = null;
			if (!cancelled) {
				emitProgress({ stage: '检查 DRC', percentage: 98, message: '拉紧后 DRC 检查...' });
				try {
					drcViolations = countDrcViolations(await eda.pcb_Drc.check(true, false, true));
				} catch {
					drcViolations = null;
				}
				if (drcViolations === null) {
					this.onLog?.('拉紧后 DRC 检查失败：无法读取检查结果', 'warn');
				} else if (drcViolations > 0) {
					this.onLog?.(`拉紧后 DRC 检查：发现 ${drcViolations} 个违规`, 'warn');
				} else {
					this.onLog?.('拉紧后 DRC 检查通过（0 违规）', 'info');
				}
			}
			const finalMessage = drcViolations && drcViolations > 0
				? `${report.message}；拉紧后 DRC 违规 ${drcViolations}`
				: report.message;
			if (sum.rollbacks) this.onLog?.(`有 ${sum.rollbacks} 次回写失败（失败段保持旧走线原样）`, 'warn');
			this.onLog?.(finalMessage, drcViolations && drcViolations > 0 ? 'warn' : report.level);
			emitProgress({
				stage: report.stage, percentage: 100, message: finalMessage,
				done: sum.done, total: sum.total, changed: sum.adopted, savedMil: sum.savedMil,
			});
			return {
				nets: entries.length, changed: sum.adopted, savedMil: sum.savedMil, total: sum.total,
				failed: sum.failed, aborted: sum.halted, verified: sum.verified,
				// 未恢复差异与结束核对常指同一处：去重后再汇报（中止时其它网的核对差异照常保留）
				issues: mergeIssues(sum.unrestored, auditIssues), message: finalMessage,
				cancelled,
				segments: wb.modelPrimCount(), vias: targetViaCount,
				drcViolations,
			};
		} finally {
			this.tightening = false;
		}
	}

	/** 带网络的折线走线（铜层 1/2）→ tracks 条目（逐段一条线），静态世界不再收它们 */
	private async collectPolylineTracks(drc: DRCRules, represented: RepresentedSet, onlyNets?: Set<string>): Promise<TightenTrack[]> {
		const out: TightenTrack[] = [];
		try {
			const polylines = ((await eda.pcb_PrimitivePolyline.getAll()) ?? []).map(normalizePolylineObj);
			for (const pl of polylines as any[]) {
				const layer: number = pl.layerId ?? pl.layer ?? 1;
				const net: string = pl.net ?? '';
				if (!net || (layer !== 1 && layer !== 2)) continue;
				if (onlyNets && !onlyNets.has(net)) continue;
				const width = Number(pl.lineWidth) || maxTraceWidth(drc);
				const pts = parsePolygonPath(pl.polygon?.polygon ?? pl.polygon ?? []);
				// 至少发出一条 track 才登记为「已精确表示」；不足两点的留在 baseWorld
				if (pts.length >= 2) represented.add('polyline', pl.primitiveId);
				for (let i = 0; i + 1 < pts.length; i++) {
					out.push({
						net, layer, width,
						prim: { kind: 'line', net, layer, x1: pts[i].x, y1: pts[i].y, x2: pts[i + 1].x, y2: pts[i + 1].y },
					});
				}
			}
		} catch { /* 折线读取失败：少一批只读障碍，不阻断拉紧 */ }
		return out;
	}

	private async collectPads(): Promise<{
		padMap: Map<string, EnginePad[]>;
		allPads: EnginePad[];
	}> {
		const allNets = await eda.pcb_Net.getAllNetsName();
		if (!allNets || allNets.length === 0) {
			throw new Error('未找到任何网络，请确保 PCB 包含网络连接');
		}
		this.onLog?.(`找到 ${allNets.length} 个网络`, 'info');

		const padMap = new Map<string, EnginePad[]>();
		const allPads: EnginePad[] = [];

		for (const netName of allNets) {
			// 瞬时失败重试一次：getAllPrimitivesByNet 在文档忙时可能返回空/抛错，
			// 静默 continue 会让整个网的焊盘对路由器隐形 —— 走线/过孔直接压上
			// 去（case12 E2E 实测 D- 底层线压 GND 通孔焊盘 USB2_14，minDistance=0，
			// 离线永不复现 = 只有 E2E 实时采集才会踩中）。
			let primitives: any[] | null = null;
			for (let attempt = 0; attempt < 2; attempt++) {
				try { primitives = await eda.pcb_Net.getAllPrimitivesByNet(netName); } catch { primitives = null; }
				if (primitives && primitives.length) break;
				if (attempt === 0) await new Promise(r => setTimeout(r, 120));
			}
			if (!primitives || primitives.length === 0) {
				this.onLog?.(`网络 ${netName} 焊盘枚举为空（API 瞬时失败？重试后仍空）——该网焊盘对本轮隐形`, 'warn');
				continue;
			}

				const netPads: EnginePad[] = [];
				for (const prim of primitives) {
					const p = prim as any;
					// type: 1 = SMD 焊盘，2 = 通孔焊盘（旧实现只收 1，TH 焊盘对路由器隐形 ——
					// 实测走线穿过 RST 通孔焊盘 0.2mil，EDA DRC 报 TH Pad to Track）
					// getAllPrimitivesByNet 还会返回本网走线/弧/过孔（pcbItemPrimitiveType = Track/ArcTrack/Via，
					// 线的 type 为 undefined），旧过滤让它们全变成幻影焊盘——只收真正的焊盘
					if (!isNetPadEntry(p)) continue;
					const x: number = p.center?.x ?? p.x ?? p.startX ?? 0;
					const y: number = p.center?.y ?? p.y ?? p.startY ?? 0;
					if (x === 0 && y === 0 && !p.center) continue;
					const id: string = p.globalIndex || p.uuid || `${netName}_${allPads.length}`;

					// 焊盘形状：pcb_Net.getAllPrimitivesByNet 的原语没有 pad/hole 字段，
					// 但带 defaultPadShapeAspect/holeAspect（[形状, 宽, 高]，单位与坐标一致），
					// 取不到时再靠 pcb_PrimitivePad.getAll 的位置缓存兜底。
					const padShape = p.pad ?? p.defaultPadShapeAspect ?? [];
					let wMil = 0, hMil = 0;
					if (Array.isArray(padShape) && padShape.length >= 3) {
						wMil = padShape[1] ?? 0;
						hMil = padShape[2] ?? 0;
					}
					const hole = p.hole ?? p.holeAspect ?? [];
					const holeMil = Array.isArray(hole) && hole.length >= 2 ? (hole[1] ?? 0) : 0;
					// 形状缺失回退：优先用焊盘形状缓存（同坐标 / 2mil 邻近），
					// 盲猜 32×34mil 在 0.5mm 间距引脚排里会让相邻焊盘障碍圈互相
					// 吞没、封死所有端点（实测整板 0 布通）
					if (wMil === 0 && hMil === 0) {
						const keyOfPad = `${x.toFixed(2)},${y.toFixed(2)}`;
						const cached = this.padShapeCache.get(keyOfPad);
						let shape: any[] | null = cached?.pad ?? null;
						if (!Array.isArray(shape)) {
							let bd = 2;
							for (const [k, v] of this.padShapeCache) {
								const [kx, ky] = k.split(',').map(Number);
								const dd = Math.hypot(kx - x, ky - y);
								if (dd < bd) { bd = dd; shape = v.pad; }
							}
						}
						if (Array.isArray(shape) && shape.length >= 3) {
							wMil = shape[1] ?? 0;
							hMil = shape[2] ?? 0;
						}
					}
					if (wMil === 0 && hMil === 0) { wMil = 32; hMil = 34; }

					const rawLayer: number = p.layerId ?? p.layer ?? 1;
					// 通孔焊盘：有钻孔，或层号为 12（多层贯穿）。只看钻孔会把
					// getAllPrimitivesByNet 里缺 hole 字段的 TH 焊盘误判成 SMD，
					// 进而被下面的强制改层压成顶层——底层从此对它不设防，
					// 过孔兜底也把它当顶层 SMD 处理（多打一个过孔）。
					let padType: 'th' | 'smd' | 'via' = 'smd';
					if (holeMil > 0 || rawLayer === 12) padType = 'th';
					else if (p.isVia || p.type === 'via') padType = 'via';

					let layer: number = rawLayer;
					if (padType === 'smd' && (rawLayer === 12 || rawLayer > 2)) layer = 1;

					const padRadius = Math.max(wMil / 2, hMil / 2, holeMil / 2);
					const bodyRadius = Math.max(Math.min(wMil, hMil) / 2, holeMil / 2);
					const info: EnginePad = {
						x, y, net: netName, id, layer,
						padType, holeDiameter: holeMil,
						radius: padRadius,
						bodyRadius,
						index: allPads.length,
					};
					allPads.push(info);
					netPads.push(info);
				}

				if (netPads.length >= 1) padMap.set(netName, netPads);
				// 采集期诊断：定位「按网枚举确定性丢 pad」（case9 P02 的
				// e189e13 每次 E2E 都丢 —— MST 退化为 pad1-pad3 直连）
				if ((globalThis as any).__RB_PAD_DEBUG__ && /^P0[012]$/.test(netName)) {
					const types: Record<string, number> = {};
					for (const prim of primitives) {
						const t = String((prim as any).type ?? (prim as any).pcbItemPrimitiveType ?? '?');
						types[t] = (types[t] ?? 0) + 1;
					}
					this.onLog?.(`[pad-debug] ${netName}: 原语 ${primitives.length}，type 分布 ${JSON.stringify(types)}，收 pad ${netPads.length}（@${netPads.map(p => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(' ')}）`, 'info');
				}
		}

		// 无网络焊盘（NC 脚、安装孔、屏蔽框脚、半孔工艺脚……）不是可布线对象，
		// 但铜皮真实存在：EDA 的 DRC 照查间距，走线/过孔压上去就是 0mil 违规
		//（实测 FPC 空脚、电流表 U2 NC 脚十余处 min=0.0mil）。上面的
		// getAllPrimitivesByNet 按网络枚举永远拿不到它们，这里从
		// pcb_PrimitivePad.getAll() 补齐：只进 allPads 当障碍（net=''），
		// 不进 padMap（无网络不可布线）。
		try {
			const seenNetless = new Set(allPads.map(p => `${p.x.toFixed(2)},${p.y.toFixed(2)}`));
			const padPrims = await eda.pcb_PrimitivePad.getAll();
			// 按网络枚举收集到的焊盘位置集（用于补漏比对）
			const seenNetted = new Set(allPads.filter(p => p.net).map(p => `${p.x.toFixed(2)},${p.y.toFixed(2)}`));
			let netlessAdded = 0;
			let nettedPatched = 0;
			for (const sp of padPrims) {
				const p = sp as any;
				const padArr = stateField(p, 'pad', 'Pad');
				const holeArr = stateField(p, 'hole', 'Hole');
				const layerRaw = stateField(p, 'layer', 'Layer') ?? stateField(p, 'layerId', 'Layer') ?? 1;
				const netRaw = stateField(p, 'net', 'Net');
				const net: string = netRaw ?? p.netName ?? '';
				const x: number = finiteNum(p.x, viaStateCall(p, 'getState_X'), p.center?.x) ?? 0;
				const y: number = finiteNum(p.y, viaStateCall(p, 'getState_Y'), p.center?.y) ?? 0;
				if (!x && !y) continue;
				const key = `${x.toFixed(2)},${y.toFixed(2)}`;
				if (!net) {
					if (seenNetless.has(key)) continue;
					seenNetless.add(key);
					const padShape = Array.isArray(padArr) ? padArr : [];
					let wMil = padShape.length >= 3 ? (padShape[1] ?? 0) : 0;
					let hMil = padShape.length >= 3 ? (padShape[2] ?? 0) : 0;
					const hole = holeArr;
					const holeMil = Array.isArray(hole) && hole.length >= 2 ? (hole[1] ?? 0) : 0;
					if (wMil === 0 && hMil === 0) { wMil = 32; hMil = 34; }
					const rawLayer: number = Number(layerRaw) || 1;
					// TH 判定只认 layer 12：层 1/2 SMD 带封装库干扰小孔（如 LQFP 的
					// hole=8.5mil 假孔）不是通孔，误判会把它挤出 SMD 出线候选名单
					let padType: 'th' | 'smd' | 'via' = 'smd';
					if (rawLayer === 12) padType = 'th';
					else if (p.isVia || p.type === 'via') padType = 'via';
					let layer: number = rawLayer;
					if (padType === 'smd' && (rawLayer === 12 || rawLayer > 2)) layer = 1;
					allPads.push({
						x, y, net: '', id: p.globalIndex || p.uuid || `netless_${allPads.length}`,
						layer, padType, holeDiameter: holeMil,
						radius: Math.max(wMil / 2, hMil / 2, holeMil / 2),
						bodyRadius: Math.max(Math.min(wMil, hMil) / 2, holeMil / 2),
						rotation: finiteNum(p.rotation, viaStateCall(p, 'getState_Rotation')) ?? 0,
						index: allPads.length,
					});
					netlessAdded++;
					continue;
				}
				// 有网焊盘不做全局枚举补漏：两个枚举源的位置字段/精度不同，
				// toFixed(2) key 对不齐时会加入**重复焊盘**（case12 实测
				// 73→69）。P02 的 pad 丢失已证伪为采集问题（采集期三 pad
				// 齐全），真凶在布线后的几何改写，由终审兜底。
				if (seenNetted.has(key) || net) continue;
				seenNetted.add(key);
				const padShape2 = Array.isArray(padArr) ? padArr : [];
				let w2 = padShape2.length >= 3 ? (padShape2[1] ?? 0) : 0;
				let h2 = padShape2.length >= 3 ? (padShape2[2] ?? 0) : 0;
				const hole2 = holeArr;
				const holeMil2 = Array.isArray(hole2) && hole2.length >= 2 ? (hole2[1] ?? 0) : 0;
				if (w2 === 0 && h2 === 0) { w2 = 32; h2 = 34; }
				const rawLayer2: number = Number(layerRaw) || 1;
				let padType2: 'th' | 'smd' | 'via' = 'smd';
				if (holeMil2 > 0 || rawLayer2 === 12) padType2 = 'th';
				else if (p.isVia || p.type === 'via') padType2 = 'via';
				let layer2: number = rawLayer2;
				if (padType2 === 'smd' && (rawLayer2 === 12 || rawLayer2 > 2)) layer2 = 1;
				const info: EnginePad = {
					x, y, net, id: p.globalIndex || p.uuid || `${net}_patch_${allPads.length}`,
					layer: layer2, padType: padType2, holeDiameter: holeMil2,
					radius: Math.max(w2 / 2, h2 / 2, holeMil2 / 2),
					bodyRadius: Math.max(Math.min(w2, h2) / 2, holeMil2 / 2),
					rotation: p.rotation ?? 0,
					index: allPads.length,
				};
				allPads.push(info);
				const arr = padMap.get(net) ?? [];
				arr.push(info);
				padMap.set(net, arr);
				nettedPatched++;
				if ((globalThis as any).__RB_PAD_DEBUG__) {
					this.onLog?.(`[pad-debug] 补漏 ${net} @(${x.toFixed(2)},${y.toFixed(2)}) type=${p.type} primType=${p.pcbItemPrimitiveType} pad=${JSON.stringify(p.pad ?? null)}`, 'info');
				}
			}
			if (netlessAdded) {
				this.onLog?.(`补充 ${netlessAdded} 个无网络焊盘作为障碍（NC 脚/安装孔等，DRC 照查间距）`, 'info');
			}
			if (nettedPatched) {
				this.onLog?.(`焊盘补漏：${nettedPatched} 个有网焊盘被按网络枚举瞬时漏收，已从全局枚举补齐`, 'warn');
			}
		} catch (err) {
			console.warn('[RRouter] 无网络焊盘收集失败:', err);
		}

		this.onLog?.(`解析完成：${allPads.length} 个焊盘，${padMap.size} 个可布线网络`, 'info');
		return { padMap, allPads };
	}

	/**
	 * 探测板子的铜层数：单面板不能往底层（layer 2）出图。
	 *
	 * `getAllLayers()` 会把**停用的内层**也返回（16 铜层板可能返回 34 个 SIGNAL），
	 * 真正在用的铜层要按 `layerStatus === 1` 过滤。
	 * API 为 BETA，取不到时按双面板处理（保持历史行为）。
	 */
	private async detectCopperLayers(): Promise<number> {
		try {
			const layers = await eda.pcb_Layer.getAllLayers();
			if (Array.isArray(layers)) {
				const copper = layers.filter(l =>
					l?.type === 'SIGNAL' && (l as any).layerStatus === 1);
				if (copper.length >= 1) {
					this.onLog?.(`铜层数：${copper.length}`, 'info');
					return copper.length;
				}
			}
		} catch (err) {
			this.onLog?.('无法读取铜层数，按双面板处理', 'info');
		}
		return 2;
	}

	/**
	 * 参数弹窗打开时读取板级信息：可用铜层与可布线网络清单。
	 *
	 * 只做只读枚举，不修改画布；取不到时退回「顶层 + 底层」的保守清单。
	 */
	async inspectBoard(): Promise<BoardInspection> {
		let layers: BoardInspection['layers'] = [
			{ id: 1, name: '顶层 F.Cu', available: true },
			{ id: 2, name: '底层 B.Cu', available: true },
		];
		try {
			const all = await eda.pcb_Layer.getAllLayers();
			const copper = (all || []).filter((l: any) => l?.type === 'SIGNAL' && l.layerStatus === 1);
			if (copper.length >= 1) {
				const top = copper.find((l: any) => l.id === 1);
				const bottom = copper.find((l: any) => l.id === 2);
				layers = [{
					id: 1,
					name: top?.name ? `顶层 ${top.name}` : '顶层 F.Cu',
					available: true,
				}];
				if (bottom) {
					layers.push({ id: 2, name: `底层 ${bottom.name}`, available: true });
				}
			}
		} catch { /* 保持保守清单 */ }

		const nets: BoardInspection['nets'] = [];
		try {
			const names = await eda.pcb_Net.getAllNetsName();
			for (const name of names || []) {
				try {
					const primitives = await eda.pcb_Net.getAllPrimitivesByNet(name);
					let padCount = 0;
					for (const prim of primitives || []) {
						const p = prim as any;
						if (p.type !== undefined && p.type !== 1) continue;
						const x = p.center?.x ?? p.x ?? p.startX ?? 0;
						const y = p.center?.y ?? p.y ?? p.startY ?? 0;
						if (x === 0 && y === 0 && !p.center) continue;
						padCount++;
					}
					if (padCount >= 2) {
						nets.push({
							name,
							padCount,
							kind: isGroundNetName(name) ? 'ground' : (isPowerNetName(name) ? 'power' : 'signal'),
						});
					}
				} catch { /* 单个网络读取失败不影响其它 */ }
			}
		} catch { /* 无网络时返回空清单 */ }
		nets.sort((a, b) => a.name.localeCompare(b.name, 'zh-CN', { numeric: true }));

		return { layers, nets };
	}

	/**
	 * 收集静态铜层障碍（折线/线条/填充/板框），不含焊盘。
	 * represented（拉紧专用；null = 布线口径，行为与旧版完全一致）：已经以 runs/tracks
	 * 精确表示的带网络铜层(1/2)折线/线/弧（按图元 id 登记）不再收，且不收既有过孔
	 * （它们由拉紧消息的 vias 字段单独发送）——否则被拉紧的走线会以自己的膨胀副本挡住自己。
	 * 没登记的（转换失败的弧/线、不足两点的折线等）照旧留作静态障碍，不会从世界里消失。
	 */
	private async collectStaticObstacles(
		drc: DRCRules, tighten = false, represented: RepresentedSet | null = null,
	): Promise<RBObstacle[]> {
		const obstacles: RBObstacle[] = [];
		const parsePath = parsePolygonPath;
		// 拉紧口径：圆角弧严格内切于原折角，比原铜皮更远离外部障碍；用 trackToTrack
		// 正确间距 + 极薄余量，避免布线口径的「trackToLine 下限 8 + 2mil 余量」把
		// 本来 DRC 干净的圆角弧误判为越界（实测 262 尖角只圆出 4 个的根因）。
		const lineClear = tighten ? drc.trackToTrackMil : Math.max(drc.trackToLineMil, 8);
		const copperMargin = tighten ? 0.5 : 2;

		// 折线（含无网络走线与板框）：拐点圆可绕行 + 沿线阻挡圆
		const polylines = ((await eda.pcb_PrimitivePolyline.getAll()) ?? []).map(normalizePolylineObj);
		for (const pl of polylines) {
			const p = pl as any;
			const layer: number = p.layerId ?? p.layer ?? 1;
			const lw = p.lineWidth ?? 10;
			const net: string = p.net ?? '';

			if (layer === 11) {
				// 板框：阻挡所有层（layer=undefined）
				const r = lw / 2 + drc.trackToBoardMil + maxTraceWidth(drc) / 2;
				const pts = parsePath(p.polygon?.polygon ?? p.polygon ?? []);
				if (pts.length >= 2) {
					obstacles.push(...buildPolylineObstacle(pts, r, undefined, undefined, 'board', true));
				}
				continue;
			}
			if (layer !== 1 && layer !== 2 && layer !== 12) continue;
			if (isRepresentedExactly(represented, 'polyline', net, layer, p.primitiveId)) continue;
			const r = lw / 2 + lineClear + maxTraceWidth(drc) / 2 + copperMargin;
			const pts = parsePath(p.polygon?.polygon ?? p.polygon ?? []);
			if (pts.length >= 2) {
				obstacles.push(...buildPolylineObstacle(pts, r, net || undefined, layer, `poly:${pts[0]?.x},${pts[0]?.y}`));
			}
		}

		// 线条
		const lines = ((await eda.pcb_PrimitiveLine.getAll()) ?? []).map(normalizeLineObj);
		for (const line of lines) {
			const l = line as any;
			const net: string = l.net ?? '';
			const layer: number = l.layerId ?? l.layer ?? 1;
			if (layer === 11) {
				// 板框常用「4 条独立 Line」绘制（不是闭合 Polyline）——漏收
				// 就是过孔打在板框上、走线贴边（实测用户板）。口径与 Polyline
				// 板框一致：阻挡所有层 + trackToBoard 间距。
				const lw = l.lineWidth ?? 10;
				const r = lw / 2 + drc.trackToBoardMil + maxTraceWidth(drc) / 2;
				obstacles.push(...buildPolylineObstacle(
					[{ x: l.startX ?? 0, y: l.startY ?? 0 }, { x: l.endX ?? 0, y: l.endY ?? 0 }],
					r, undefined, undefined, 'board', true,
				));
				continue;
			}
			if (layer !== 1 && layer !== 2 && layer !== 12) continue;
			if (isRepresentedExactly(represented, 'line', net, layer, l.primitiveId)) continue;
			const lw = l.lineWidth ?? 10;
			const r = lw / 2 + lineClear + maxTraceWidth(drc) / 2 + copperMargin;
			obstacles.push(...buildPolylineObstacle(
				[{ x: l.startX ?? 0, y: l.startY ?? 0 }, { x: l.endX ?? 0, y: l.endY ?? 0 }],
				r, net || undefined, layer, `line:${l.primitiveId ?? ''}`,
			));
		}

		// 圆弧（板框圆角 + 圆弧走线）：采样成折线障碍
		const arcs = ((await eda.pcb_PrimitiveArc.getAll()) ?? []).map(normalizeArcObj);
		for (const arc of arcs) {
			const o = arc as any;
			const net: string = o.net ?? '';
			const layer: number = o.layerId ?? o.layer ?? 1;
			const lw = o.lineWidth ?? 10;
			const sx = o.startX ?? 0, sy = o.startY ?? 0;
			const ex = o.endX ?? 0, ey = o.endY ?? 0;
			const sweep = (o.arcAngle ?? 0) * Math.PI / 180;
			const L = Math.hypot(ex - sx, ey - sy);
			if (!sweep || Math.abs(Math.sin(sweep / 2)) < 1e-6 || L < 1e-6) continue;
			// 由弦 + 扫角反推圆心（sweep 正 = 数学正方向，与 EDA 渲染约定一致）
			const R = L / (2 * Math.abs(Math.sin(sweep / 2)));
			const sgn = sweep > 0 ? 1 : -1;
			const h = sgn * R * Math.cos(sweep / 2);
			const nx = -(ey - sy) / L, ny = (ex - sx) / L;
			const cx = (sx + ex) / 2 + h * nx, cy = (sy + ey) / 2 + h * ny;
			const a0 = Math.atan2(sy - cy, sx - cx);
			const pts: Array<{ x: number; y: number }> = [];
			const steps = Math.max(6, Math.ceil(Math.abs(sweep) / (Math.PI / 12)));   // ≤15°/步
			for (let k = 0; k <= steps; k++) {
				const ang = a0 + (Math.abs(sweep) * k) / steps * sgn;
				pts.push({ x: cx + R * Math.cos(ang), y: cy + R * Math.sin(ang) });
			}
			if (layer === 11) {
				const r = lw / 2 + drc.trackToBoardMil + maxTraceWidth(drc) / 2;
				obstacles.push(...buildPolylineObstacle(pts, r, undefined, undefined, 'board', true));
			} else if (layer === 1 || layer === 2 || layer === 12) {
				if (isRepresentedExactly(represented, 'arc', net, layer, o.primitiveId)) continue;
				const r = lw / 2 + lineClear + maxTraceWidth(drc) / 2 + copperMargin;
				obstacles.push(...buildPolylineObstacle(pts, r, net || undefined, layer, `arc:${sx.toFixed(0)},${sy.toFixed(0)}`));
			}
		}

		// 填充（铜皮矩形/多边形，无网络视为禁布）
		const fills = ((await eda.pcb_PrimitiveFill.getAll()) ?? []).map(normalizeFillObj);
		for (const fill of fills) {
			const f = fill as any;
			const layer: number = f.layerId ?? f.layer ?? 1;
			if (layer !== 1 && layer !== 2 && layer !== 12) continue;
			const lw = f.lineWidth ?? 0;
			const net: string = f.net ?? '';
			const fillClear = Math.max(drc.trackToFillMil, 10);
			const r = lw / 2 + fillClear + maxTraceWidth(drc) / 2 + 2;
			const poly = f.complexPolygon?.polygon ?? f.complexPolygon ?? f.polygon?.polygon ?? f.polygon ?? [];
			const pts = parsePath(poly);
			if (pts.length >= 3) {
				obstacles.push(...buildPolygonObstacle(pts, r, net || undefined, layer, `fill:${pts[0]?.x},${pts[0]?.y}`, true));
			}
		}

		// 禁止布线区域（PCB_PrimitiveRegion，规则含 NO_WIRES=5）：
		// 仅禁覆铜/禁元件或约束区域（FOLLOW_REGION_RULE=9）不阻挡走线。
		obstacles.push(...(await collectProhibitedRegionObstacles(eda, drc, tighten)));

		// 既有过孔（设计里手工放置 / 上一轮残留）：贯通各层的铜环，布线必须避让。
		// 旧实现完全没收集——实测 39 个既有过孔对路由器隐形，走线直接压过
		// （EDA DRC 报 Hole to Track / SMD Pad to Via）。
		// 注：clearExistingTraces 会先删除待布网络的过孔，故此处只剩真正需要避让的。
		const viaPrims = represented ? [] : await eda.pcb_PrimitiveVia.getAll();
		const viaClear = Math.max(drc.trackToTrackMil, drc.trackToPadMil);
		for (const v of viaPrims ?? []) {
			const vp = normalizeViaObj(v);
			const vx = vp.x;
			const vy = vp.y;
			if (typeof vx !== 'number' || typeof vy !== 'number') continue;
			const dia = vp.diameter || 24;
			obstacles.push({
				id: `via${obstacles.length}`,
				kind: 'circle',
				x: vx, y: vy,
				r: dia / 2 + viaClear + maxTraceWidth(drc) / 2 + 0.1,
				net: vp.net || undefined,
				layer: undefined,
				group: `via:${vp.net ?? ''}:${vx.toFixed(1)},${vy.toFixed(1)}`,
				noPrune: true,
			});
		}

		this.onLog?.(`静态障碍：${obstacles.length} 个圆（阻挡 ${obstacles.filter(o => o.blockerOnly).length}）`, 'info');
		return obstacles;
	}

	// ── 主流程 ──────────────────────────────────

	/** 取消时的最小汇总（尚未进入规划阶段就停止） */
	private cancelledSummary(): RouteSummary {
		return {
			...this.snapshotStats(),
			cancelled: true,
			failed: [],
		};
	}

	async route(options: RouterUiOptions): Promise<RouteSummary> {
		if (this.isRouting) throw new Error('布线正在进行中');
		this.isRouting = true;
		this.shouldCancel = false;
		// 主线程不做求解（2026-12-27 起无 Worker 直接报错，避免同步 WASM 卡死界面）；
		// 这里只重置主线程侧默认注入点，求解策略由 Worker 的 init-wasm 握手设定。
		setPathSolver(null);
		this.startedAt = Date.now();
		this.ioTiming = { drcMs: 0, padMs: 0, clearMs: 0, staticMs: 0, planMs: 0, flushMs: 0, writeMs: 0, createMs: 0, deleteMs: 0, purgeMs: 0, finalizeMs: 0, reconcileMs: 0, writes: 0, prims: 0, finalRewrites: 0, finalSkips: 0 };
		this.needsCanvasAudit = false;
		this.currentOptions = options;
		// 注意：不要在这里清 this.worker —— 常驻 Worker 跨重跑复用（见 acquireWorker）；
		// 误清会让每次重跑都新建 Worker 并重新握手 wasm。
		this.engine = null;
		this.forceFinish = null;
		let routeFailed = false;

		try {
			// 提前握手常驻 Worker 的 WASM 求解器（原先要等读完 DRC/焊盘/静态障碍后才握手）。
			let earlyWorker = this.acquireWorker();
			if (earlyWorker) {
				const reused = this.wasmWorker === earlyWorker;
				let ok = await this.tryInitWasm(earlyWorker);
				// 上一轮 Worker 已被 terminate（停止/重跑）时可能偶发一次握手失败：
				// 重建 Worker 再握手一次，避免重跑时误判「WASM 加载失败」
				if (!ok && !this.shouldCancel && !this.worker) {
					earlyWorker = this.acquireWorker();
					if (earlyWorker) ok = await this.tryInitWasm(earlyWorker);
				} else if (!ok && !this.shouldCancel && this.worker === earlyWorker && !this.wasmWorker) {
					this.dropWorker();
					earlyWorker = this.acquireWorker();
					if (earlyWorker) ok = await this.tryInitWasm(earlyWorker);
				}
				if (reused && ok) {
					// 复用已握手的 Worker 时 tryInitWasm 不会打日志，这里补一条状态让状态条立即更新
					this.onLog?.('[WASM] 求解内核：已加载启用（复用常驻 Worker）', 'info');
				}
			}
			if (!this.shouldCancel && !this.worker) {
				// 创建 Worker 失败 / 握手失败已被丢弃：绝不回退主线程同步求解（会卡死编辑器、
				// devtools 白屏），直接报错让用户重跑。
				throw new Error('规划 Worker 初始化失败（创建失败或 WASM 握手超时），已中止布线以免阻塞编辑器');
			}
			// 停止/关闭弹窗可能发生在握手/读取 PCB 期间：尽早退出，不能继续建 Worker 跑完整布线
			if (this.shouldCancel) return this.cancelledSummary();
			// 重新布线：上一轮由本扩展写入的图元默认由后面的「清理旧走线」一次性
			// clearRouting('all') 清掉（不再逐网 deleteNet，实测 64 网时逐个 get+delete
			// 要数秒）。只有保留既有走线模式（clearExistingTraces=false）才在这里
			// 按图元类型批量删掉自己上一轮的图元，避免被当成静态障碍。
			if (options.clearExistingTraces === false && (this.netPrimIds.size || this.touchedNets.size)) {
				const previous = new Set([...this.netPrimIds.keys(), ...this.touchedNets]);
				this.onProgress?.({ stage: '清理画布', percentage: 2, message: '正在清理上一轮走线...' });
				await this.withCanvasLock(() => this.purgeManagedNets(previous));
				this.onLog?.(`重新布线：已清理上一轮 ${previous.size} 个网络的走线`, 'info');
			}

			this.netPrimIds.clear();
			this.touchedNets.clear();
			this.netGeom.clear();
			this.pendingPlanned.clear();
			this.routedNames.clear();
			this.failedNames.clear();
			this.netPadStats.clear();
			this.totalPads = 0;
			this.drcViolations = null;
			this.padShapeCache.clear();
			// 2026-12-27：同一 facade/router 重跑时残留的签名会让 flushLive / 收尾增量
			// 误判「画布已是新几何」而跳过写入（几何相同 → 画布被删后不再写回）。
			this.netWrittenSig.clear();
			this.lastWriteAt.clear();
			this.applyPending.clear();
			this.applyDraining = false;
			const ws = this.applyWaiters.splice(0);
			for (const w of ws) w();
			this.totalNets = 0;

			this.onProgress?.({ stage: '读取规则', percentage: 3, message: '正在读取 DRC 间距规则...' });
			const _td0 = Date.now();
			const drcBase = await fetchDRCRules(this.onLog);
			this.ioTiming.drcMs += Date.now() - _td0;
			const drc = applyRouterOptionsToDRC(drcBase, options);
			this.routeDrc = drc;

			// 缓存焊盘原始形状（getAllPrimitivesByNet 的焊盘没有 pad/hole 字段）
			await this.cachePadShapes();

			this.onProgress?.({ stage: '解析 PCB', percentage: 8, message: '正在获取 PCB 数据...' });
			const { padMap, allPads } = await this.collectPads();
			if (padMap.size === 0) throw new Error('没有可布线的网络');

			const excluded = new Set(options.excludeNets ?? []);
			// 默认排除地网络（GND/VSS/AGND/DGND…）：地通常是铺铜/手工走线，
			// 自动布线只会把它当围墙并和信号抢通道。排除后既不参与布线，
			// 也不在 clearExistingTraces 里被清理（排除网的既有走线保持现状）。
			if (options.excludeGnd === true) {
				const groundNames = [...padMap.keys()].filter(isGroundNetName);
				const nonGround = padMap.size - groundNames.length;
				if (groundNames.length && nonGround > 0) {
					for (const n of groundNames) excluded.add(n);
					this.onLog?.(`按设置排除地网络 ${groundNames.length} 个（${groundNames.slice(0, 6).join(', ')}${groundNames.length > 6 ? '…' : ''}）`, 'info');
				} else if (groundNames.length) {
					this.onLog?.('板内网络全部是地网络，已跳过「排除 GND」（否则没有可布网络）', 'warn');
				}
			}
			const networks = Array.from(padMap.entries())
				.filter(([name]) => !excluded.has(name))
				.map(([name, pads]) => ({ name, pads }));
			if (excluded.size) {
				this.onLog?.(`按设置排除 ${Array.from(excluded).filter(n => padMap.has(n)).length} 个网络`, 'info');
			}
			if (networks.length === 0) throw new Error('所有网络都被排除，没有可布线的网络');

			// **整机委托模式**（delegateAll）：清理后直接调内置自动布线器处理
			// 全部待布网络。内置路由器（WASM）在密排板上实测远强于本引擎
			//（case12：内置 120s 除 GND 全通 vs 本引擎 71-73/98）。本引擎继续
			// 负责：GND/排除网口径、既有走线清理、DRC 验证与统计上报。
			if (options.delegateAll === true || options.engine === 'jrouter' || options.engine === 'hrouter') {
				const engineLabel = options.engine === 'hrouter' ? 'HRouter' : 'JRouter';
				this.onProgress?.({ stage: '委托内置路由器', percentage: 20, message: `${engineLabel} 处理 ${networks.length} 个网络...` });
				if (options.clearExistingTraces !== false) {
					try {
						const _tc0 = Date.now();
						await this.clearCanvasRouting(new Set(networks.map(n => n.name)), excluded);
						this.ioTiming.clearMs += Date.now() - _tc0;
					} catch { /* 清理失败不阻断 */ }
				}
				const t0 = Date.now();
				// 引擎映射：JRouter = COMPLETION(1) 布通率优先；HRouter = FASTER(0) 速度优先
				//（EPCB_AutoRoutingOptimization；BETA API 不接受未文档化的 engine 属性）
				//
				// **一次性委托全部网络**：只调用一次内置 autoRouting API 完成全部
				// 待布网络布线，不做拆批/超时二分重试（多次调用会反复刷新画布、耗时成倍，
				// 用户要求只布线一次）。完成后只读取画布结果走拉紧/圆润，与 RRouter 分开。
				const allNames = networks.map(n => n.name);
				const routedAcc = new Set<string>();
				const failedAcc = new Set<string>();
				let jhPrimCount = 0;
				let jhViaCount = 0;
				const routeProps: any = {
					RoutingNets: allNames,
					optimization: options.engine === 'hrouter' ? 0 : 1,
				};
				if (excluded.size) routeProps.ignoreNets = [...excluded];
				// 长耗时期间每 2s 刷新进度文案（autoRouting 无进度回调，只能按墙钟提示
				// 已耗时）；百分比保持 20，进入拉紧再跳到 90，避免伪造进度。
				const activityTimer = setInterval(() => {
					if (this.shouldCancel) return;
					this.onProgress?.({
						stage: '委托内置路由器',
						percentage: 20,
						message: `${engineLabel} 正在一次性处理 ${allNames.length} 个网络（已耗时 ${Math.round((Date.now() - t0) / 1000)}s）...`,
					});
				}, 2000);
				let dr: any;
				// 2026-12-27 实测（case/tighten diptrace 58 网）：EDA 手动菜单的 JRouter/HRouter
				// 默认带自动布线规则 `iterationCount:1, routingDuration:30`（单轮，10s 内完成）；
				// 而扩展 API `getAutoRoutingUserConfig()` 只转发文档化字段、丢掉这两个键，
				// `pcb.js createPangolinJson()` 于是回落成 `iterationCount:30, routingDuration:20`，
				// 同一块板 JRouter 要跑满 30 轮 ≈ 355s（HRouter ≈ 55s）。在扩展自己的 eda 门面
				// 实例上临时包一层 getAutoRoutingUserConfig 补回单轮设置（iterationCount:1，
				// routingDuration 收紧为 1；不改客户端）；实测 diptrace 57/57 网 14.4s，
				// finally 还原，避免影响其它 API 调用。
				const docFacade: any = (eda as any)?.pcb_Document;
				let origGetCfg: any = null;
				let patchedGetCfg: any = null;
				try {
					if (docFacade && typeof docFacade.getAutoRoutingUserConfig === 'function' && Object.isExtensible(docFacade)) {
						origGetCfg = docFacade.getAutoRoutingUserConfig;
						patchedGetCfg = async function (this: any, t: any) {
							const cfg = await origGetCfg.call(this, t);
							return { ...cfg, iterationCount: 1, routingDuration: 1 };
						};
						docFacade.getAutoRoutingUserConfig = patchedGetCfg;
						if (docFacade.getAutoRoutingUserConfig !== patchedGetCfg) patchedGetCfg = null;
					}
				} catch {
					patchedGetCfg = null;
				}
				try {
					dr = await eda.pcb_Document.autoRouting(routeProps as never);
				} catch (err) {
					this.onLog?.(`${engineLabel} 自动布线失败：${err instanceof Error ? err.message : String(err)}`, 'error');
					dr = null;
				} finally {
					clearInterval(activityTimer);
					if (patchedGetCfg && docFacade) {
						try { docFacade.getAutoRoutingUserConfig = origGetCfg; } catch { /* ignore */ }
					}
				}
				if (dr && typeof dr === 'object') {
					const failedSet = new Set<string>(dr.failedNets ?? []);
					for (const nm of allNames) (failedSet.has(nm) ? failedAcc : routedAcc).add(nm);
					this.onLog?.(
						`${engineLabel} 全部 ${allNames.length} 网 完成：成功 ${allNames.length - failedSet.size}/${allNames.length}（累计 ${Math.round((Date.now() - t0) / 1000)}s）`,
						failedSet.size < allNames.length ? 'success' : 'warn',
					);
				} else {
					this.onLog?.(`${engineLabel} 未返回结果，${allNames.length} 网记为失败`, 'error');
					for (const nm of allNames) failedAcc.add(nm);
				}
				if (!this.shouldCancel) {
					this.onProgress?.({
						stage: '委托内置路由器',
						percentage: 88,
						message: `${engineLabel} 已处理 ${allNames.length} 个网络，准备读取布线并拉紧...`,
					});
				}
				const dur = Date.now() - t0;
				this.onLog?.(`${engineLabel} 委托完成：成功 ${routedAcc.size}/${allNames.length}（${Math.round(dur / 1000)}s），未解 ${failedAcc.size}`, routedAcc.size ? 'success' : 'warn');
				// DRC 复核（与引擎路径同口径的上报）
				this.routedNames = routedAcc;
				this.failedNames = failedAcc;
				this.totalNets = networks.length;
				if (!this.shouldCancel) {
					try {
						const drcRes = await eda.pcb_Drc.check(true, false, true);
						this.drcViolations = countDrcViolations(drcRes);
						const connErrNets = new Set<string>();
						const walk = (node: any): void => {
							if (!node) return;
							if (Array.isArray(node)) { node.forEach(walk); return; }
							if (node.errorType === 'Connection Error' && node.net && this.routedNames.has(node.net)) connErrNets.add(node.net);
							if (node.list) walk(node.list);
						};
						walk(drcRes);
						if (connErrNets.size) {
							this.onLog?.(`DRC 复核：${connErrNets.size} 个「已布」网仍有 Connection Error（内置成功语义宽于全连通）：${[...connErrNets].slice(0, 8).join(', ')}`, 'warn');
							for (const nm of connErrNets) {
								this.routedNames.delete(nm);
								this.failedNames.add(nm);
							}
						}
					} catch { /* DRC 复核失败不阻断 */ }
				}

				// ── 后处理：J/H 只做「读取画布布线 → 拉紧/圆润 → 回写」
				// 与 RRouter 的逐网规划/形态重解完全分开：内置路由器已经把它自己的走线
				// 写进画布，这里不再用 RRouter 的可见图重解（那会把布线变成多轮重写、
				// 耗时成倍），直接复用拉紧管线（tightenExistingRouting）就地拉紧圆润。
				if (!this.shouldCancel && this.routedNames.size) {
					try {
						this.onProgress?.({ stage: '拉紧圆润', percentage: 88, message: '读取内置布线并拉紧/圆润...' });
						const tightenRes = await this.tightenExistingRouting({
							onlyNets: new Set(this.routedNames),
							keepWorker: true,
							preserveCancel: true,
							padMap,
							allPads,
							nestedProgress: true,
						});
						jhPrimCount = tightenRes.segments ?? 0;
						jhViaCount = tightenRes.vias ?? 0;
						// 拉紧写回可能改变铜间距；用拉紧后的 DRC 结果覆盖拉紧前的旧值
						// （undefined=尚未进入拉紧就取消，保留此前结果；null=取消/检查失败，进度窗显示 —）
						if (tightenRes.drcViolations !== undefined) {
							this.drcViolations = tightenRes.drcViolations;
						}
						this.onLog?.(
							`${engineLabel} 拉紧圆润：${tightenRes.nets} 网 ${tightenRes.total} 段，采纳 ${tightenRes.changed} 段，省 ${tightenRes.savedMil.toFixed(0)}mil` +
							(tightenRes.cancelled ? '（已停止）' : ''),
							'info',
						);
					} catch (err) {
						this.onLog?.('拉紧后处理失败（保留内置路由原几何）：' + (err instanceof Error ? err.message : String(err)), 'warn');
						try {
							const [ls, as, vs] = await Promise.all([
								eda.pcb_PrimitiveLine.getAll(),
								eda.pcb_PrimitiveArc.getAll(),
								eda.pcb_PrimitiveVia.getAll(),
							]);
							const rn = this.routedNames;
							jhPrimCount = [...(ls ?? []), ...(as ?? [])].filter((o: any) => rn.has(canvasObjNet(o))).length;
							jhViaCount = (vs ?? []).map(normalizeViaObj).filter((v) => rn.has(v.net)).length;
						} catch { /* ignore */ }
					}
				}

				// J/H 自身的布通/失败/焊盘统计：内置布线器直接写画布，不走逐网写入账本，
				// 这里按最终 routedNames/failedNames 补齐，避免进度窗显示 0。
				this.totalNets = allNames.length;
				this.totalPads = networks.reduce((s, n) => s + n.pads.length, 0);
				this.netPadStats.clear();
				for (const n of networks) {
					this.netPadStats.set(n.name, {
						total: n.pads.length,
						routed: this.routedNames.has(n.name) ? n.pads.length : 0,
					});
				}
				// J/H 不走逐网写入账本（netGeom 为空），段数/过孔数取拉紧后的实际模型计数
				const stats: RouteStats = { ...this.snapshotStats(), segments: jhPrimCount, vias: jhViaCount };
				this.onStats?.(stats);
				this.onProgress?.({ stage: '完成', percentage: 100, message: '委托布线完成' });
				return {
					...stats,
					cancelled: this.shouldCancel,
					failed: [...this.failedNames],
					logs: [],
				} as never;
			}

			// 清掉本轮要布的网络在画布上的既有走线/过孔（含上一次会话留下的）。
			// 否则它们会被 collectStaticObstacles 当成永久静态铜：每个焊盘旁都在
			// 相邻网络的旧线 → 新布线自堵，整板 0 布通（2026-10-24 实测
			// case/rubberband-router：468 段旧线把 14 个网络全部封死）。
			// 这与「重新布线」语义一致；排除网络的手工走线不受影响。
			if (options.clearExistingTraces !== false) {
				this.onProgress?.({ stage: '清理旧走线', percentage: 12, message: '正在清理待布网络的既有走线...' });
				try {
					const _tc0 = Date.now();
					const cleared = await this.clearCanvasRouting(new Set(networks.map(n => n.name)), excluded);
					this.ioTiming.clearMs += Date.now() - _tc0;
					if (cleared.viaApi) {
						this.onLog?.('已通过 EDA 清除布线 API 一次性清理全部既有走线（重新布线）', 'info');
					} else if (cleared.prims > 0) {
						this.onLog?.(`已清理 ${cleared.nets} 个网络的 ${cleared.prims} 段既有走线（重新布线）`, 'info');
					}
				} catch { /* 清理失败不阻断布线 */ }
			}

			this.onProgress?.({ stage: '构建障碍', percentage: 15, message: '正在构建障碍物...' });
			const _ts0 = Date.now();
			const staticObstacles = await this.collectStaticObstacles(drc);
			this.ioTiming.staticMs += Date.now() - _ts0;
			this.totalNets = networks.length;
			// 飞线布通率的分母：参与布线的焊盘总数（排除网络不计）
			this.totalPads = networks.reduce((sum, n) => sum + n.pads.length, 0);
			this.netPadStats.clear();
			for (const n of networks) this.netPadStats.set(n.name, { total: n.pads.length, routed: 0 });

			const padShapes: Record<string, PadShape> = {};
			for (const [key, value] of this.padShapeCache) padShapes[key] = value;

			// 布线层设置：当前引擎只有顶层（1）与底层（2）。关闭底层即单层布线，
			// 同时禁用一切过孔换层路径；底层不存在时以实际板层为准。
			const detectedLayers = await this.detectCopperLayers();
			const bottomEnabled = (options.routeLayers ?? [1, 2]).includes(2) && detectedLayers >= 2;
			if (!bottomEnabled && detectedLayers >= 2) {
				this.onLog?.('按设置仅使用顶层布线（底层已关闭）', 'info');
			}

			const input: PlanningInput = {
				drc,
				allPads,
				networks,
				staticObstacles,
				padShapes,
				// 混合委托模式：引擎只拿总预算的 40%（且至少留 240s 给委托阶段）
				budgetMs: options.hybridDelegate
					? Math.max(60_000, Math.min(options.budgetMs * 0.4, options.budgetMs - 240_000))
					: options.budgetMs,
				copperLayers: bottomEnabled ? detectedLayers : 1,
				options: {
					// 首轮只求连通；连通完成后再做中心到中心最短路拉紧优化
					connectivityFirst: true,
					optimize: options.finalOptimize !== false,
					allowViaFallback: options.viaFallback !== false,
					allowViaInPad: false,
					escapeClearanceMil: options.escapeClearanceMil,
					ripupRounds: options.ripupRounds,
					powerNetsFirst: options.powerNetsFirst,
					netOrder: options.netOrder,
				},
			};

			this.onProgress?.({
				stage: '规划中',
				percentage: 18,
				message: options.livePreview ? '正在规划并实时写入走线...' : '正在规划走线...',
			});

			// 求解内核状态日志已在 route 开头发出
			if (this.shouldCancel) return this.cancelledSummary();
			const worker = this.acquireWorker();
			let result: PlanningResult;
			const _tpl0 = Date.now();
			if (worker) {
				this.onLog?.('规划引擎：Web Worker（主线程不参与计算）', 'info');
				await this.tryInitWasm(worker);
				if (this.worker !== worker) {
					// 握手超时/Worker 出错已被丢弃：不能回退主线程同步求解（WASM 同步求解会
					// 卡死编辑器、devtools 白屏），直接报错。
					throw new Error('规划 Worker 无响应（握手超时或 Worker 出错），已中止布线');
				}
				result = await this.planInWorker(worker, input);
			} else {
				// Worker 创建失败/环境不支持：同样不能回退主线程同步求解
				throw new Error('无法创建规划 Worker（当前环境不支持或创建失败），已中止布线');
			}

			this.ioTiming.planMs += Date.now() - _tpl0;

			// 等待所有实时写入完成
			const _tfl0 = Date.now();
			await this.applyIdle();
			this.ioTiming.flushMs += Date.now() - _tfl0;

			// 定稿闸门提前到失败网清理之前：先停节拍、等在途实时预览写完，
			// 之后的 delete/purge/rewrite 才不会被一批迟到的 preview create 并发穿插
			// （浏览器 EDA 写入慢，旧实现在这里与在途 flushLive 竞争 → 旧几何残留叠画，
			// 2026-12-27 Edge 10min / Chrome 13 个 DRC 的根因之一）。
			if (!this.shouldCancel) {
				this.finalizing = true;   // 定稿：节拍/迟到消息不再写画布
				this.stopLiveTimer();     // 停节拍并丢弃未刷新的中间态（终态由收尾权威重写）
				await this.waitLiveFlush();
			}

			// 最终对账：完全失败的网不得残留图元；部分连通的网要保留已布走线
			// （否则一条连接失败会把整网其它已布好的线段一并删掉）。
			const partial = new Set(result.partial ?? []);
			// 停止语义：不做任何画布删改（失败网残留的半截走线保留 —— 用户
			// 要的是「保留画布内容」；下次布线会按 clearExistingTraces 自动清理）
			if (!this.shouldCancel) {
				for (const name of result.failed) {
					if (partial.has(name)) continue;
					this.netGeom.delete(name);
					if (options.livePreview === false) {
						this.pendingPlanned.delete(name);
						continue;
					}
					await this.deleteNet(name);
				}
			}

			// 收尾对账：EDA 的批量删除偶发不生效，运行中途被替换掉的尝试走线
			// 可能残留在画布上（与最终走线叠画、引发 DRC 冲突）。规划结束后
			// 文档已空闲，按**引擎终态**（result）逐网清写一遍——不能用消息
			// 历史（pendingPlanned）：引擎结尾还有终局修复（拆除违规过孔等），
			// 消息历史停在修复之前，画布会残留已被引擎丢弃的图元（实测过孔
			// 间距违规在画布上复现、引擎侧却已清除）。
			// **预览关闭（NOPREVIEW）同样必须走对账**：该模式只有 flushPending
			// 这一次裸写（deleteNet 无 ID 记录不删任何东西，逐图元 create 偶发
			// 失败只 console.warn），没有任何核对 —— 实测 VDD3V3 画布只剩 8 条线
			// + 9 过孔（引擎终态 96 prims），7 个孤立过孔被 EDA 判 Connection
			// Error。引擎终态权威，两种模式同一对账路径。
			if (!this.shouldCancel) {
				const finalPrims = new Map<string, RenderedPrim[]>();
				const finalVias = new Map<string, PlannedVia[]>();
				for (const n of result.nets) finalPrims.set(n.name, n.prims);
				for (const v of result.vias) {
					const arr = finalVias.get(v.net) ?? [];
					arr.push(v);
					finalVias.set(v.net, arr);
				}
				// 一次性全局清理：逐网 purgeNetFromDocument 会为每个网全文档
				// 扫描 3 类图元 × 2 轮（64 个网 = 数百次全扫，实测收尾吃掉
				// ~400s）。这里把所有托管网络一次扫完批量删，然后直接写入。
				const managed = new Set<string>([
					...this.routedNames, ...this.failedNames,
					...finalPrims.keys(), ...finalVias.keys(),
					...this.touchedNets, ...this.netPrimIds.keys(),
				]);
				// 增量收尾：livePreview 节拍已经按终态写过的网（几何签名完全一致）
				// 不再「全板 purge + 全板重写」——逐图元 create/delete 是主线程最大的
				// IO 开销，全板重写等于把写入再翻倍。只清理签名不一致 / 失败空网并
				// 重写；画布核对仍会兜底数量不符。
				const _finT = Date.now();
				const keep = new Set<string>();
				for (const name of managed) {
					const prims = finalPrims.get(name) ?? [];
					const vias = finalVias.get(name) ?? [];
					if (!prims.length) continue;
					if (this.netWrittenSig.get(name) === this.netSig(mergePrims(prims), vias)) keep.add(name);
				}
				const toPurge = new Set<string>([...managed].filter((n) => !keep.has(n)));
				const purgedTotal = await this.withCanvasLock(() => this.purgeManagedNets(toPurge));
				if (purgedTotal) this.onLog?.(`收尾：一次性清理 ${purgedTotal} 个图元`, 'info');
				// 被清理的网从 ID 记录里移除：writeNet 内部的 deleteNet 会因此直接返回，
				// 不再触发按网名的全文档扫描；keep 网保留记录供后续重跑清理
				for (const n of toPurge) { this.netPrimIds.delete(n); this.touchedNets.delete(n); }
				const rewriteNets: string[] = [];
				for (const name of managed) {
					if (keep.has(name)) continue;
					const prims = finalPrims.get(name) ?? [];
					if (!prims.length) continue;
					this.ioTiming.finalRewrites++;
					rewriteNets.push(name);
				}
				if (rewriteNets.length) {
					// 收尾重写的多个网也合进一个命令组一次提交，减少整批重绘
					await this.withCanvasLock(() => this.withCommandGroup(`RRouter 收尾重写 ${rewriteNets.length} 网`, async () => {
						for (const name of rewriteNets) {
							if (this.shouldCancel) return;
							await this.deleteNetLocked(name);
							await this.createNetPrimitivesLocked(name, finalPrims.get(name) ?? [], finalVias.get(name) ?? []);
							// 浏览器版：逐网之间让出事件循环，避免整批终态 create 挤爆画布管线
							await paceCanvas();
						}
					}));
				}
				this.ioTiming.finalSkips = keep.size;
				this.ioTiming.finalizeMs = Date.now() - _finT;
				// 关键：清空 pendingPlanned。它保存的是消息历史（终局修复之前
				// 的几何），下面的 flushPending 若无脑重写，会把刚写好的终态
				// 覆盖回旧几何 —— 这正是「引擎已去重、画布仍残留违规过孔」的元凶。
				this.pendingPlanned.clear();
			}

			// 无论是否实时预览，都必须等画布写入队列排空再报完成 ——
			// 否则进度条已 100%、按钮可点，画布却还在逐网重绘（用户可见的
			// 「拆线重试」假象，2026-10-24 实测）。停止路径相反：丢弃全部排队
			// 几何立即返回（几十 ms），画布停留在停止瞬间的样子。
			if (this.shouldCancel) {
				this.pendingPlanned.clear();
				this.applyPending.clear();
			} else {
				await this.flushPending();
			}

			// 兜底核对：画布必须与引擎终态完全一致。实测 EDA 的按 ID 删除
			// 偶发漏删、重复写入会留下同坐标幽灵过孔（引擎侧已去重，画布仍在，
			// EDA DRC 照样报 Track to Via）。这里按终态扫描一次，删掉多余的，
			// 数量不符的整网重写。预览关闭同样核对（见上方收尾对账注释）。
			if (!this.shouldCancel) {
				// 画布核对默认跳过：正常写入路径已在 writeNet/createNetPrimitives 侧
				// 记录实际创建的图元 ID 并做签名对账，无需再全量 getAll 重扫；只有
				// 检测到写入异常（create 静默失败 / 按 ID 删除失败）才跑核对兜底。
				// 需要强制核对时设 __RB_RECONCILE__=1。
				if (this.needsCanvasAudit || (globalThis as any).__RB_RECONCILE__) {
					const _recT = Date.now();
					await this.reconcileCanvas(result);
					this.ioTiming.reconcileMs += Date.now() - _recT;
				}
				const io = this.ioTiming;
				const s2 = (ms: number) => (ms / 1000).toFixed(1) + 's';
				this.onLog?.(
					`[耗时] 主线程：规则 ${s2(io.drcMs)}，焊盘 ${s2(io.padMs)}，清旧走线 ${s2(io.clearMs)}，静态障碍 ${s2(io.staticMs)}，规划等待 ${s2(io.planMs)}，写入 ${io.writes} 次/${io.prims} 图元 ${s2(io.writeMs)}（建图元 ${s2(io.createMs)}，删旧/按网扫描 ${s2(io.deleteMs)}），收尾清理重写 ${s2(io.finalizeMs)}（重写 ${io.finalRewrites} 网，跳过 ${io.finalSkips} 网），排空等待 ${s2(io.flushMs)}，画布核对 ${s2(io.reconcileMs)}`,
					'info',
				);
			}

			// 混合模式：引擎失败网委托内置自动布线器（BETA API）。内置路由器
			// 对残留网的处理与画布上已有铜皮天然兼容（existingPrimitiveMode
			// 默认保留），case9 实测 7 个失败网委托后 Via 错误 9 → 5（约 4 网
			// 被接通）。耗时不可控（case12 的 29 网委托 >590s 未完成），故为
			// 显式选项（hybridDelegate，默认关）。
			if (this.currentOptions?.hybridDelegate && !this.shouldCancel &&
				Array.isArray(result.failed) && result.failed.length) {
				this.onProgress?.({
					stage: '委托内置路由器',
					percentage: 99,
					message: `内置路由器处理 ${result.failed.length} 个残留网络（耗时不可控）...`,
				});
				try {
					const dr = await eda.pcb_Document.autoRouting({ RoutingNets: result.failed });
					if (!dr || typeof dr !== 'object') {
						this.onLog?.(`委托内置路由器返回异常：${JSON.stringify(dr) ?? 'undefined'}（BETA API 静默失败，跳过委托）`, 'warn');
					} else {
						this.onLog?.(
							`委托内置路由器：成功 ${dr.successNetsCount}/${dr.totalNetsCount}（${Math.round((dr.duration || 0) / 1000)}s），未解 ${(dr.failedNets ?? []).length}`,
							dr.successNetsCount ? 'success' : 'warn',
						);
					}
				} catch (err) {
					this.onLog?.('委托内置路由器失败：' + (err instanceof Error ? err.message : String(err)), 'error');
				}
			}

			// DRC 终检：进度窗「DRC」格显示最终违规总数（完成/混合委托后画布已定型）
			if (!this.shouldCancel) {
				this.onProgress?.({ stage: '检查 DRC', percentage: 99, message: '正在进行 DRC 检查...' });
				try {
					const drcTree = await eda.pcb_Drc.check(true, false, true);
					this.drcViolations = countDrcViolations(drcTree);
				} catch {
					this.drcViolations = null;   // 检查失败不阻断完成上报
				}
			}

			// 以规划结果为准刷新统计
			if (!this.shouldCancel) {
				this.routedNames = new Set(result.routedNets);
				this.failedNames = new Set(result.failed);
				this.emitStats();
			}

			const stats = this.snapshotStats();
			// 诊断出口：E2E/测试台审计引擎终态用（逐网 prims/vias）
			(this as unknown as { lastResult?: PlanningResult }).lastResult = result;
			// RRouter 布通率偏低时建议切换内置引擎（需求：引擎选择引导）
			if (!this.shouldCancel && this.totalNets > 0 && result.failed.length / this.totalNets >= 0.15) {
				this.onLog?.(
					`RRouter 布通率偏低（${this.totalNets - result.failed.length}/${this.totalNets}）：建议在参数弹窗顶部切换 JRouter / HRouter（EDA 内置引擎，密排板布通率更高）`,
					'warn',
				);
			}
			// 终态百分比 = 布通网络数 / 总网络数（有失败网时不再显示 100%）
			const doneNets = result.routedNets?.length ?? 0;
			const allNets = Math.max(1, this.totalNets || doneNets + (result.failed?.length ?? 0));
			const donePct = Math.min(100, Math.floor((doneNets / allNets) * 100));
			this.onProgress?.({
				stage: this.shouldCancel ? '已停止' : '完成',
				percentage: this.shouldCancel ? Math.min(99, donePct) : donePct,
				message: this.shouldCancel
					? `布线已停止：${doneNets}/${allNets} 网布通`
					: `布线完成：${doneNets}/${allNets} 网布通`,
			});

			return {
				...stats,
				cancelled: this.shouldCancel,
				failed: result.failed,
			};
		} catch (error) {
			routeFailed = true;
			console.error('[RRouter] 布线错误:', error);
			this.onLog?.('布线失败: ' + (error instanceof Error ? error.message : String(error)), 'error');
			throw error;
		} finally {
			if (this.cancelTimer) {
				clearTimeout(this.cancelTimer);
				this.cancelTimer = null;
			}
			this.engine = null;
			this.forceFinish = null;
			// 停止/出错/正常收尾统一：先封住节拍并等在途 preview 写入结束，
			// 再允许下一轮重跑（避免旧批次在下一轮开始后继续往画布写旧几何）。
			this.finalizing = true;
			this.stopLiveTimer();
			await this.waitLiveFlush();
			this.finalizing = false;
			this.isRouting = false;
			// 2026-12-27：正常完成**不 terminate**——进度窗「重跑」复用同一个 Worker/已加载的
			// WASM 实例。EDA 沙箱里重新创建 Worker 再握手曾实测 wasm-ready 超时（9973042），
			// 而之前改为每次结束 terminate 就导致连续点重跑 3 次后 WASM 加载失败 + 回退主线程
			// 同步求解白屏。停止/关窗（shouldCancel）或出错才立即销毁；用户关闭进度窗时由
			// 门面调用 releaseWorker() 释放，避免旧模块残留 Worker 泄漏。
			if (this.shouldCancel || routeFailed) this.dropWorker();
		}
	}

	/**
	 * 给 Worker 送 .wasm 字节并握手（求解内核固定 WASM，无 TS 回退）。
	 * 返回是否成功加载 —— 失败则后续求解直接判无解。
	 */
	private async tryInitWasm(worker: Worker): Promise<boolean> {
		// 同一个常驻 Worker 已握手成功：重跑/再次布线直接复用，不再重复传 wasm
		if (this.wasmWorker === worker) return true;
		const bytes = await readExtensionFileBytes('dist/rb-solver.wasm');
		if (!bytes) {
			// 读不到 .wasm 也要通知 Worker：Worker 收到空字节会走「加载失败」分支，
			// 无 TS 回退 → 后续注入点直接判无解。
			const tail = '禁止回退 → 本次布线将判无解';
			console.warn('[RRouter] [WASM] 主线程：读不到 dist/rb-solver.wasm，' + tail);
			this.onLog?.(`[WASM] 求解内核：读不到 dist/rb-solver.wasm，${tail}`, 'warn');
			// 不再弹 Toast（用户反馈：WASM 内核提示是干扰信息）；错误已记入 onLog/console
			await this.initWasmInWorker(worker, new Uint8Array(0));
			return false;
		}
		const wasmLen = bytes.byteLength;
		const res = await this.initWasmInWorker(worker, bytes);
		if (res.ok) {
			this.wasmWorker = worker;
			this.onLog?.('[WASM] 求解内核：已加载启用（后续求解由 WASM 执行）', 'info');
			// bytes.buffer 已 transfer 给 Worker，不能再读 byteLength（会显示 0）
			console.log(`[RRouter] [WASM] 主线程：dist/rb-solver.wasm（${wasmLen} bytes）已送入 Worker，WASM 求解内核已启用 ✅`);
		} else if (res.error === '已停止' || this.shouldCancel) {
			// 用户在握手期间停止/关窗：不算加载失败，静默丢弃 Worker
			if (this.worker === worker) this.dropWorker();
			console.log('[RRouter] [WASM] 主线程：初始化握手被用户停止');
		} else {
			// 任何握手失败（超时 / Worker 错误 / 模块实例化异常）都丢弃这个 Worker：
			// 留着可能处于半坏状态，下次重跑直接重建并重新握手，不依赖上次失败状态。
			if (this.worker === worker) this.dropWorker();
			const tail = '，禁止回退 → 本次布线将判无解';
			console.warn(`[RRouter] [WASM] 主线程：WASM 求解内核加载失败 —— ${res.error ?? '未知原因'}`);
			this.onLog?.(`[WASM] 求解内核：加载失败（${res.error ?? '未知原因'}）${tail}`, 'warn');
		}
		return res.ok;
	}

	/**
	 * 给 Worker 送 .wasm 字节并等待 ack。
	 * 超时 15s（实例化正常在毫秒级；超时说明模块有问题，不能拖住布线）。
	 */
	private initWasmInWorker(worker: Worker, bytes: Uint8Array): Promise<{ ok: boolean; error?: string }> {
		return new Promise<{ ok: boolean; error?: string }>((resolve) => {
			let settled = false;
			const finish = (ok: boolean, error?: string): void => {
				if (settled) return;
				settled = true;
				clearTimeout(timer);
				if (poll) clearInterval(poll);
				worker.onmessage = null;
				worker.onerror = null;
				resolve({ ok, error });
			};
			let poll: ReturnType<typeof setInterval> | null = null;
			const timer = setTimeout(() => finish(false, '等待 Worker wasm-ready 超时（15s）'), 15000);
			// 用户停止/关闭弹窗会 terminate Worker：onerror 不一定触发，轮询取消标志避免干等 15s
			poll = setInterval(() => { if (this.shouldCancel) finish(false, '已停止'); }, 200);
			worker.onmessage = (ev: MessageEvent) => {
				if (ev.data?.type === 'wasm-ready') finish(!!ev.data.ok, ev.data.error);
			};
			worker.onerror = (ev) => finish(false, `Worker 错误：${(ev as ErrorEvent)?.message ?? '未知'}`);
			try {
				// transfer 字节所有权：避免主线程再持有这份 .wasm
				worker.postMessage({ type: 'init-wasm', bytes: bytes.buffer }, [bytes.buffer]);
			} catch (err) {
				finish(false, 'postMessage 失败：' + (err instanceof Error ? err.message : String(err)));
			}
		});
	}

	/** 在 Worker 中规划；每完成一个网络即把结果交给主线程写入 */
	private planInWorker(worker: Worker, input: PlanningInput): Promise<PlanningResult> {
		return new Promise<PlanningResult>((resolve, reject) => {
			let settled = false;
			this.worker = worker;

			const finish = (fn: () => void): void => {
				if (settled) return;
				settled = true;
				this.forceFinish = null;
				// 停止路径不等写入队列排空（用户语义：几十 ms 内结束，画布保留现状）
				if (this.shouldCancel) { fn(); return; }
				// 等实时写入队列清空再收尾
				this.applyIdle().then(fn, fn);
			};

			this.forceFinish = () => finish(() => resolve({
				nets: [],
				vias: [],
				failed: [...this.failedNames],
				partial: [],
				routedNets: [...this.routedNames],
				logs: [],
			}));

			worker.onmessage = (event: MessageEvent) => {
				const msg = event.data as any;
				if (!msg) return;
				switch (msg.type) {
					case 'log':
						this.onLog?.(msg.message, msg.level);
						break;
					case 'progress':
						this.onProgress?.({
							stage: '规划中',
							percentage: msg.percentage,
							message: msg.message,
						});
						break;
					case 'net':
						if (msg.ok !== false) {
							this.routedNames.add(msg.name);
							this.failedNames.delete(msg.name);
						} else {
							this.routedNames.delete(msg.name);
							this.failedNames.add(msg.name);
						}
						if (msg.pads) {
							this.netPadStats.set(msg.name, {
								total: Number(msg.pads.total) || 0,
								routed: Number(msg.pads.routed) || 0,
							});
						}
						this.enqueueWrite('net:' + msg.name, () => this.applyNet(msg.name, msg.prims ?? [], msg.vias ?? [], msg.ok !== false));
						break;
					case 'ripup':
						for (const name of msg.names ?? []) {
							this.routedNames.delete(name);
							this.failedNames.add(name);
							const padStat = this.netPadStats.get(name);
							if (padStat) padStat.routed = 0;
						}
						this.enqueueWrite('ripup:' + (msg.names ?? []).join(','), () => this.applyRipup(msg.names ?? []));
						break;
					case 'done':
						finish(() => resolve(msg.result as PlanningResult));
						break;
					case 'error':
						finish(() => reject(new Error(msg.message ?? 'Worker 规划失败')));
						break;
					default:
						break;
				}
			};

			worker.onerror = (event: ErrorEvent) => {
				const message = event?.message || 'Worker 运行出错';
				// Worker 已崩：丢弃常驻引用，避免下次重跑复用一个死 Worker
				if (this.worker === worker) this.dropWorker();
				finish(() => reject(new Error(message)));
			};

			worker.postMessage({ type: 'plan', input });
		});
	}

	// ── 画布写入 ────────────────────────────────

	/** 实时模式：替换该网络的画布图元；预览关闭时仅暂存 */
	private async applyNet(name: string, prims: RenderedPrim[], vias: PlannedVia[], ok: boolean): Promise<void> {
		if (this.finalizing) return;   // 收尾后不再接受逐网消息
		if (!ok) {
			// 失败网络的残缺图元不写入，避免半截走线
			if (this.currentOptions?.livePreview !== false) await this.deleteNet(name);
			else this.pendingPlanned.delete(name);
			return;
		}
		// 记录该网最终规划（收尾对账用它全量清写，见 run() 末尾）
		this.pendingPlanned.set(name, { prims, vias });
		if (this.currentOptions?.livePreview === false) {
			this.netGeom.set(name, { segments: prims.length, vias: vias.length });
			this.emitStats();
			return;
		}
		// 全局节拍刷新：画布按节拍批量刷新（桌面端 5 秒、浏览器版 12 秒）。不再「引擎报一次
		// 就写一次」——撕毁重试中同一网络一轮会输出 5+ 次，每次都 delete+create
		// 全部图元并触发 EDA 重算飞线，是预览模式最大的时间开销。现在是把期间
		// 累积的最新几何存进 livePending，节拍到了一次性批量写入。
		// 最终几何仍由收尾对账（引擎终态）保证，刷新节拍不会丢更新。
		this.livePending.set(name, { prims, vias });
		this.ensureLiveTimer();
	}

	private async applyRipup(names: string[]): Promise<void> {
		if (this.finalizing) return;
		for (const name of names) {
			this.netGeom.delete(name);
			this.pendingPlanned.delete(name);
			this.lastWriteAt.delete(name);
			this.netWrittenSig.delete(name);
			if (this.currentOptions?.livePreview === false) continue;
			// 删除也进节拍队列（立即删同样触发 EDA 重算），prims 为空表示删除
			this.livePending.set(name, { prims: [], vias: [] });
			this.ensureLiveTimer();
		}
		this.emitStats();
	}

	/**
	 * 按 id 删除图元前先剔除画布上已不存在的 id。
	 *
	 * EDA 在 create 同网铜时会就地合并/拆分走线，之前记录的旧 id 会失效；
	 * 直接把这些 id 传给 delete() 会抛 `PcbApiError [PRIMITIVE_NOT_FOUND]`
	 * （真机实测：布线过程中反复报「以下导线不存在…可能已被删除」）。
	 * 先用 get(ids) 查回真实存在的图元再删，避免触发该错误。
	 * 返回实际删除的条数；查询/删除失败只 warn 不抛（后续有按网络扫描兜底）。
	 */
	private async deleteExisting(
		cls: 'pcb_PrimitiveLine' | 'pcb_PrimitiveArc' | 'pcb_PrimitiveVia',
		ids: string[],
	): Promise<number | null> {
		if (!ids.length) return 0;
		const api: any = (eda as any)?.[cls];
		if (!api || typeof api.delete !== 'function') return 0;
		let exist = ids;
		try {
			if (typeof api.get === 'function') {
				const found = await api.get(ids);
				const arr = Array.isArray(found) ? found : (found ? [found] : []);
				const have = new Set<string>();
				for (const o of arr) {
					const id = primitiveIdOf(o);
					if (id) have.add(id);
				}
				exist = ids.filter((id) => have.has(id));
			}
		} catch { /* get 不可用/失败：按原 id 集合删，失败由下面 catch 吞掉 */ }
		if (!exist.length) return 0;
		try {
			const res = await api.delete(exist);
			// 浏览器/部分版本 delete 失败返回 false 而不是抛错（文档 returns boolean）
			if (res === false) return null;
			return exist.length;
		} catch (err) {
			console.warn(`[RRouter] 删除 ${cls} 失败:`, err);
			return null;   // 删除失败：调用方需按网络名扫描兜底
		}
	}

	/** 删除某网络已写入画布的全部图元（ID 批量删除 + 按网络扫描兜底） */
	private deleteNet(name: string): Promise<void> {
		return this.withCanvasLock(() => this.deleteNetLocked(name));
	}

	/** 写画布互斥锁：writeNet/deleteNet 串行，保证命令组同一时间只有一个打开 */
	private canvasWriteChain: Promise<void> = Promise.resolve();
	private withCanvasLock<T>(fn: () => Promise<T>): Promise<T> {
		const run = this.canvasWriteChain.then(fn, fn);
		this.canvasWriteChain = run.then(() => undefined, () => undefined);
		return run;
	}

	private async deleteNetLocked(name: string): Promise<void> {
		const _dT = Date.now();
		const rec = this.netPrimIds.get(name);
		this.netPrimIds.delete(name);
		this.netWrittenSig.delete(name);
		let needScan = !rec;
		if (rec) {
			// ID 批量删除成功就不做全文档扫描：purgeNetFromDocument 的 3 类 getAll
			// 在全板逐网重复调用是主线程 IO 的大头（实测删旧/扫描 9.8s）。
			// EDA 批量删除偶发只生效一部分的残留，由收尾 purgeManagedNets 与
			// reconcileCanvas 兜底清理。
			if (rec.lines.length && (await this.deleteExisting('pcb_PrimitiveLine', rec.lines)) === null) needScan = true;
			if (rec.arcs.length && (await this.deleteExisting('pcb_PrimitiveArc', rec.arcs)) === null) needScan = true;
			if (rec.vias.length && (await this.deleteExisting('pcb_PrimitiveVia', rec.vias)) === null) needScan = true;
		}
		if ((globalThis as any).__RB_PROFILE_WRITE__) console.log(`[RRouter] [prof-del] ${name} ms=${Date.now() - _dT} rec=${rec ? rec.lines.length + '/' + rec.arcs.length + '/' + rec.vias.length : 'none'} scan=${needScan}`);
		if (!needScan) { this.touchedNets.delete(name); this.ioTiming.deleteMs += Date.now() - _dT; return; }
		if (rec) this.needsCanvasAudit = true;   // 按 ID 删除失败 → 收尾核对兜底
		if (!rec && !this.touchedNets.has(name)) { this.ioTiming.deleteMs += Date.now() - _dT; return; }

		const leftover = await this.purgeNetFromDocument(name);
		if (leftover > 0) {
			this.onLog?.(`已清理网络 ${name} 的 ${leftover} 个残留图元`, 'info');
		}
		this.touchedNets.delete(name);
		this.ioTiming.deleteMs += Date.now() - _dT;
	}

	/**
	 * 清理既有布线（重跑 / 开始布线前的「重新布线」语义）。
	 *
	 * 首选 EDA 原生 `pcb_Document.clearRouting('all')`：一次性清除整板导线/圆弧/过孔
	 *（实测 1ms 级别，不用逐网 get+delete）；排除网络（GND/手动排除）的既有走线必须
	 * 保留 —— 只有这些网络在画布上确实有铜时，才回退到按网络批量删除（3 类 getAll
	 * + 3 次批量 delete，仍然不是逐根删）。
	 */
	private async clearCanvasRouting(
		netNames: Set<string>,
		excluded: Set<string>,
	): Promise<{ nets: number; prims: number; viaApi: boolean }> {
		if (excluded.size && await this.canvasHasPrimitivesOf(excluded)) {
			const r = await this.purgeNetsBatch(netNames);
			return { ...r, viaApi: false };
		}
		const docApi: any = (eda as any)?.pcb_Document;
		if (docApi && typeof docApi.clearRouting === 'function') {
			try {
				const ok = await docApi.clearRouting('all');
				if (ok) return { nets: netNames.size, prims: 0, viaApi: true };
				console.warn('[RRouter] pcb_Document.clearRouting 返回 false，回退按网络批量清理');
			} catch (err) {
				console.warn('[RRouter] pcb_Document.clearRouting 调用失败，回退按网络批量清理:', err);
			}
		}
		const r = await this.purgeNetsBatch(netNames);
		return { ...r, viaApi: false };
	}

	/** 指定网络集合在画布上是否存在导线/圆弧/过孔（用于判断排除网络能否保留） */
	private async canvasHasPrimitivesOf(netNames: Set<string>): Promise<boolean> {
		for (const cls of ['pcb_PrimitiveLine', 'pcb_PrimitiveArc', 'pcb_PrimitiveVia'] as const) {
			try {
				const items = await (eda as any)[cls].getAll();
				for (const it of items ?? []) {
					if (netNames.has(canvasObjNet(it))) return true;
				}
			} catch { /* 某类读取失败不阻断 */ }
		}
		return false;
	}

	/**
	 * 批量清理一组网络的既有走线/过孔（重新布线语义）。
	 * 一次扫描文档按网络名过滤，避免逐网 getAll 的 O(网数 × 图元数) 开销。
	 */
	private async purgeNetsBatch(netNames: Set<string>): Promise<{ nets: number; prims: number }> {
		const hits = new Set<string>();
		let prims = 0;
		const collect = async (getAll: () => Promise<any[]>, del: (ids: string[]) => Promise<unknown>) => {
			try {
				const list = await getAll();
				const ids: string[] = [];
				for (const it of list ?? []) {
					const n = canvasObjNet(it);
					if (!n || !netNames.has(n)) continue;
					const id = primitiveIdOf(it);
					if (id) { ids.push(id); hits.add(n); }
				}
				if (ids.length) {
					const res = await del(ids);
					if (res === false) {
						// 浏览器版 delete 失败返回 false：标记画布核对，避免旧走线残留
						this.needsCanvasAudit = true;
					} else {
						prims += ids.length;
					}
				}
			} catch { /* 该类图元读取/删除失败不影响其它 */ }
		};
		await collect(() => eda.pcb_PrimitiveLine.getAll(), (ids) => eda.pcb_PrimitiveLine.delete(ids));
		await collect(() => eda.pcb_PrimitiveArc.getAll(), (ids) => eda.pcb_PrimitiveArc.delete(ids));
		await collect(() => eda.pcb_PrimitiveVia.getAll(), (ids) => eda.pcb_PrimitiveVia.delete(ids));
		return { nets: hits.size, prims };
	}

	/**
	 * 画布 ↔ 引擎终态兜底核对。
	 * EDA 的按 ID 删除偶发漏删、重复写入会留下同坐标幽灵过孔（引擎侧已去重，
	 * 画布仍在 → EDA DRC 照样报 Track to Via）。这里按终态扫描：删掉多余的
	 * 过孔，走线数量不符的整网重写（每个网最多重写一次，防止死循环）。
	 */
	private async reconcileCanvas(result: PlanningResult): Promise<void> {
		const primsOf = new Map<string, RenderedPrim[]>();
		const viasOf = new Map<string, PlannedVia[]>();
		for (const n of result.nets) primsOf.set(n.name, n.prims);
		for (const v of result.vias) {
			const arr = viasOf.get(v.net) ?? [];
			arr.push(v);
			viasOf.set(v.net, arr);
		}
		const managed = new Set<string>([...this.touchedNets, ...this.netPrimIds.keys(), ...primsOf.keys(), ...viasOf.keys()]);
		const rewritten = new Set<string>();
		for (let round = 0; round < 3; round++) {
			let changed = 0;
			// 1) 过孔：不在终态里的、超额的，一律删除
			try {
				const want = new Map<string, number>();
				for (const v of result.vias) {
					const k = `${v.net}|${v.x.toFixed(1)}|${v.y.toFixed(1)}`;
					want.set(k, (want.get(k) ?? 0) + 1);
				}
				const seen = new Map<string, number>();
				const del: string[] = [];
				for (const v of (await eda.pcb_PrimitiveVia.getAll()) ?? []) {
					const nv = normalizeViaObj(v);
					const net = nv.net;
					if (!managed.has(net)) continue;
					const x = nv.x;
					const y = nv.y;
					if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
					const k = `${net}|${x!.toFixed(1)}|${y!.toFixed(1)}`;
					const remain = want.get(k) ?? 0;
					const used = seen.get(k) ?? 0;
					const id = nv.primitiveId;
					if (!remain || used >= remain) { if (id) del.push(id); }
					else seen.set(k, used + 1);
				}
				if (del.length) {
					await eda.pcb_PrimitiveVia.delete(del);
					changed += del.length;
					this.onLog?.(`画布核对：删除 ${del.length} 个多余过孔`, 'info');
				}
			} catch { /* ignore */ }
			// 2) 走线/圆弧数量核对：不符的整网重写。
			// 期望数必须按 **mergePrims 之后** 的数量（与 writeNet 的写入口径
			// 一致）：原始数量含共线/重叠段，合并后变少 —— 拿原始数当期望
			// 会把「合并变少」误判成丢图元（每轮白白整网重写 3 遍），反而把
			// 真正的静默丢失淹没在噪声里（实测 VDD3V3 丢 88 段没被发现）。
			try {
				const lines = (await eda.pcb_PrimitiveLine.getAll()) ?? [];
				const arcs = (await eda.pcb_PrimitiveArc.getAll()) ?? [];
				const count = new Map<string, number>();
				for (const l of lines as any[]) { const n = canvasObjNet(l); if (managed.has(n)) count.set(n, (count.get(n) ?? 0) + 1); }
				for (const a of arcs as any[]) { const n = canvasObjNet(a); if (managed.has(n)) count.set(n, (count.get(n) ?? 0) + 1); }
				const rewrite: string[] = [];
				for (const name of managed) {
					if (rewritten.has(name)) continue;
					const expect = mergePrims(primsOf.get(name) ?? []).length;
					const actual = count.get(name) ?? 0;
					if (actual !== expect) rewrite.push(name);
				}
				if (rewrite.length) {
					// 批量清理一次（3 类全扫）代替逐网 purgeNetFromDocument（每网 3 类 × 2 轮）
					await this.purgeManagedNets(new Set(rewrite));
					const items: Array<{ name: string; ps: RenderedPrim[]; vs: PlannedVia[] }> = [];
					for (const name of rewrite) {
						rewritten.add(name);
						this.netPrimIds.delete(name);
						this.touchedNets.delete(name);
						const ps = primsOf.get(name) ?? [];
						if (ps.length) items.push({ name, ps, vs: viasOf.get(name) ?? [] });
						changed++;
					}
					if (items.length) {
						// 核对重写的网也合进一个命令组一次提交
						await this.withCanvasLock(() => this.withCommandGroup(`RRouter 画布核对重写 ${items.length} 网`, async () => {
							for (const it of items) {
								await this.deleteNetLocked(it.name);
								await this.createNetPrimitivesLocked(it.name, it.ps, it.vs);
							}
						}));
					}
				}
				if (rewrite.length) this.onLog?.(`画布核对：重写 ${rewrite.length} 个网络（数量与引擎终态不符）`, 'warn');
			} catch { /* ignore */ }
			if (!changed) break;
			await new Promise(r => setTimeout(r, 200));
		}
	}

	/** 一次性清理多个网络的全部图元（各扫描一次，批量删除） */
	private async purgeManagedNets(nets: Set<string>): Promise<number> {
		if (!nets.size) return 0;
		let removed = 0;
		const classes = ['pcb_PrimitiveLine', 'pcb_PrimitiveArc', 'pcb_PrimitiveVia'] as const;
		// 最多两轮：delete 返回 false/抛错（浏览器版批量删除偶发只生效一部分或失败）
		// 时重扫一轮再删；仍失败则标记画布核对兜底。
		for (let round = 0; round < 2; round++) {
			let retry = false;
			for (const cls of classes) {
				try {
					const items = await (eda as any)[cls].getAll();
					const ids = (items ?? [])
						.map((o: any) => ({ o, net: canvasObjNet(o), id: primitiveIdOf(o) }))
						.filter((e: any) => e.id && nets.has(e.net))
						.map((e: any) => e.id);
					if (ids.length) {
						const res = await (eda as any)[cls].delete(ids);
						if (res === false) retry = true;
						else removed += ids.length;
					}
				} catch { retry = true; }
			}
			if (!retry) break;
			if (round === 1) {
				this.needsCanvasAudit = true;
				console.warn('[RRouter] 批量清理残留图元失败，已标记画布核对');
			} else {
				await new Promise(r => setTimeout(r, 80));
			}
		}
		return removed;
	}
	/** 按网络名扫描文档并删除其全部图元，返回实际发现的残留数量 */
	private async purgeNetFromDocument(name: string): Promise<number> {
		let removed = 0;
		for (let round = 0; round < 2; round++) {
			let batch = 0;
			let didWork = false;
			let failed = false;
			const idsOfNet = (list: any[] | null | undefined): string[] => (list ?? [])
				.map((it: any) => ({ net: canvasObjNet(it), id: primitiveIdOf(it) }))
				.filter((e: any) => e.id && e.net === name)
				.map((e: any) => e.id);
			const sweep = async (
				cls: 'pcb_PrimitiveLine' | 'pcb_PrimitiveArc' | 'pcb_PrimitiveVia',
			): Promise<void> => {
				try {
					const ids = idsOfNet(await eda[cls].getAll());
					if (!ids.length) return;
					didWork = true;
					const res = await eda[cls].delete(ids);
					if (res === false) failed = true;
					else batch += ids.length;
				} catch { failed = true; }
			};
			await sweep('pcb_PrimitiveLine');
			await sweep('pcb_PrimitiveArc');
			await sweep('pcb_PrimitiveVia');
			removed += batch;
			if (failed) this.needsCanvasAudit = true;
			// 删除失败或有删除动作：等画布应用后重扫一轮兜底（浏览器版偶发只删一部分）
			if (!failed && !didWork) break;
			if (round === 0) await new Promise(r => setTimeout(r, failed ? 150 : 40));
		}
		return removed;
	}

	/**
	 * 把一组画布修改包进 EDA 命令组（beginCommandGroup/commitCommandGroup）：
	 * 整个组只触发一次画布提交/生效（EDA v4.1.93+ BETA API 实测），组内抛错则
	 * 整体 rollback（「动作绝不净损失」）。客户端不支持命令组或开启失败时退化
	 * 为直接执行。
	 */
	private async withCommandGroup<T>(label: string, fn: () => Promise<T>): Promise<T> {
		const docApi: any = (eda as any)?.pcb_Document;
		let gid: string | null = null;
		if (docApi && typeof docApi.beginCommandGroup === 'function') {
			try {
				const gr = await docApi.beginCommandGroup(label);
				gid = gr && typeof gr === 'object' ? gr.groupId : gr;
				if (typeof gid !== 'string' || !gid) gid = null;
			} catch {
				gid = null;
			}
		}
		let ok = false;
		try {
			const r = await fn();
			ok = true;
			return r;
		} finally {
			if (gid) {
				try {
					if (ok) {
						const committed = await docApi.commitCommandGroup(gid);
						// 浏览器版/部分版本提交失败返回 false：命令组未生效，画布与
						// 预期不一致 → 标记收尾核对兜底（2026-12-27 浏览器慢写排查）
						if (committed === false) {
							this.needsCanvasAudit = true;
							console.warn(`[RRouter] 命令组提交返回 false (${label})，已标记画布核对`);
						}
					} else {
						await docApi.rollbackCommandGroup(gid);
					}
				} catch (err) {
					if (ok) this.needsCanvasAudit = true;
					console.warn(`[RRouter] 命令组${ok ? '提交' : '回滚'}失败 (${label}):`, err);
				}
			}
		}
	}

	/** 写入一个网络的图元（先删除旧图元，再按链式顺序接续创建） */
	private writeNet(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force = false): Promise<void> {
		return this.withCanvasLock(() => this.writeNetLocked(name, primsRaw, vias, force));
	}

	private async writeNetLocked(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force = false): Promise<void> {
		// 把「删旧 + 建过孔 + 建走线」包成一个事务，只触发一次画布提交/撤销单元；
		// 同一时间只允许一个打开的命令组 —— 外层 withCanvasLock 已保证串行。
		await this.withCommandGroup(`RRouter ${name}`, async () => {
			await this.deleteNetLocked(name);
			if (this.currentOptions?.livePreview === false && !force) return;
			await this.createNetPrimitivesLocked(name, primsRaw, vias);
		});
	}

	/**
	 * 仅创建并登记一个网络的图元（不删旧、不开关命令组，调用方负责事务与删除）。
	 * 供 writeNetLocked 与「后处理批量重写」共用：批量重写时全部网络共用一个命令组，
	 * 避免逐网 commit 导致的画布反复重绘闪烁。
	 */
	private async createNetPrimitivesLocked(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[]): Promise<void> {
		const _wT = Date.now();
		// 线宽按网络从设计规则取（网络规则 Track 字段）；无规则网用参数窗默认线宽
		const drcWidth = this.routeDrc ? traceWidthForNet(this.routeDrc, name) : (this.currentOptions?.traceWidthMil ?? 10);
		const prims = mergePrims(primsRaw);
		const rec: PrimIdRecord = { lines: [], arcs: [], vias: [] };
		this.netPrimIds.set(name, rec);
		let missed = 0;
		// EDA 的 create 偶发静默失败（返回 null 不抛错）：立即重试一次，
		// 仍失败计入 missed —— 终态审计与 reconcileCanvas 靠它发现丢图元
		const retryCreate = async (fn: () => Promise<unknown>): Promise<unknown> => {
			let r = await fn();
			if (!r) {
				missed++;
				await new Promise(res => setTimeout(res, 20));
				r = await fn();
			}
			return r;
		};
		// 并发插入：EDA 的 create 是逐次跨进程调用（实测单次 ~14ms，100 条串行
		// 1.45s、并发 100 条 0.33s，约 4.4×）。没有批量 create API，所以按固定
		// 并发窗口并发发 create，同时保持「先过孔后走线」的先后约束。
		// 浏览器版降到 4 并发 + 每槽让出事件循环：2026-12-27 实测桌面端 32 并发
		// 没问题，但浏览器 EDA 的 create 走 JS 管线，32 并发会排队积压，删除/重建
		// 来不及应用导致旧导线残留叠画（Edge 10min、Chrome 再跑 1m38s 有 13 DRC）。
		const browser = isBrowserRuntime();
		const CONCURRENCY = browser ? 4 : 32;
		const runPool = async <T>(items: T[], worker: (it: T, idx: number) => Promise<void>): Promise<void> => {
			let next = 0;
			const lanes = Array.from({ length: Math.min(CONCURRENCY, items.length) }, async () => {
				while (next < items.length) {
					const idx = next++;
					await worker(items[idx], idx);
					// 浏览器版：每个创建动作后让出一次宏任务，给画布应用/重绘留时间
					if (browser) await breathe();
				}
			});
			await Promise.all(lanes);
		};
		const _cT = Date.now();

		// 先建过孔再建走线：EDA 不会把已存在的走线自动连接到后创建的过孔
		await runPool(vias, async (via) => {
			try {
				const created = await retryCreate(() => eda.pcb_PrimitiveVia.create(via.net, via.x, via.y, via.hole, via.dia));
				const id = primitiveIdOf(created);
				if (created) rec.vias.push(id || created);
			} catch (err) {
				console.warn(`[RRouter] 创建过孔失败 (${via.net}):`, err);
			}
		});

		let written = 0;
		// 预计算写入动作：按融合后的顺序生成线段/圆弧（起点按规划折点连续，
		// 不再依赖上一条 create 的返回坐标，从而可以并发）
		type WriteOp = { kind: 'line'; layer: number; sx: number; sy: number; ex: number; ey: number }
			| { kind: 'arc'; layer: number; sx: number; sy: number; ex: number; ey: number; deg: number };
		const ops: WriteOp[] = [];
		let lastEnd: { x: number; y: number } | null = null;
		for (const pr of prims) {
			if (pr.kind === 'line') {
				// 极短线段也不能丢：它是切线链的接续段，丢了会断网
				let sx = pr.x1!, sy = pr.y1!;
				const ex = pr.x2!, ey = pr.y2!;
				if (lastEnd && Math.hypot(sx - lastEnd.x, sy - lastEnd.y) < 0.5) {
					sx = lastEnd.x; sy = lastEnd.y;
				}
				ops.push({ kind: 'line', layer: pr.layer, sx, sy, ex, ey });
				lastEnd = { x: ex, y: ey };
			} else {
				const deg = (pr.sweep ?? 0) * 180 / Math.PI;
				let sx = pr.cx! + pr.r! * Math.cos(pr.startAngle!);
				let sy = pr.cy! + pr.r! * Math.sin(pr.startAngle!);
				const sweep = pr.sweep ?? 0;
				const ex = pr.cx! + pr.r! * Math.cos(pr.startAngle! + sweep);
				const ey = pr.cy! + pr.r! * Math.sin(pr.startAngle! + sweep);
				// 极小的弧：降级为等效直线段（不能跳过，否则切线链断网）
				if (Math.abs(deg) < 0.05) {
					if (lastEnd && Math.hypot(sx - lastEnd.x, sy - lastEnd.y) < 0.5) {
						sx = lastEnd.x; sy = lastEnd.y;
					}
					ops.push({ kind: 'line', layer: pr.layer, sx, sy, ex, ey });
					lastEnd = { x: ex, y: ey };
				} else if (Math.abs(Math.abs(deg) - 360) >= 0.05) {
					// 近整圆的弧无法用两点式表达：跳过（起终点几乎重合，不影响连通）
					if (lastEnd && Math.hypot(sx - lastEnd.x, sy - lastEnd.y) < 0.5) {
						sx = lastEnd.x; sy = lastEnd.y;
					}
					ops.push({ kind: 'arc', layer: pr.layer, sx, sy, ex, ey, deg });
					lastEnd = { x: ex, y: ey };
				}
			}
		}
		await runPool(ops, async (op) => {
			try {
				if (op.kind === 'line') {
					const created = await retryCreate(() => eda.pcb_PrimitiveLine.create(name, op.layer, op.sx, op.sy, op.ex, op.ey, drcWidth, false));
					const id = primitiveIdOf(created);
					if (created) rec.lines.push(id || created);
					written++;
				} else {
					const created = await retryCreate(() => eda.pcb_PrimitiveArc.create(name, op.layer, op.sx, op.sy, op.ex, op.ey, op.deg, drcWidth));
					const id = primitiveIdOf(created);
					if (created) rec.arcs.push(id || created);
					written++;
				}
			} catch (err) {
				console.warn(`[RRouter] 写入图元失败 (${name}):`, err);
			}
		});

		const _createMs = Date.now() - _cT;
		if ((globalThis as any).__RB_PROFILE_WRITE__) console.log(`[RRouter] [prof-write] ${name} lines/arcs=${ops.length} vias=${vias.length} create=${_createMs}ms total=${Date.now() - _wT}ms at=${Date.now() - this.startedAt}ms`);
		this.ioTiming.createMs += _createMs;
		this.ioTiming.writeMs += Date.now() - _wT;
		this.ioTiming.writes++;
		this.ioTiming.prims += written + rec.vias.length;
		this.netGeom.set(name, { segments: written, vias: rec.vias.length });
		this.netWrittenSig.set(name, this.netSig(prims, vias));
		if (rec.lines.length || rec.arcs.length || rec.vias.length) this.touchedNets.add(name);
		if (missed) {
			this.needsCanvasAudit = true;
			this.onLog?.(`写入 ${name}: ${missed} 个图元创建失败（重试后仍缺，交画布核对重写）`, 'warn');
		}
		this.emitStats();
	}

	/** 几何签名：用于跳过无变化的重写（坐标加权和 + 数量） */
	private netSig(prims: RenderedPrim[], vias: PlannedVia[]): string {
		let acc = 0;
		for (const p of prims) {
			acc += (p.x1 ?? p.cx ?? 0) * 0.37 + (p.y1 ?? p.cy ?? 0) * 0.11
				+ (p.x2 ?? p.r ?? 0) * 0.07 + (p.y2 ?? p.startAngle ?? 0) * 0.03 + (p.sweep ?? 0) * 0.5;
		}
		for (const v of vias) acc += v.x * 0.37 + v.y * 0.11;
		return prims.length + '|' + vias.length + '|' + acc.toFixed(2);
	}

	private async flushPending(): Promise<void> {
		for (const [name, planned] of this.pendingPlanned) {
			await this.writeNet(name, planned.prims, planned.vias, true);
		}
		this.pendingPlanned.clear();
	}

	// ── 统计与取消 ──────────────────────────────

	private snapshotStats(): RouteStats {
		let segments = 0;
		let vias = 0;
		for (const g of this.netGeom.values()) {
			segments += g.segments;
			vias += g.vias;
		}
		let routedPads = 0;
		let totalPads = 0;
		for (const p of this.netPadStats.values()) {
			routedPads += Math.min(p.routed, p.total);
			totalPads += p.total;
		}
		return {
			totalNets: this.totalNets,
			routedNets: this.routedNames.size,
			failedNets: this.failedNames.size,
			// 以参与布线网络的实际焊盘数为准；初始化前回退到预算值
			totalPads: totalPads || this.totalPads,
			routedPads,
			segments,
			vias,
			drcViolations: this.drcViolations,
			elapsedMs: Date.now() - this.startedAt,
		};
	}

	private emitStats(): void {
		this.onStats?.(this.snapshotStats());
	}

	cancel(): void {
		// 拉紧进行中（独立菜单 isRouting=false；或 J/H 委托布线后的拉紧后处理 isRouting=true）：
		// 优先走拉紧协同取消，已写入部分保留
		if (this.tightening) {
			this.shouldCancel = true;
			const w = this.tightenWorker;
			try { w?.terminate(); } catch { /* ignore */ }
			this.tightenWorker = null;
			if (w && this.worker === w) { this.worker = null; this.wasmWorker = null; }
			this.tightenCancel?.();
			this.tightenCancel = null;
			this.onLog?.('拉紧已停止', 'warn');
			return;
		}
		if (!this.isRouting) return;
		this.shouldCancel = true;
		// 停止语义（用户拍板）：点击停止 = 立刻杀掉 worker（几十 ms）、画布保留
		// 已写入内容、此后不再有任何写入。旧实现依赖引擎在 checkCancelled
		// 检查点协同退出 —— GND 单网求解/驱逐循环可达分钟级，期间画布还在被
		// 实时节拍继续刷，表现为「点了停止还要等很久且线还在长」。
		this.onLog?.('布线已停止', 'warn');
		this.engine?.cancel();   // 引擎协同取消（若有主线程实例）
		this.dropWorker();        // 终止并清空常驻 Worker（下次重跑会重建并重新握手）
		if (this.cancelTimer) {
			clearTimeout(this.cancelTimer);
			this.cancelTimer = null;
		}
		this.stopLiveTimer();          // 停 5s 节拍并丢弃排队几何：之后画布零写入
		this.applyPending.clear();     // 未执行的写入任务全部作废
		this.forceFinish?.();          // 立即兑现规划 Promise（不等写入队列排空）
	}

	isActive(): boolean { return this.isRouting; }

	/** 进度窗关闭/放弃后释放常驻 Worker（正常完成后保留给「重跑」复用，见 route finally） */
	releaseWorker(): void {
		if (this.isRouting || this.tightening) return;
		this.dropWorker();
	}
}
