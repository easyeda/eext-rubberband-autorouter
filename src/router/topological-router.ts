/**
 * 拓扑橡皮筋路由器（EDA 宿主侧）
 *
 * 职责划分：
 *  - 主线程：读取 DRC/焊盘/障碍、创建与删除画布图元、统计、进度回调
 *  - Worker：纯几何规划（MST、逃逸点、可视图 Dijkstra、撕毁重布、圆角）
 *
 * 规划每完成一个网络就把结果 postMessage 回主线程，主线程立即写入画布，
 * 因此用户可以在布线过程中看到走线逐步出现（动态刷新）。
 *
 * 本文件只保留类型公开出口、路由状态字段、构造与小段基础方法，以及画布
 * 数据采集（焊盘/静态障碍）；拉紧、布线主流程与画布写入按职责拆分在
 * topological-router-*.ts，经原型混入本类（declare module 接口合并保证
 * 类型检查，行为与原单文件一致）。
 */

import {
	RBObstacle,
	buildPolylineObstacle, buildPolygonObstacle,
} from './rubberband-engine';
import { DRCRules, maxTraceWidth } from './drc-rules';
import {
	Pt, WbRunState, RepresentedSet, isRepresentedExactly, isNetPadEntry,
} from './tighten-writeback';
import {
	PlanningEngine, RenderedPrim, PlannedVia, PadShape, EnginePad,
	mergePrims, isGroundNetName, isPowerNetName,
} from './planning-engine';
import { createPlanningWorker } from './worker-source';
import { parsePolygonPath } from './polygon-parse';
import { collectProhibitedRegionObstacles } from './prohibited-region';
import { RouterUiOptions, RouteStats, BoardInspection } from '../types/router-params';
import { RoutingProgress } from '../types';
import {
	viaStateCall, finiteNum, normalizeViaObj, stateField, canvasObjNet,
	normalizeLineObj, normalizeArcObj, normalizePolylineObj, normalizeFillObj,
	isBrowserRuntime, paceCanvas, breathe,
} from './topological-router-helpers';
import { installTightenRouterMethods } from './topological-router-tighten';
import { installRouteRouterMethods } from './topological-router-route';
import { installCanvasRouterMethods } from './topological-router-canvas';

/** 拉紧：随消息发给 Worker 的「不属于任何 run 的带网络走线」 */
export interface TightenTrack { net: string; layer: number; width: number; prim: RenderedPrim }

/** 拉紧：一个连续导线段（回写单元，线宽一致） */
export interface TightenRunUnit extends WbRunState {
	a: Pt;
	b: Pt;
	/** 原图元 id（只用于判断哪些图元已归入 run；回写从不按 id 删） */
	ids: string[];
}

/** 拉紧入口的可选参数：J/H 委托布线后只对已布网络做「读取 → 拉紧 → 回写」 */
export interface TightenOptions {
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
	/** 完成后是否执行 EDA DRC 检查（默认 true；J/H 后处理跟随参数窗「检查 DRC」开关） */
	checkDrc?: boolean;
}

export type ProgressCallback = (progress: RoutingProgress) => void;
export type LogCallback = (message: string, level: string) => void;
export type StatsCallback = (stats: RouteStats) => void;

export interface PrimIdRecord {
	lines: any[];
	arcs: any[];
	vias: any[];
}

export class TopologicalRouter {
	onProgress?: ProgressCallback;
	onLog?: LogCallback;
	onStats?: StatsCallback;

	isRouting = false;
	/** 拉紧已有布线进行中（独立菜单，不占 isRouting） */
	tightening = false;
	/** 拉紧 Worker（求解在此，主线程只读写画布） */
	tightenWorker: Worker | null = null;
	/** 取消时唤醒等待 Worker 的 Promise（否则终止 worker 后 await 永挂） */
	tightenCancel: (() => void) | null = null;
	shouldCancel = false;

	/** 写画布互斥锁：writeNet/deleteNet 串行，保证命令组同一时间只有一个打开 */
	canvasWriteChain: Promise<void> = Promise.resolve();

	/** 焊盘原始形状缓存（按位置键，含 pad 与 hole 与 rotation） */
	padShapeCache = new Map<string, PadShape>();

	/** 每网络已写入画布的图元 ID（用于实时替换/撕毁） */
	netPrimIds = new Map<string, PrimIdRecord>();
	/** 本轮真正写过画布的网络（用于残留清理判断） */
	touchedNets = new Set<string>();
	/** 每网络最终图形规模（统计用） */
	netGeom = new Map<string, { segments: number; vias: number }>();
	/** 非实时预览模式下暂存的规划结果 */
	pendingPlanned = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();

	/** 已布成功的网络（仅用于实时统计） */
	routedNames = new Set<string>();
	failedNames = new Set<string>();
	/** 每网络焊盘级飞线进度（total = 参与布线焊盘数，routed = 已消除全部飞线） */
	netPadStats = new Map<string, { total: number; routed: number }>();
	totalPads = 0;
	/** 最近一次 EDA DRC 检查的违规总数（null = 尚未检查/检查失败） */
	drcViolations: number | null = null;
	/**
	 * 写入异常标记：create 静默失败或按 ID 删除失败时置 true，收尾才跑一次
	 * 画布核对（reconcileCanvas）兜底。正常路径跳过核对 —— getAll 全量读 + 逐网
	 * 计数在真机约 4.6s、浏览器版更慢，且正常写入不需要它（2026-12-27 用户确认）。
	 */
	needsCanvasAudit = false;

	/**
	 * 主线程写入调度器（差量合并 + 限速）：引擎在 worker 里只管输出，
	 * 这里的写入绝不反压引擎。同网合并 = 队列中该网只保留最新任务
	 * （任务自含「删旧写新」语义，最新状态覆盖旧状态）；写入间隔让出
	 * 30ms CPU，避免 EDA 写盘的同步开销挤占 worker 的算力
	 * （实测不节流时快扫 26s → 56s）。
	 */
	/** 定稿闸门：收尾对账开始后，在途的逐网消息一律忽略（否则旧几何会把终态覆盖回去） */
	finalizing = false;
	/** 单网最后写入时刻（限频用） */
	lastWriteAt = new Map<string, number>();
	/** 单网已写入几何的签名（收尾时跳过无变化的重写） */
	netWrittenSig = new Map<string, string>();
	/** 节拍刷新的待写队列（name → 最新几何；prims 为空表示该网要删除） */
	livePending = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();
	liveTimer: ReturnType<typeof setInterval> | null = null;
	/**
	 * 画布刷新间隔：桌面端 5 秒一次（用户指定）；浏览器版延长到 12 秒。
	 * 浏览器 EDA 的 create/delete 需要时间应用，节拍过密会让多批中间态排队叠加
	 * （2026-12-27 Edge 10min / Chrome 1m38s 且残留重叠 DRC）。降低插入频率后
	 * 中间态重写次数更少，终态收尾也更容易一次落盘。
	 */
	liveIntervalMs(): number {
		return isBrowserRuntime() ? 12000 : 5000;
	}

	ensureLiveTimer(): void {
		if (this.liveTimer) return;
		this.liveTimer = setInterval(() => { void this.flushLive(); }, this.liveIntervalMs());
	}

	/** 节拍到点：把累积的最新几何批量写入画布 */
	liveFlushing = false;
	/** 当前在途的实时预览写入 Promise（收尾必须先等它结束，不能与 purge/rewrite 并发） */
	liveFlushPromise: Promise<void> | null = null;
	async flushLive(): Promise<void> {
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
	async waitLiveFlush(): Promise<void> {
		const p = this.liveFlushPromise;
		if (!p) return;
		try { await p; } catch { /* 单批写入异常已在内部 warn */ }
	}

	async flushLiveInner(): Promise<void> {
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

	stopLiveTimer(): void {
		if (this.liveTimer) {
			clearInterval(this.liveTimer);
			this.liveTimer = null;
		}
		this.livePending.clear();
	}

	applyPending = new Map<string, () => Promise<void>>();
	applyDraining = false;
	applyWaiters: Array<() => void> = [];

	enqueueWrite(key: string, task: () => Promise<void>): void {
		this.applyPending.set(key, task);   // 同 key 合并：引擎最新状态覆盖旧任务
		void this.drainApplies();
	}

	async drainApplies(): Promise<void> {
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
	applyIdle(): Promise<void> {
		if (!this.applyDraining && !this.applyPending.size) return Promise.resolve();
		return new Promise<void>(resolve => this.applyWaiters.push(resolve));
	}

	worker: Worker | null = null;
	/**
	 * 已完成 init-wasm 握手的 Worker 引用（同一个 worker 只握手/实例化一次）。
	 * 为什么常驻复用：EDA 沙箱里每次重新布线都新建 Worker 时，第二次握手会
	 * wasm-ready 超时（2026-12-27 实测），且重跑时重复编译 wasm 无意义 ——
	 * 路由/拉紧共用同一个 Worker，只有取消/出错才 terminate 重建。
	 */
	/** 本轮生效的 DRC（含网络线宽/过孔规则）；writeNet 按网络取线宽 */
	routeDrc: DRCRules | null = null;
	wasmWorker: Worker | null = null;
	/** 主线程 IO 耗时明细（route 开头清零，结束打一条 [耗时] 汇总） */
	ioTiming = { drcMs: 0, padMs: 0, clearMs: 0, staticMs: 0, planMs: 0, flushMs: 0, writeMs: 0, createMs: 0, deleteMs: 0, purgeMs: 0, finalizeMs: 0, reconcileMs: 0, writes: 0, prims: 0, finalRewrites: 0, finalSkips: 0 };
	engine: PlanningEngine | null = null;
	forceFinish: (() => void) | null = null;
	cancelTimer: ReturnType<typeof setTimeout> | null = null;

	/** 取常驻 Worker（没有则创建）；WASM 状态由 tryInitWasm 对同一个 worker 只握手一次 */
	acquireWorker(): Worker | null {
		if (this.worker) return this.worker;
		const worker = createPlanningWorker();
		if (!worker) return null;
		this.worker = worker;
		if (this.wasmWorker !== worker) this.wasmWorker = null;
		return worker;
	}

	/** 终止并丢弃 Worker（取消/错误时用）；下次 acquireWorker 会重建并重新握手 */
	dropWorker(): void {
		if (this.worker) {
			try { this.worker.terminate(); } catch { /* ignore */ }
		}
		this.worker = null;
		this.wasmWorker = null;
	}

	startedAt = 0;
	totalNets = 0;
	currentOptions: RouterUiOptions | null = null;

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
	async cachePadShapes(): Promise<void> {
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

	async collectPads(): Promise<{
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
	async detectCopperLayers(): Promise<number> {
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
	async collectStaticObstacles(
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
}

installTightenRouterMethods(TopologicalRouter.prototype);
installRouteRouterMethods(TopologicalRouter.prototype);
installCanvasRouterMethods(TopologicalRouter.prototype);
