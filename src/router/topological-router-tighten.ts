/**
 * topological-router / 拉紧已有布线（由 topological-router.ts 按职责拆出，原型混入，行为不变）
 */
import {
	WbRunState, WritebackApi, TightenWriteback, SerialQueue, splitRunByWidth,
	RepresentedSet, lineEndpointsUsable, formatTightenReport, startWorkerSession,
	widthOrDefault, mergeIssues,
	CopperIssue, StaticCopper, canvasArcToRendered,
} from './tighten-writeback';
import { DRCRules, fetchDRCRules, maxTraceWidth, countDrcViolations } from './drc-rules';
import {
	PlanningEngine, RenderedPrim, PlannedVia, EnginePad, renderedLength,
} from './planning-engine';
import { setPathSolver } from './path-solver';
import { parsePolygonPath } from './polygon-parse';
import { RoutingProgress } from '../types';
import {
	primitiveIdOf, normalizeViaObj, normalizeLineObj, normalizeArcObj,
	normalizePolylineObj, isBrowserRuntime, breathe,
} from './topological-router-helpers';
import type { TopologicalRouter, TightenTrack, TightenRunUnit, TightenOptions } from './topological-router';

declare module './topological-router' {
	interface TopologicalRouter {
		tightenCancelledSummary(nets: number): {
			nets: number; changed: number; savedMil: number; total: number; failed: number;
			aborted: boolean; verified: number; issues: CopperIssue[]; message: string; cancelled: boolean;
			segments?: number; vias?: number;
		};
		tightenExistingRouting(opts?: TightenOptions): Promise<{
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
		}>;
		collectPolylineTracks(drc: DRCRules, represented: RepresentedSet, onlyNets?: Set<string>): Promise<TightenTrack[]>;
	}
}

const methods = {
	/**
	 * 拉紧已有布线（独立菜单命令）：对当前 PCB 上所有已布网络做
	 * 真拉紧（可视图逐边重解）+ 切线圆角圆润，然后回写画布。
	 * J/H 委托布线完成后也复用它（onlyNets=已布网络）做拉紧/圆润，
	 * 与 RRouter 的逐网规划/画布写入路径分开。
	 */
	/** 拉紧在收集阶段被停止/关闭时的空结果 */
	tightenCancelledSummary(this: TopologicalRouter, nets: number): {
		nets: number; changed: number; savedMil: number; total: number; failed: number;
		aborted: boolean; verified: number; issues: CopperIssue[]; message: string; cancelled: boolean;
		segments?: number; vias?: number;
	} {
		return {
			nets, changed: 0, savedMil: 0, total: 0, failed: 0,
			aborted: false, verified: 0, issues: [], message: '拉紧已停止（尚未写入）', cancelled: true,
		};
	},

	async tightenExistingRouting(this: TopologicalRouter, opts?: TightenOptions): Promise<{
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
			// checkDrc=false（参数窗「检查 DRC」关闭，J/H 后处理传入）时跳过并保持 null。
			let drcViolations: number | null = null;
			const checkDrc = opts?.checkDrc !== false;
			if (!cancelled && checkDrc) {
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
	},

	/** 带网络的折线走线（铜层 1/2）→ tracks 条目（逐段一条线），静态世界不再收它们 */
	async collectPolylineTracks(this: TopologicalRouter, drc: DRCRules, represented: RepresentedSet, onlyNets?: Set<string>): Promise<TightenTrack[]> {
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
	},
};

export function installTightenRouterMethods(proto: TopologicalRouter): void {
	Object.assign(proto, methods);
}
