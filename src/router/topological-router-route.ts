/**
 * topological-router / 布线主流程与 Worker 握手（由 topological-router.ts 按职责拆出，原型混入，行为不变）
 */
import {
	PlanningInput, PlanningResult, RenderedPrim, PlannedVia, PadShape, mergePrims, isGroundNetName,
} from './planning-engine';
import {
	fetchDRCRules, applyRouterOptionsToDRC, countDrcViolations,
} from './drc-rules';
import { setPathSolver } from './path-solver';
import { RouterUiOptions, RouteStats, RouteSummary } from '../types/router-params';
import {
	readExtensionFileBytes, normalizeViaObj, canvasObjNet, paceCanvas,
} from './topological-router-helpers';
import type { TopologicalRouter } from './topological-router';

declare module './topological-router' {
	interface TopologicalRouter {
		cancelledSummary(): RouteSummary;
		route(options: RouterUiOptions): Promise<RouteSummary>;
		tryInitWasm(worker: Worker): Promise<boolean>;
		initWasmInWorker(worker: Worker, bytes: Uint8Array): Promise<{ ok: boolean; error?: string }>;
		planInWorker(worker: Worker, input: PlanningInput): Promise<PlanningResult>;
	}
}

const methods = {
	// ── 主流程 ──────────────────────────────────

	/** 取消时的最小汇总（尚未进入规划阶段就停止） */
	cancelledSummary(this: TopologicalRouter): RouteSummary {
		return {
			...this.snapshotStats(),
			cancelled: true,
			failed: [],
		};
	},

	async route(this: TopologicalRouter, options: RouterUiOptions): Promise<RouteSummary> {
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
				if (!this.shouldCancel && options.checkDrc !== false) {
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
				} else if (!this.shouldCancel) {
					this.drcViolations = null;
					this.onLog?.('已跳过 DRC 检查（参数设置关闭）', 'info');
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
							checkDrc: options.checkDrc !== false,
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
			if (!this.shouldCancel && options.checkDrc !== false) {
				this.onProgress?.({ stage: '检查 DRC', percentage: 99, message: '正在进行 DRC 检查...' });
				try {
					const drcTree = await eda.pcb_Drc.check(true, false, true);
					this.drcViolations = countDrcViolations(drcTree);
				} catch {
					this.drcViolations = null;   // 检查失败不阻断完成上报
				}
			} else if (!this.shouldCancel) {
				this.drcViolations = null;
				this.onLog?.('已跳过 DRC 检查（参数设置关闭）', 'info');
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
	},

	/**
	 * 给 Worker 送 .wasm 字节并握手（求解内核固定 WASM，无 TS 回退）。
	 * 返回是否成功加载 —— 失败则后续求解直接判无解。
	 */
	async tryInitWasm(this: TopologicalRouter, worker: Worker): Promise<boolean> {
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
	},

	/**
	 * 给 Worker 送 .wasm 字节并等待 ack。
	 * 超时 15s（实例化正常在毫秒级；超时说明模块有问题，不能拖住布线）。
	 */
	initWasmInWorker(this: TopologicalRouter, worker: Worker, bytes: Uint8Array): Promise<{ ok: boolean; error?: string }> {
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
	},

	/** 在 Worker 中规划；每完成一个网络即把结果交给主线程写入 */
	planInWorker(this: TopologicalRouter, worker: Worker, input: PlanningInput): Promise<PlanningResult> {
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
	},
};

export function installRouteRouterMethods(proto: TopologicalRouter): void {
	Object.assign(proto, methods);
}
