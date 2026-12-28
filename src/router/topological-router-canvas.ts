/**
 * topological-router / 画布写入、清理与统计（由 topological-router.ts 按职责拆出，原型混入，行为不变）
 */
import { RenderedPrim, PlannedVia, PlanningResult, mergePrims } from './planning-engine';
import { traceWidthForNet } from './drc-rules';
import { RouteStats } from '../types/router-params';
import {
	primitiveIdOf, normalizeViaObj, canvasObjNet, isBrowserRuntime, breathe,
} from './topological-router-helpers';
import type { TopologicalRouter, PrimIdRecord } from './topological-router';

declare module './topological-router' {
	interface TopologicalRouter {
		applyNet(name: string, prims: RenderedPrim[], vias: PlannedVia[], ok: boolean): Promise<void>;
		applyRipup(names: string[]): Promise<void>;
		deleteExisting(
			cls: 'pcb_PrimitiveLine' | 'pcb_PrimitiveArc' | 'pcb_PrimitiveVia',
			ids: string[],
		): Promise<number | null>;
		deleteNet(name: string): Promise<void>;
		withCanvasLock<T>(fn: () => Promise<T>): Promise<T>;
		deleteNetLocked(name: string): Promise<void>;
		clearCanvasRouting(
			netNames: Set<string>,
			excluded: Set<string>,
		): Promise<{ nets: number; prims: number; viaApi: boolean }>;
		canvasHasPrimitivesOf(netNames: Set<string>): Promise<boolean>;
		purgeNetsBatch(netNames: Set<string>): Promise<{ nets: number; prims: number }>;
		reconcileCanvas(result: PlanningResult): Promise<void>;
		purgeManagedNets(nets: Set<string>): Promise<number>;
		purgeNetFromDocument(name: string): Promise<number>;
		withCommandGroup<T>(label: string, fn: () => Promise<T>): Promise<T>;
		writeNet(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force?: boolean): Promise<void>;
		writeNetLocked(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force?: boolean): Promise<void>;
		createNetPrimitivesLocked(name: string, primsRaw: RenderedPrim[], vias: PlannedVia[]): Promise<void>;
		netSig(prims: RenderedPrim[], vias: PlannedVia[]): string;
		flushPending(): Promise<void>;
		snapshotStats(): RouteStats;
		emitStats(): void;
		cancel(): void;
		isActive(): boolean;
		releaseWorker(): void;
	}
}

const methods = {
	// ── 画布写入 ────────────────────────────────

	/** 实时模式：替换该网络的画布图元；预览关闭时仅暂存 */
	async applyNet(this: TopologicalRouter, name: string, prims: RenderedPrim[], vias: PlannedVia[], ok: boolean): Promise<void> {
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
	},

	async applyRipup(this: TopologicalRouter, names: string[]): Promise<void> {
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
	},

	/**
	 * 按 id 删除图元前先剔除画布上已不存在的 id。
	 *
	 * EDA 在 create 同网铜时会就地合并/拆分走线，之前记录的旧 id 会失效；
	 * 直接把这些 id 传给 delete() 会抛 `PcbApiError [PRIMITIVE_NOT_FOUND]`
	 * （真机实测：布线过程中反复报「以下导线不存在…可能已被删除」）。
	 * 先用 get(ids) 查回真实存在的图元再删，避免触发该错误。
	 * 返回实际删除的条数；查询/删除失败只 warn 不抛（后续有按网络扫描兜底）。
	 */
	async deleteExisting(
		this: TopologicalRouter,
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
	},

	/** 删除某网络已写入画布的全部图元（ID 批量删除 + 按网络扫描兜底） */
	deleteNet(this: TopologicalRouter, name: string): Promise<void> {
		return this.withCanvasLock(() => this.deleteNetLocked(name));
	},

	withCanvasLock<T>(this: TopologicalRouter, fn: () => Promise<T>): Promise<T> {
		const run = this.canvasWriteChain.then(fn, fn);
		this.canvasWriteChain = run.then(() => undefined, () => undefined);
		return run;
	},

	async deleteNetLocked(this: TopologicalRouter, name: string): Promise<void> {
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
	},

	/**
	 * 清理既有布线（重跑 / 开始布线前的「重新布线」语义）。
	 *
	 * 首选 EDA 原生 `pcb_Document.clearRouting('all')`：一次性清除整板导线/圆弧/过孔
	 *（实测 1ms 级别，不用逐网 get+delete）；排除网络（GND/手动排除）的既有走线必须
	 * 保留 —— 只有这些网络在画布上确实有铜时，才回退到按网络批量删除（3 类 getAll
	 * + 3 次批量 delete，仍然不是逐根删）。
	 */
	async clearCanvasRouting(
		this: TopologicalRouter,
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
	},

	/** 指定网络集合在画布上是否存在导线/圆弧/过孔（用于判断排除网络能否保留） */
	async canvasHasPrimitivesOf(this: TopologicalRouter, netNames: Set<string>): Promise<boolean> {
		for (const cls of ['pcb_PrimitiveLine', 'pcb_PrimitiveArc', 'pcb_PrimitiveVia'] as const) {
			try {
				const items = await (eda as any)[cls].getAll();
				for (const it of items ?? []) {
					if (netNames.has(canvasObjNet(it))) return true;
				}
			} catch { /* 某类读取失败不阻断 */ }
		}
		return false;
	},

	/**
	 * 批量清理一组网络的既有走线/过孔（重新布线语义）。
	 * 一次扫描文档按网络名过滤，避免逐网 getAll 的 O(网数 × 图元数) 开销。
	 */
	async purgeNetsBatch(this: TopologicalRouter, netNames: Set<string>): Promise<{ nets: number; prims: number }> {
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
	},

	/**
	 * 画布 ↔ 引擎终态兜底核对。
	 * EDA 的按 ID 删除偶发漏删、重复写入会留下同坐标幽灵过孔（引擎侧已去重，
	 * 画布仍在 → EDA DRC 照样报 Track to Via）。这里按终态扫描：删掉多余的
	 * 过孔，走线数量不符的整网重写（每个网最多重写一次，防止死循环）。
	 */
	async reconcileCanvas(this: TopologicalRouter, result: PlanningResult): Promise<void> {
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
	},

	/** 一次性清理多个网络的全部图元（各扫描一次，批量删除） */
	async purgeManagedNets(this: TopologicalRouter, nets: Set<string>): Promise<number> {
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
	},
	/** 按网络名扫描文档并删除其全部图元，返回实际发现的残留数量 */
	async purgeNetFromDocument(this: TopologicalRouter, name: string): Promise<number> {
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
	},

	/**
	 * 把一组画布修改包进 EDA 命令组（beginCommandGroup/commitCommandGroup）：
	 * 整个组只触发一次画布提交/生效（EDA v4.1.93+ BETA API 实测），组内抛错则
	 * 整体 rollback（「动作绝不净损失」）。客户端不支持命令组或开启失败时退化
	 * 为直接执行。
	 */
	async withCommandGroup<T>(this: TopologicalRouter, label: string, fn: () => Promise<T>): Promise<T> {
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
	},

	/** 写入一个网络的图元（先删除旧图元，再按链式顺序接续创建） */
	writeNet(this: TopologicalRouter, name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force = false): Promise<void> {
		return this.withCanvasLock(() => this.writeNetLocked(name, primsRaw, vias, force));
	},

	async writeNetLocked(this: TopologicalRouter, name: string, primsRaw: RenderedPrim[], vias: PlannedVia[], force = false): Promise<void> {
		// 把「删旧 + 建过孔 + 建走线」包成一个事务，只触发一次画布提交/撤销单元；
		// 同一时间只允许一个打开的命令组 —— 外层 withCanvasLock 已保证串行。
		await this.withCommandGroup(`RRouter ${name}`, async () => {
			await this.deleteNetLocked(name);
			if (this.currentOptions?.livePreview === false && !force) return;
			await this.createNetPrimitivesLocked(name, primsRaw, vias);
		});
	},

	/**
	 * 仅创建并登记一个网络的图元（不删旧、不开关命令组，调用方负责事务与删除）。
	 * 供 writeNetLocked 与「后处理批量重写」共用：批量重写时全部网络共用一个命令组，
	 * 避免逐网 commit 导致的画布反复重绘闪烁。
	 */
	async createNetPrimitivesLocked(this: TopologicalRouter, name: string, primsRaw: RenderedPrim[], vias: PlannedVia[]): Promise<void> {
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
	},

	/** 几何签名：用于跳过无变化的重写（坐标加权和 + 数量） */
	netSig(this: TopologicalRouter, prims: RenderedPrim[], vias: PlannedVia[]): string {
		let acc = 0;
		for (const p of prims) {
			acc += (p.x1 ?? p.cx ?? 0) * 0.37 + (p.y1 ?? p.cy ?? 0) * 0.11
				+ (p.x2 ?? p.r ?? 0) * 0.07 + (p.y2 ?? p.startAngle ?? 0) * 0.03 + (p.sweep ?? 0) * 0.5;
		}
		for (const v of vias) acc += v.x * 0.37 + v.y * 0.11;
		return prims.length + '|' + vias.length + '|' + acc.toFixed(2);
	},

	async flushPending(this: TopologicalRouter): Promise<void> {
		for (const [name, planned] of this.pendingPlanned) {
			await this.writeNet(name, planned.prims, planned.vias, true);
		}
		this.pendingPlanned.clear();
	},

	// ── 统计与取消 ──────────────────────────────

	snapshotStats(this: TopologicalRouter): RouteStats {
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
	},

	emitStats(this: TopologicalRouter): void {
		this.onStats?.(this.snapshotStats());
	},

	cancel(this: TopologicalRouter): void {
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
	},

	isActive(this: TopologicalRouter): boolean { return this.isRouting; },

	/** 进度窗关闭/放弃后释放常驻 Worker（正常完成后保留给「重跑」复用，见 route finally） */
	releaseWorker(this: TopologicalRouter): void {
		if (this.isRouting || this.tightening) return;
		this.dropWorker();
	},
};

export function installCanvasRouterMethods(proto: TopologicalRouter): void {
	Object.assign(proto, methods);
}
