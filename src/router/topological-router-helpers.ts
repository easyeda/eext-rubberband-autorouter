/**
 * topological-router 画布对象读取/归一化辅助（由 topological-router.ts 按职责拆出）
 *
 * 浏览器/客户端兼容：pcb_Primitive*.getAll() 在浏览器版（同进程 IPCB 对象）只暴露
 * getState_*() 方法，桌面版/桩对象则直接带普通属性。这里统一两套字段读取口径，
 * 供主类与 topological-router-*.ts 各混入模块共用。
 */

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
export async function readExtensionFileBytes(relativePath: string): Promise<Uint8Array | null> {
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

export function primitiveIdOf(created: unknown): string {
	const c = created as any;
	try {
		const id = c?.getState_PrimitiveId?.();
		if (typeof id === 'string' && id) return id;
	} catch { /* ignore */ }
	const fallback = c?.primitiveId ?? c?.id ?? c?.uuid ?? '';
	return typeof fallback === 'string' ? fallback : '';
}

export function viaStateCall(v: any, name: string): unknown {
	try {
		const fn = v?.[name];
		return typeof fn === 'function' ? fn.call(v) : undefined;
	} catch { return undefined; }
}

export function finiteNum(...vals: unknown[]): number | undefined {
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
export function normalizeViaObj(v: any): {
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
export function stateField(o: any, prop: string, stateName?: string): any {
	if (!o) return undefined;
	const v = o[prop];
	if (v !== undefined && v !== null) return v;
	return viaStateCall(o, 'getState_' + (stateName ?? (prop.charAt(0).toUpperCase() + prop.slice(1))));
}

export function canvasObjNet(o: any): string {
	const v = stateField(o, 'net', 'Net');
	return typeof v === 'string' ? v : String(v ?? '');
}

export function normalizeLineObj(l: any): any {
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

export function normalizeArcObj(a: any): any {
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
export function polygonSource(v: any): any {
	let cur = v;
	for (let k = 0; k < 2 && cur && typeof cur === 'object' && !Array.isArray(cur); k++) {
		const fn = cur.getSource;
		if (typeof fn !== 'function') break;
		try { cur = fn.call(cur); } catch { break; }
	}
	return cur;
}

export function normalizePolylineObj(pl: any): any {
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

export function normalizeFillObj(f: any): any {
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
export function isBrowserRuntime(): boolean {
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
export async function paceCanvas(): Promise<void> {
	if (isBrowserRuntime()) await breathe();
}

/**
 * 让出主线程，保证写入过程中画布可重绘。
 * 用 MessageChannel 而非 setTimeout(0)：浏览器/扩展沙箱的后台标签页会把
 * 定时器节流到 ~1s（扩展环境实测约 15ms 起），写入/拉紧循环的每次让出
 * 都会被放大；postMessage 宏任务不受定时器节流影响。
 */
export function breathe(): Promise<void> {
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
