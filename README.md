

# 橡皮筋布线器

**中文** · [English](#english)

嘉立创 EDA 专业版（EasyEDA Pro）的 PCB 自动布线扩展。**纯本地算法，数据不出本机**，无需启动任何外部服务。

提供两个独立功能：

| 功能 | 用途 |
|---|---|
| **开始布线** | 从零布通整块 PCB（可选 RRouter / JRouter / HRouter 三种引擎） |
| **拉紧已有布线** | 对画布上已有的走线做「橡皮筋拉紧 + 圆角」，保持连接关系不变，走线更短更顺 |

---

## 主要特性

- **三种布线引擎**：RRouter（插件自带，逐网拓扑布线）与 EDA 内置的 JRouter / HRouter，一键切换
- **实时可见**：RRouter 边布线边写入画布，进度、布通率、飞线布通率与运行日志实时刷新；JRouter / HRouter 一次性调用内置引擎后统一拉紧圆润
- **可随时停止**：停止或关闭进度窗只保留已写入的走线，不会破坏画布
- **DRC 守门**：布线结果按当前 PCB 的 DRC 规则校验，宁可少布也不留间距违规
- **单层优先**：优先同层走通，绕不过去才打孔换层；过孔按焊盘/走线实际形状校验间距
- **撕毁重布**：布不通时会拆除挡路网络重试，支持多轮
- **部分连通保留**：一个网络里某条连接失败时，已布通的连接照常保留，不整网丢弃
- **拉紧圆润**：对已有走线做拉紧与圆角；内置引擎布完后也会自动执行这一步

## 安装

### 在嘉立创EDA专业版安装

1. 打开嘉立创EDA，顶部菜单 - 扩展管理器
2. 查找“橡皮筋布线器”，点击安装
3. 安装完成后，PCB 菜单栏“高级”菜单下会出现 **橡皮筋布线器**

### 从 `.eext` 文件安装

1. 从 [https://jlc-ext.com/item/oshwhub/rubberband-autorouter](https://jlc-ext.com/item/oshwhub/rubberband-autorouter) 下载最新的 `rubberband-autorouter_v*.eext`
2. 打开嘉立创 EDA 专业版 → **扩展管理** → **从本地安装**
3. 选择下载的 `.eext` 文件
4. 安装完成后，PCB 菜单栏“高级”菜单下会出现 **橡皮筋布线器**

### 从源码安装（开发模式）

```bash
git clone https://github.com/easyeda/eext-rubberband-autorouter.git
cd eext-rubberband-autorouter
npm install
npm run build
```

然后在嘉立创 EDA 中选择 **扩展管理 → 从本地文件夹安装**，选择项目根目录。

## 使用说明

### 开始布线

1. 打开 PCB 文档
2. 菜单栏 → **橡皮筋布线器** → **开始布线...**
3. 弹窗分两个标签页：
   - **设置**：选择布线引擎与布线层（走线宽度/过孔尺寸自动按设计规则中每个网络的规则读取）；需要更多选项时点开 **高级设置**
   - **布线网络**：勾选要布的网络；GND 默认参与布线，勾选「排除 GND」或在列表中取消勾选即可跳过
4. 点击 **开始布线**，进度窗口显示进度、布通率、飞线布通率、统计与运行日志；过程中可随时 **停止**，关闭窗口也会停止布线（已写入的走线保留）
5. 完成后可点 **重跑**（按上次参数）或 **设置**（改参数再布）

### 拉紧已有布线

1. 打开已有走线的 PCB 文档
2. 菜单栏 → **橡皮筋布线器** → **拉紧已有布线...**
3. 自动逐段拉紧并加圆角，窗口实时显示进度、改善段数与节省的长度
4. 运行中关闭窗口 = 停止（已写入部分保留）

### 布线引擎选择

| 引擎 | 来源 | 适合什么场景 | 行为 |
|---|---|---|---|
| **RRouter**（默认） | 插件自带 | 常规板，追求走线形态 | 逐网拓扑布线，边布线边圆润，支持全部参数 |
| **JRouter** | EDA 内置 | 密排连接器板，布通率优先 | 调用 EDA 内置自动布线，完成后自动拉紧 + 圆润 |
| **HRouter** | EDA 内置 | 追求速度 | EDA 内置引擎速度优先，完成后自动拉紧 + 圆润 |

选择 JRouter / HRouter 时，仅 RRouter 支持的选项会自动隐藏（内置引擎使用自身规则）。

### 参数说明

**常用（设置页）**

| 参数 | 默认值 | 说明 |
|---|---|---|
| 布线引擎 | RRouter | 见上表；引擎旁的问号可悬停查看说明 |
| 布线层 | 顶层 + 底层 | 顶层固定启用；单面板自动禁用底层；关闭底层即单层布线 |
| 布线网络 | 全部（含 GND） | 在「布线网络」标签页勾选；未勾选的网络保持画布现状，仍作为障碍 |

**高级设置（默认折叠，点开可用）**

| 参数 | 默认值 | 说明 |
|---|---|---|
| 额外安全间距 | 0 mil | 在 DRC 最小间距之上再加的余量，0 = 严格按 DRC |
| 出线额外余量 | 0 mil | 焊盘边缘之外再保留的距离，0 = 贴着焊盘出线 |
| 时间预算 | 30 分钟 | 全部网络与优化共用的总时长；到期停止剩余网络，已布保留 |
| 网络排序 | 自动规划 | 自动 = 短连接 → 信号 → 电源 → 地（地网络最后布） |
| 撕毁重布轮数 | 3 轮 | 仅 RRouter。布不通时拆掉挡路网络重试的轮数，0 = 关闭 |
| 实时预览 | 开 | 仅 RRouter。每布完一网立即写入画布；关闭后全部完成再写 |
| 最后凸包优化 | 开 | 仅 RRouter。布通后做端帽 / 圆角 / 拉紧优化 |
| 过孔换层兜底 | 开 | 仅 RRouter。同层不通时打孔换层（关闭底层后自动失效） |
| 检查 DRC | 开 | 布线完成后自动执行 EDA DRC 检查（JRouter / HRouter 同样生效）；关闭可省去收尾检查耗时 |

## 常见问题

**Q: 布通率不理想怎么办？**

依次尝试：① 看运行日志里的提示，RRouter 布通率低时会建议换引擎——密排连接器板切到 **JRouter / HRouter** 往往明显更好；② 调大「撕毁重布轮数」；③ 双面板保持「过孔换层兜底」开启；④ 适当放宽布局密度，或先手工预布差分对、时钟线等关键走线。

**Q: 走线为什么会绕远路？**

走线必须满足 DRC 间距并避开焊盘/走线/板框；同层确实绕不过去才会打孔换层。可保持「最后凸包优化」开启。

**Q: 画布上多出的小圆点是什么？是测试点吗？**

不是。插件不会放置测试点；小圆点是**过孔**（换层连接），只会落在焊盘之外，并按 DRC 间距校验。

**Q: 支持多层板（4 层及以上）吗？**

当前只使用顶层与底层（双面板完整验证）；内层暂未参与布线。单面板自动禁用底层。

**Q: 「拉紧已有布线」会改变电气连接吗？**

不会。拉紧只对已有走线做几何优化（拉直 + 圆角），保持每个网络的连接关系与线宽；回写失败会自动回滚，不会留下半成品。

**Q: 与 FreeRouting 有什么区别？**

不需要外部服务、安装即用；直接读写嘉立创 EDA 画布与 DRC 规则；可使用 EDA 内置引擎并可对结果自动拉紧圆润。

---

## 开发

面向开发者的架构、约束与调试说明见 [AGENTS.md](AGENTS.md)，求解内核 ABI 契约见 [docs/wasm-solver-abi.md](docs/wasm-solver-abi.md)，变更历史见 [CHANGELOG.md](CHANGELOG.md)。

```bash
npm install
npm run watch       # 监听构建（开发）
npm run build       # 构建 + 打包 .eext（不改版本号；正式发布手动改 extension.json 的 version）
npm run build:dev   # 测试包：版本号自动追加 -月日时分（如 0.1.0-12262355）
npm run package     # 仅打包 .eext
npm test            # 运行 test/ 下全部测试
npm run build:wasm  # 编译 WASM 求解内核（本机无 moon 工具链时跳过）
```

技术栈：TypeScript + esbuild + MoonBit WASM；几何规划在 Web Worker 中运行。可视图求解、拉紧、网格 A*、全局协商网格四组内核全部固定由 WASM 执行（MoonBit 源码在 `wasm/`，同一 `dist/rb-solver.wasm`），没有任何 TS 回退实现；TS 侧只保留编排、上游裁剪与下游复验。

## 许可证

Apache-2.0（见 [LICENSE](LICENSE)）。

## 致谢

- Ruby PCB Router 核心算法


---

# English

**Rubberband Router** — a PCB auto-routing extension for EasyEDA Pro (JLCEDA Pro). **Pure local algorithm, your data never leaves your machine**; no external service required.

It provides two independent features:

| Feature | Purpose |
|---|---|
| **Start Routing** | Route the whole PCB from scratch (choose RRouter / JRouter / HRouter engines) |
| **Tighten Existing Routing** | Apply rubber-band tightening + rounded corners to existing traces while keeping connectivity unchanged |

---

## Features

- **Three routing engines**: RRouter (bundled, per-net topological routing) and EasyEDA's built-in JRouter / HRouter — switch with one click
- **Live visibility**: traces are written to the canvas as they're routed; progress, net completion rate, fly-line (pad) completion rate and logs update in real time
- **Stop anytime**: stopping or closing the progress window keeps the traces already written and never damages the canvas
- **DRC guard**: results are checked against the board's DRC rules — better to leave a net unrouted than to leave a clearance violation
- **Single-layer first**: traces stay on the same layer whenever possible, switching layers by via only when necessary; via clearances are checked against real pad/trace shapes
- **Rip-up and reroute**: blocked nets are ripped up and retried, with multiple rounds supported
- **Partial connectivity kept**: if one connection in a net fails, the connections already routed stay
- **Tighten & round**: tightens existing traces with rounded corners; built-in engines run this automatically after routing

## Installation

### From the EasyEDA Pro Extension Manager

1. Open JLCEDA Pro and choose **Extension Manager** from the top menu
2. Search for **橡皮筋布线器 (Rubberband Router)** and click Install
3. After installation, **橡皮筋布线器** appears under the **Advanced** menu in the PCB menu bar

### From a `.eext` file

1. Download the latest `rubberband-autorouter_v*.eext` from [https://jlc-ext.com/item/oshwhub/rubberband-autorouter](https://jlc-ext.com/item/oshwhub/rubberband-autorouter)
2. Open EasyEDA Pro → **Extension Manager** → **Install from local**
3. Select the downloaded `.eext` file
4. After installation, **橡皮筋布线器** appears under the **Advanced** menu in the PCB menu bar

### From source (development mode)

```bash
git clone https://github.com/easyeda/eext-rubberband-autorouter.git
cd eext-rubberband-autorouter
npm install
npm run build
```

Then in EasyEDA Pro choose **Extension Manager → Install from local folder** and pick the project root.

## Usage

### Start Routing

1. Open a PCB document
2. Menu bar → **橡皮筋布线器** → **开始布线...** (Start Routing...)
3. The dialog has two tabs:
   - **Settings**: routing engine and routing layers (trace width and via size are read per net from design rules); open **Advanced Settings** for more options
   - **Nets**: choose which nets to route; GND is included by default (tick "Exclude GND" or untick it in the list to skip it)
4. Click **Start Routing**. The progress window shows progress, net / fly-line completion rates, statistics and logs. You can **Stop** at any time, and closing the window also stops routing (traces already written stay)
5. When finished, click **Rerun** (same options) or **Settings** (change options and run again)

### Tighten Existing Routing

1. Open a PCB that already has routed traces
2. Menu bar → **橡皮筋布线器** → **拉紧已有布线...** (Tighten Existing Routing...)
3. Traces are tightened and rounded segment by segment; the window shows progress, improved segments and length saved in real time
4. Closing the window while running stops the job (already-written parts stay)

### Routing Engines

| Engine | Source | Best for | Behaviour |
|---|---|---|---|
| **RRouter** (default) | Bundled | Regular boards, trace quality matters | Per-net topological routing, rounded as it goes, supports all options |
| **JRouter** | EasyEDA built-in | Dense connector boards, completion rate first | Calls EasyEDA's auto-router, then tightens + rounds the result |
| **HRouter** | EasyEDA built-in | Speed | EasyEDA's speed-first engine, then tightens + rounds the result |

When JRouter / HRouter is selected, options that only apply to RRouter are hidden automatically (built-in engines use their own rules).

### Options

**Common (Settings tab)**

| Option | Default | Description |
|---|---|---|
| Routing engine | RRouter | See the table above; hover the `?` next to the engine for details |
| Routing layers | Top + Bottom | Top is always enabled; disabled automatically on single-sided boards; uncheck Bottom for single-layer routing |
| Nets | All (GND included) | Tick nets in the **Nets** tab; unticked nets stay untouched and still act as obstacles |

**Advanced (collapsed by default)**

| Option | Default | Description |
|---|---|---|
| Extra clearance | 0 mil | Extra margin on top of the DRC minimum; 0 = follow DRC strictly |
| Escape clearance | 0 mil | Extra distance beyond the pad edge; 0 = leave the pad right at the minimum clearance |
| Time budget | 30 min | Total time shared by routing and optimization; remaining nets stop when it expires, routed traces stay |
| Net order | Auto | Auto = short connections → signals → power → ground (ground last) |
| Rip-up rounds | 3 | RRouter only. How many rounds of ripping up blocking nets to retry; 0 = off |
| Live preview | On | RRouter only. Write each net to the canvas as soon as it's routed; off = write everything at the end |
| Final optimization | On | RRouter only. Cap ends / round corners / tighten after routing |
| Via fallback | On | RRouter only. Drop a via to switch layers when the same layer is blocked (inactive when Bottom is off) |

## FAQ

**Q: The completion rate is low. What can I do?**

Try in order: ① check the log — when RRouter's completion rate is low it suggests switching engines; **JRouter / HRouter** are often much better on dense connector boards; ② increase "Rip-up rounds"; ③ keep "Via fallback" on for two-layer boards; ④ reduce layout density or pre-route critical nets such as differential pairs and clocks by hand.

**Q: Why do traces take detours?**

Traces must respect DRC clearances and avoid pads, traces and the board outline; a via is only added when the same layer is truly blocked. Keep "Final optimization" on.

**Q: What are the small dots on the canvas? Test points?**

No. The extension never places test points; the dots are **vias** (layer changes), placed only outside pads and checked against DRC clearances.

**Q: Are 4+ layer boards supported?**

Only the top and bottom layers are used for now (two-layer boards are fully verified); inner layers are not routed yet. The bottom layer is disabled automatically on single-sided boards.

**Q: Does "Tighten Existing Routing" change electrical connectivity?**

No. It only optimizes existing trace geometry (straightening + rounding) while keeping every net's connectivity and width; failed writes roll back automatically, leaving no half-written work.

**Q: How is this different from FreeRouting?**

No external service — install and go; it reads/writes the EasyEDA Pro canvas and DRC rules directly; it can use EasyEDA's built-in engines and tighten/round their results automatically.

---

## Development

Architecture, invariants and debugging notes for developers are in [AGENTS.md](AGENTS.md); the solver ABI contract is in [docs/wasm-solver-abi.md](docs/wasm-solver-abi.md); history is in [CHANGELOG.md](CHANGELOG.md).

```bash
npm install
npm run watch       # watch build (dev)
npm run build       # build + package .eext (does not change the version; bump extension.json version manually for release)
npm run build:dev   # test package: version gets a -MMDDHHmm suffix (e.g. 0.1.0-12262355)
npm run package     # package .eext only
npm test            # run all tests
npm run build:wasm  # compile the WASM solver kernel (skipped when moon is not installed)
```

Tech stack: TypeScript + esbuild + MoonBit WASM; geometry planning runs in a Web Worker. The visibility-graph solver, tightening core, grid A* and global negotiated grid all run on WASM (MoonBit source in `wasm/`, shipped as one `dist/rb-solver.wasm`) with no TypeScript fallback; TypeScript keeps only orchestration, upstream pruning and downstream validation.

## License

Apache-2.0 (see [LICENSE](LICENSE)).

## Acknowledgements

- Ruby PCB Router core algorithm

## Links

- [EasyEDA Official Site](https://lceda.cn/)
- [Extension Development Docs](https://prodocs.lceda.cn/cn/api/guide/)
- [Issues](https://github.com/easyeda/eext-rubberband-autorouter/issues)
- [Changelog](./CHANGELOG.md)
