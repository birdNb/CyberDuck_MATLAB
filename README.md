# CyberDuck 数字孪生动作编辑器（MATLAB / Simscape Multibody）

结论口径：**孪生里通过的动作，可以原样上实机。**

编辑、确认、执行三步读**同一套关节位置序列**（15 路主动关节，单位 rad，顺序固定）。不做重映射、不改单位、不改顺序；用 fingerprint 保证确认与下发是同一份数据。

机器人描述来源：[HT_CyberDuck_lab](https://github.com/birdNb/HT_CyberDuck_lab) → `CyberDuck_V2.xml` / `cyberduck_v2_constants.py`。

---

## 目录

| 路径 | 作用 |
| --- | --- |
| `robot/CyberDuck_V2.urdf` | 从 MJCF 整理的 URDF，供 `smimport` / `importrobot` |
| `robot/joint_catalog.json` | 关节名、限位、HOME/STAND、mimic 倍率 |
| `robot/meshes/*.STL` | 可视化网格 |
| `+cyberduck/` | MATLAB 包：序列、校验、孪生回放、实机导出 |
| `apps/CyberDuckMotionEditor.m` | **剪辑式关键帧动作编辑器 GUI** |
| `sequences/` | 关节位置序列 JSON（孪生与实机共用） |
| `models/` | Simscape Multibody 孪生 `.slx` 与驱动数据 |
| `deploy/out/` | 实机部署包（JSON + CSV） |

## 环境

- MATLAB R2022a+ 
- **Simscape Multibody**（数字孪生动力学）
- **Robotics System Toolbox**（刚体树实时姿态 / 回放，推荐）
- 实机串口下发使用 MATLAB `serialport`

## 快速开始

```matlab
cd('G:\MATLAB合作\CyberDuck_MATLAB')
setup_path
CyberDuckMotionEditor   % 打开剪辑式动作编辑器（推荐）
% 或
startup_demo            % 命令行：示例 → 预览 → 孪生确认 → 导出
```

---

# 动作编辑使用手册（剪辑式关键帧）

编辑器把动作当成**时间线上的关键帧序列**来做，概念对齐剪辑 / 动画软件：

| 剪辑软件概念 | 本编辑器对应 |
| --- | --- |
| 关键帧 / 关键姿态 | 表格里的**一行**（时间 `t_s` + 15 路关节角） |
| 时间线 scrub | 底部**时间轴滑条** |
| In-between / 过渡帧 | 「**生成序列**」按采样率自动插值填满 |
| 监视器预览 | 编辑器右侧内嵌「**机器人预览**」 |
| 播放头预览 | 「**播放**」 |
| 成片确认 | 「**孪生确认**」（完整动态回放） |
| 导出成片 | 「**导出/下发实机**」（同一套 `q`） |

```
关键帧编辑（对照实时模型）
        ↓
设置 Δt / 采样率 / 插值方法
        ↓
生成序列 = 自动填充过渡帧
        ↓
时间轴拖动 / 播放预览
        ↓
孪生确认（动态回放）
        ↓
导出 / 下发实机
```

## 1. 打开编辑器

```matlab
setup_path
CyberDuckMotionEditor
```

启动后会：

1. 打开 GUI「CyberDuck 动作关键帧编辑器」
2. **左侧内嵌「机器人预览」** + 右侧「关键帧序列」（默认 HOME）
3. 序列表里至少有一行 HOME 姿态

界面布局（产品化单窗口）：

```
┌──────────────────────────────────────────────────────┐
│ 顶栏：工程 / 加载 / 生成序列 / 孪生确认 / 导出          │
├────────────────────────┬─────────────────────────────┤
│ 三维预览（左）          │ 关键帧表 + 当前关节(°) + 时长   │
│ 左键点机体（黄箭头保留） │                             │
│ 右键拖拽旋转 · 缩放锁定  │                             │
├────────────────────────┴─────────────────────────────┤
│ 全宽时间轴（剪映式）：色块宽度 = 关键帧时长 · 点击选中     │
│ 播放 / Δt / Hz / 插值 / 播放头 scrub（铺满整行）        │
└──────────────────────────────────────────────────────┘
```

## 2. 对照实时模型编辑动作

核心思路：**改关键帧 = 左侧预览立刻变**；**表格/滑条单位是度(°)**（生成时自动换成 rad）。

### 2.1 预览交互

1. **左键点机体 link** → 保留工具箱黄箭头/包覆检查，并自动选中对应关节滑条  
2. **右键拖拽** → 旋转视角（缩放已锁定，滚轮无效）  
3. **调关节(°)** / 改「关键帧时长」→ 预览与底部时间轴同步  

### 2.2 剪映式时长

- 选中关键帧后，右侧 **关键帧时长(秒)** = 到下一关键帧的间隔（末帧为保持时长）  
- 底部时间轴色块**宽度 ∝ 时长**，点击色块即可选中该帧  
- 「按Δt重排 / 均匀铺满」可把时间重新铺开  

### 2.3 建议操作节奏

1. 加载示例 `nod_hello`  
2. 左键点机体选关节，拖滑条按**度**微调  
3. 设各关键帧时长，看底栏时间轴色块变化  
4. 生成序列 → 播放 / 孪生确认

---

## 3. 关键帧操作（像剪辑软件）

工具条按钮：

| 按钮 | 作用 |
| --- | --- |
| **追加关键帧** | 在末尾加一帧，姿态复制末帧，时间 = 末帧 + **Δt** |
| **在选中后插入** | 在选中帧之后插入；时间取两帧中点（末帧后则 +Δt） |
| **复制关键帧** | 复制选中帧，插到其后，时间 +Δt，后续帧自动顺延避免时间冲突 |
| **删除** | 删除选中关键帧（至少保留 1 帧） |
| **按 Δt 重排时间** | **只改时间、不改姿态**：铺成 `0, Δt, 2Δt, …` |

### 默认 Δt（秒）

- 控件：**默认 Δt(s)**，默认 `0.5`  
- 影响：追加 / 复制 / 重排时的关键帧间隔  
- 也可在表格里**手改某一行的 `t_s`**，做出不均匀节奏（例如停顿更长）

> 约束：关键帧时间必须**唯一且严格递增**。插入/复制后若冲突，编辑器会自动把后面的时间顺延。

### 加载示例

下拉选 `home_hold` / `nod_hello` / `lean_forward` → **加载示例**。  
会载入该动作的**关键帧表**，并带上已生成的过渡序列，可直接拖时间轴 / 播放。

---

## 4. 自动填充过渡帧（In-between）

关键帧只是「锚点」。真正下发给孪生/实机的是**密采样关节轨迹**。

点 **生成序列（填过渡帧）** 时调用：

```matlab
cyberduck.makeSequence(keyframes, ...
    'SampleRateHz', fs, ...   % GUI：采样率 Hz
    'Method', method)         % GUI：插值方法
```

### 4.1 你需要设的两个参数

| 参数 | GUI 控件 | 含义 | 常用值 |
| --- | --- | --- | --- |
| **采样率 Hz** | 采样率 Hz | 每秒自动插入多少过渡帧 | `50`（默认，实机友好） |
| **插值方法** | 插值方法 | 关键帧之间的曲线 | `pchip`（默认，关节角较稳） |

可选插值：

- `pchip`：分段三次，保形，**推荐**做关节角  
- `linear`：直线过渡，棱角分明  
- `spline` / `makima`：更平滑，极端姿态时可能过冲，注意限位

### 4.2 过渡帧怎么算（直观理解）

例如关键帧时间：`0, 0.6, 1.1, 1.6, 2.2`，采样率 `50 Hz`：

- 总时长约 `2.2 s`  
- 生成约 `2.2 × 50 + 1 ≈ 111` 帧  
- 其中 5 个是关键帧，其余约 **106 个过渡帧**由插值自动填充  

状态栏会显示类似：

```text
关键帧 5 | 总帧 111（过渡 106）| 2.20s @ 50 Hz
fingerprint: ...
```

改过关键帧或参数后，旧序列会失效，需重新点 **生成序列**。

### 4.3 命令行等价写法

```matlab
cat = cyberduck.loadCatalog;
order = cat.actuated_joint_order;
stand = cyberduck.qFromMap(cat.stand_joint_pos, order);

q1 = stand;
q2 = stand;
q2(strcmp(order,'neck_pitch_joint')) = -0.55;
q2(strcmp(order,'head_pitch_joint')) = 0.55;

kf = struct('t', {0, 0.6, 1.2}, 'q', {q1, q2, q1});
seq = cyberduck.makeSequence(kf, ...
    'Name', 'my_nod', ...
    'SampleRateHz', 50, ...
    'Method', 'pchip');
cyberduck.saveSequence(seq);   % → sequences/my_nod.json
```

---

## 5. 预览与播放

编辑器提供**两层预览**：单姿态对照 + 时间线动态预览。

### 5.1 单姿态（编辑时）

- 选中关键帧 / 拖「调关节」→ 左侧内嵌预览刷新  
- 用于**摆姿势**，不消耗过渡帧

### 5.2 时间轴 scrub（看过渡好不好）

1. 先 **生成序列**（或加载已有示例）  
2. 拖底部**时间轴**  
3. 左侧预览显示该时刻的**插值姿态**（关键帧或过渡）

未生成序列时，拖时间轴也会按当前关键帧即时插值。

**跳到关键帧**：点时间轴上的色块即选中该关键帧，播放头同步跳到它的时间。

### 5.3 播放预览

| 控件 | 作用 |
| --- | --- |
| **播放** | 从当前时间起在左侧预览播放 |
| **停止** | 中断播放 |
| **速度** | `0.25× ~ 3×` |

若尚未生成序列，点播放会先自动「生成序列」再播。

### 5.4 孪生确认（正式动态回放）

**孪生确认** = 用与实机相同的 `q` 做完整动画确认（不改写数据）：

- GUI：绿色 **孪生确认**（走刚体树动画窗口）  
- 命令行：

```matlab
cyberduck.confirmInTwin('sequences/nod_hello.json', 'Backend', 'rbt', 'PlaybackSpeed', 1.0)
% Backend: 'rbt' | 'simscape' | 'auto'
```

有 `models/CyberDuck_Twin.slx`、且模型**已经接入 `cyberduck_q` 驱动**时，`auto` 才优先 Simscape；未接线的模型只会被打开而不产生动画，此时自动退回刚体树确认（也可用 `Backend` 强制）。

### 5.5 预览层级怎么选

| 目的 | 用什么 |
| --- | --- |
| 摆某个姿势对不对 | 选中关键帧 + 左侧预览 / 调关节 |
| 过渡顺不顺、会不会穿模 | 时间轴拖动 / 播放 |
| 定稿、准备上实机 | 孪生确认 |

---

## 6. 推荐完整流程（从零做一段点头）

1. `CyberDuckMotionEditor`  
2. 加载 `nod_hello` 学习结构，或从 HOME 自己搭  
3. **追加关键帧** 若干，用滑条对照实时模型摆头 / 张嘴  
4. 设 **Δt**；需要均匀节奏就点 **按 Δt 重排时间**  
5. 设 **采样率 50**、插值 **pchip**  
6. **生成序列（填过渡帧）** → 看状态栏帧数与 fingerprint  
7. 拖时间轴检查过渡；不行就改关键帧再生成  
8. **▶ 播放预览**（可降到 `0.5×`）  
9. **孪生确认**  
10. 勾选 **仅导出 (DryRun)** → **导出**（只写部署包）；真机时先在右下角填 **端口**（如 `COM3`），再取消勾选后导出  

---

## 7. 关节契约（与实机一致）

主动 15 路（`actuated_joint_order`）：

1. 右腿：`r_hip_yaw/roll/pitch`, `r_calf`, `r_ankle`  
2. 左腿：`l_hip_yaw/roll/pitch`, `l_calf`, `l_ankle`  
3. 头颈：`neck_pitch`, `head_pitch`, `head_yaw`, `head_roll`, `mouth`  

滚轮为 mimic：`q_roller = 1.210526 * q_ankle`，仅孪生可视化展开，**不下发独立指令**。

姿势模式：踝按位置写入序列；滑行模式可另附 `ankle_vel`（rad/s）。

---

## 8. 确认 → 执行（命令行）

```matlab
cyberduck.confirmInTwin('sequences/nod_hello.json')
fp = cyberduck.sequenceFingerprint(cyberduck.loadSequence('sequences/nod_hello.json'))

cyberduck.executeOnRobot('sequences/nod_hello.json', ...
    'RequireFingerprint', fp, 'DryRun', true)
% cyberduck.executeOnRobot(..., 'Port','COM3', 'DryRun', false)
```

部署包：`deploy/out/<name>_joints.csv`，列 = `t_s` + 15 关节 rad。

### 串口帧（可选）

当 `DryRun=false` 且指定 `Port`：

1. 文本握手：`CYBERDUCK_SEQ <fingerprint> <N> <15>`  
2. 每帧：`uint32 t_ms` + `float32 q[15]`（小端）  
3. 结束：`CYBERDUCK_SEQ_END`  

协议不同时只改 `+cyberduck/executeOnRobot.m` 发送层；**序列文件本身不变**。

---

## 9. Simscape Multibody 孪生

```matlab
cyberduck.importSimscapeModel   % 生成 models/CyberDuck_Twin.slx
```

GUI 里没有该按钮，用命令行 `open_twin` 打开模型；STL 路径错乱时先跑 `cyberduck.fixGeometryPaths`。
首次导入后，把各 Revolute Joint 位置目标接到工作区 `cyberduck_q`（或 `models/cyberduck_joint_drive.mat`）。接线一次后，`confirmInTwin` 在 `auto` 下可走 Simscape。

---

## 10. 常见问题

**Q: 改了关键帧，时间轴还是旧动作？**  
A: 改关键帧会使已生成序列失效。重新点 **生成序列**。

**Q: 只有 1 个关键帧不能生成？**  
A: 过渡需要至少 2 个关键帧。先追加/复制一帧。

**Q: 过渡太快或太慢？**  
A: 改关键帧的 `t_s`，或改 **Δt** 后 **按 Δt 重排时间**；采样率只影响平滑密度，不改变总时长。

**Q: 插值后关节超限位？**  
A: 换 `pchip`/`linear`，或把中间关键帧补密一点约束轨迹；生成时 `validateSequence` 会报错拦截。

**Q: 预览怎么旋转？会不会缩放？**  
A: **右键拖拽**旋转；滚轮缩放已锁定，视角大小固定。  

**Q: 点机体上那根黄箭头是什么？为什么会有残留？**  
A: 它是**当前选中关节的旋转轴指示**（沿该 link 的 Z 轴画），不是工具箱的 link 检查。正常情况画面上**永远只有一根**；旧版本切换关节时旧箭头没被清掉、会越积越多，现已修复（按 Tag 整条坐标轴清场）。若仍看到多根，点「刷新预览」重画即可。  

**Q: 表格是角度还是弧度？**  
A: 编辑器里是**度(°)**；点「生成序列」时会自动换成 rad 写入 JSON/下发（契约不变）。  

**Q: 怎么改某一段动作快慢？**  
A: 选中关键帧，改右侧「关键帧时长」；底部时间轴色块会跟着变宽/变窄。

---

## 11. 修复记录

| 问题 | 现在 |
| --- | --- |
| 切换关节后**黄箭头残留**、越积越多 | 箭头改为按 `Tag='selArrow'` 整条坐标轴清场，画面上恒为一根；黄箭头语义改为"当前选中关节的旋转轴" |
| 拖滑条时每帧重建 15 个关节点 | 只补缺失的 marker，已在的沿用（拖动更跟手） |
| README 有「复制关键帧」但代码没有 | 左下新增 **复制** 按钮：复制选中帧插到其后、时间 +Δt、后续帧顺延 |
| GUI 只能导出、无法真下发 | 右下新增 **端口** 与 **仅导出 (DryRun)**；取消勾选并填 `COM3` 即走串口下发 |
| 加载示例后「生成序列」会静默覆盖示例文件 | 首次覆盖内置示例时询问一次（可另存为 `edited_motion`），本次会话内记住选择 |
| `Backend='auto'` 选中未接线的 Simscape 模型 → 模型打开但不动 | 新增 `cyberduck.simscapeModelWired` 探测：未接线自动退回刚体树并给出提示 |
| 拖末帧时长会悄悄改掉 Δt 却不回显 | 同步刷新 Δt 输入框 |
| 只能编辑内置 CyberDuck 的 15 个关节 | 顶部左侧新增 **导入URDF** / **内置**，可整体切换到任意 URDF（见下节） |

---

## 12. 导入其它机器人的 URDF（实验特性）

顶部左侧 **导入URDF** → 选一个 `.urdf` → 编辑器整体切换：

- 关节表列、关节下拉、滑条限位、三维预览、可点击关节点/黄箭头，全部按新机器人重建；
- 每个关节照旧用**度**调节，后续流程与 CyberDuck 完全一致：摆姿态 → 生成序列 → 孪生确认 → 导出；
- 序列存为 `sequences/edited_motion.json`（不会占用内置示例名）；
- 点 **内置** 可随时回到 CyberDuck 的 15 关节表。

**规则与限制**

| 项 | 行为 |
| --- | --- |
| 关节类型 | 只识别 `revolute` / `continuous`；`fixed` 忽略、`prismatic` 跳过（角度控件按度工作） |
| 关节限位 | 取自 URDF `<limit>`；无穷限位退化为 ±180° |
| mimic | 不展开：滚轮/耦合关节保持 0（CyberDuck 的 mimic 只在"内置"模式下生效） |
| 序列契约 | `contract_kind = "generic"`，只做结构校验，限位随序列自带（`limits_rad`） |
| 孪生确认 | 走刚体树动画（`Backend='rbt'` + `Robot` 传入导入的刚体树）；不接 Simscape 模型 |
| 实机下发 | 帧格式仍是 CyberDuck 协议（`uint32 t_ms` + `float32 q[n]`），换机器人需固件侧配合 |
| 命令行等价 | `cyberduck.makeSequence(kf,'JointOrder',o,'Limits',lim)` → `confirmInTwin(seq,'Robot',rbt)` → `executeOnRobot(seq)` |
