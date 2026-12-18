# cyberTwin 数字孪生动作编辑器

用 MATLAB 摆 CyberDuck 的关节姿态，在三维预览里看动作，再把同一套关节角导出给实机。软件窗口名称是 **cyberTwin**。

编辑器界面是 `apps/CyberDuckMotionEditor.m`。关节运算、校验、回放和导出都在 `+cyberduck/` 包里。

---

## 它在做什么

一条动作分两层：

1. **关键帧**  
   表格里的少数几行。每行是一个时刻（秒）和 15 个关节角（度）。这是你改的东西。

2. **采样序列**  
   点「生成序列」之后，关键帧被排成每帧 **0.5 秒**，相邻两帧之间用 **均匀线性插值** 补 **25 帧**（间隔 0.02 秒，单位弧度）。播放、孪生确认、导出用的都是这一份。  
   从真机导回来的密采样在你改表格之前可以直接播放，不必先重新生成。

```
摆姿态（度，本机 ID 1–15）
        ↓
生成序列（弧度，同一顺序）
        ↓
左侧预览 / ▶ 播放
        ↓
导出 *_joints.csv
        ↓
可选：串口下发到实机
```

预览和导出读的是同一组关节角，不换单位、不改 ID 顺序。  
有一个例外：写进三维模型时，**12 号脖子俯仰会取反**。表格和导出文件仍是电机角，只有画面上的脖子方向反过来，用来对齐实机。

---

## 怎么打开

需要 MATLAB R2022a 或更新版本，以及 Robotics System Toolbox。  
Simscape Multibody 只在做动力学孪生时才需要。真下发还要用 MATLAB 的 `serialport`。

```matlab
cd('d:\microDuck\CyberDuck_MATLAB')
setup_path
CyberDuckMotionEditor
```

也可以运行 `run_editor`。命令行演示是 `startup_demo`。

打开后是一帧默认姿态（轮行收缩）。腿的角度在 `robot/joint_catalog.json` 的 `drive_default_deg` 里。头颈初始值是电机角：头俯仰 87.16°，脖子俯仰 83.16°，头 yaw / roll 为 0°。

---

## 界面四块

| 区域 | 做什么 |
| --- | --- |
| 顶栏 | 换机器人、加载或导入动作、生成序列、确认、导出 |
| 左上 | 刚体树预览。拖动只旋转，滚轮不缩放 |
| 左下 | 当前关键帧：选关节、滑条、对称、回零、新建、增删帧 |
| 右上 | 关键帧表，以及关节波形。表的列顺序是本机 ID 1–15，单位是度 |
| 右下 | 时间轴、采样率、插值、播放速度、串口 |

点表格里的角度会选中该关节，预览上出现黄轴。此时滚轮以 ±2° 改角度，横滑条不动。点表格空白处，滚轮才左右滚动表格。

点机体可选中对应关节。左右对称打开后，改一条腿，另一条腿跟着变：髋 pitch、膝、踝同号，髋 roll 和 yaw 取反。

---

## 顶栏和左下按钮

| 按钮 | 结果 |
| --- | --- |
| 导入 URDF | 换成别的机器人。只认转动关节，预览按关节名驱动，不走 CyberDuck 的滚轮耦合 |
| 内置 | 回到 CyberDuck 的 15 个关节 |
| 刷新预览 | 按当前姿态重画模型，并重新锁定视野大小 |
| 导入姿态 | 粘贴或读入一帧 14 或 15 个角度，写入当前关键帧 |
| 导入动作 | 读回 `*_joints.csv`（也可读以前的 JSON），可直接播放，也能改关键帧 |
| 加载 | 载入内置示例 `home_hold` / `nod_hello` / `lean_forward` |
| 生成序列 | 把表格插成密采样，存到 `sequences/` |
| 孪生确认 | 用刚体树把整段序列再播一遍 |
| 导出 | 先说明命名规则，再用资源管理器选目录和文件名。只写 CSV |
| 回零 | 只把当前关键帧设成默认姿态 |
| 新建 | 先把当前动作存进 `sequences/`，再清空时间轴，留下一帧默认姿态 |
| 追加 / 复制 / 插入 / 删除 | 改关键帧行 |
| 反向选中关节 | 在关键帧表上：先点中某一列，再点这个按钮，该关节所有帧的角度取反 |

导出只得到一个文件：

- `<名称>_joints.csv`：`t_s` 加 `id01` … `id15`，单位弧度

不再写出 `*_deploy.json`。工程里已有的 JSON 仍可以导入。

勾选「仅导出」时不打开串口。取消勾选并填写端口（如 `COM3`）才会下发。

---

## 导入真机动作并播放

真机录下来或以前导出的文件放在 `deploy/out/`，例如 `savingAction1711.csv`。文件是弧度，列是 `t_s, id01 … id15`。不要勾「输入为度」，也不要把整段轨迹贴进「导入姿态」（那个按钮只收一帧）。

1. 打开编辑器。
2. 点顶栏 **导入动作**，选 `*_joints.csv` 或同目录的 `*_deploy.json`。  
   也可以在 **导入姿态** 窗口里点 **从文件**，选同一个 CSV。多行数字会被当成整段动作，而不是一帧。
3. 右侧表格出现抽出来的关键帧（度），左侧立刻显示第一帧姿态。
4. 点右下角 **▶**。此时播的是文件里的原始采样，不用先点「生成序列」。

旁边如果有同名 `*_deploy.json` 且里面带了关键帧，表格用那一组关键帧。没有的话，就按轨迹变化从密采样里抽出少量关键帧，方便之后改。

导入之后如果改了表格，旧采样会作废。要再播，先点 **生成序列**（每关键帧 0.5 秒，每段均匀 25 帧），再点 ▶。

命令行等价写法：

```matlab
seq = cyberduck.loadMotionFile('deploy/out/savingAction1711.csv');
cyberduck.playOnRigidBodyTree(seq);
```

---

## 编辑关键帧

表格一行就是一个关键帧：`t_s` 加 15 个关节角（度）。时间间隔固定 **0.5 秒**，拖时间轴右缘或改「时长」都不会把间隔拉开。

| 操作 | 怎么做 | 预览 |
| --- | --- | --- |
| 选关节 | 点表格里的数字，或点左侧机体 | 黄轴对准该关节，左下滑条跟着变 |
| 改角度 | 拖滑条、在角度框里输入，或在选中的格子上滚轮（±2°） | 松手或停滚后写入表格；拖动中只刷新模型 |
| 左右对称 | 按下「左右对称」再改一条腿 | 髋 pitch、膝、踝同号，髋 roll、yaw 取反 |
| 加一帧 | **追加** / **复制** / **插入** | 新帧与上一帧相隔 0.5 秒，姿态先复制当前帧 |
| 删一帧 | **删除** | 至少留 1 帧，时间重新排成 0、0.5、1.0… |
| 回到默认姿态 | **回零** | 只改当前这一帧 |
| 另起一段 | **新建** | 先把现在的动作存进 `sequences/`，再清空成一帧默认姿态 |
| 看过渡 | 拖底部黄线，或点 ▶ | 时间轴和波形图上的黄线一起移动 |
| 定稿 | **生成序列** | 均匀线性插值，每 0.5 秒补 25 帧，并写入 `sequences/` |
| 反向一列 | **反向选中关节** | 当前选中关节的全部关键帧角度取反；已生成的采样一并取反 |

改完关键帧再导出，导出去的是本机 ID 1–15 的弧度 CSV。

---

## 关节波形

关键帧表下方是各关节角度随时间的曲线，纵轴是度。圆点是关键帧；生成或导入整段采样后，曲线按密采样来画。黄线与下方时间轴是同一时刻，拖进度或播放时一起移动。

左侧每个关节名前有勾选框，默认全部勾选：

| 操作 | 结果 |
| --- | --- |
| 取消某一行的勾 | 隐藏这一路曲线 |
| 再勾上 | 重新显示 |
| **全部隐藏** | 取消所有勾选，波形清空 |
| **单独显示** | 只保留当前点中的那一个关节。先在列表里点某一行；没点过列表时，用关键帧表里正在选中的关节 |

波形用 MATLAB 的 `uitable` 做勾选列表，用 `axes` 和 `plot` 画曲线。

---

## 用到的 MATLAB 工具

编辑器窗口是 MATLAB 自带的图形界面，机器人本体靠 Robotics System Toolbox。Simscape 和串口只在确认动力学或真下发时才用。

| MATLAB 工具 | 用在哪里 |
| --- | --- |
| `uifigure` 这一代之前的 `figure`、`uicontrol`、`uipanel`、`uitable` | 整个编辑器：按钮、关节表、滑条、时间轴 |
| `uigetfile`、`uiputfile` | 「导入动作 / 从文件」选 CSV 或 JSON；「导出」只选 CSV 的目录和文件名 |
| `fileread`、`textscan`、`jsondecode`、`jsonencode` | 读 CSV / 旧 JSON；生成序列仍用 `jsonencode` 存到 `sequences/`。导出部署包不再写 JSON |
| Robotics System Toolbox：`importrobot` | 读 `CyberDuck_V2.urdf` 和 STL，建成 `rigidBodyTree` |
| `homeConfiguration`、`getTransform` | 把关节角写进模型，并算出每个连杆的位置（黄轴、点选关节） |
| `show` | 左上角三维预览和 ▶ 播放时刷新网格。约 30 帧每秒，避免每个采样点都重画 |
| `plot`、`axes` | 右下关节波形，以及和下方进度条同步的黄线 |
| `interp1`（方法 `linear`） | 「生成序列」时，在两个关键帧之间均匀补 25 帧 |
| `camva`、`camtarget`、`view`、`axis` | 锁定视野大小，只允许拖动旋转；头顶留空，避免头被坐标盒切掉 |
| Simscape Multibody：`smimport`、Simulink 模型 | 仅「孪生确认」且模型已接好 `cyberduck_q` 时使用。日常预览不打开它 |
| `serialport` | 取消「仅导出」并填写 `COM` 口时，把同一套关节角发给实机 |

对应关系可以记成：

```
导入 CSV/JSON     uigetfile + textscan / jsondecode
        ↓
关键帧表          uitable（显示成度）
        ↓
三维预览 / 播放    importrobot → rigidBodyTree → show
        ↓
生成密采样        interp1，每段 25 帧
        ↓
波形              uitable 勾选 + plot
        ↓
导出              只写 CSV；可选 serialport
```

---

## 关节顺序

编辑、播放、导出都用本机 ID。定义在 `robot/joint_catalog.json` 的 `machine_joint_order`。

| ID | 关节 |
| --- | --- |
| 1 | 右踝 / 右轮 |
| 2 | 右膝 |
| 3 | 右髋 pitch |
| 4 | 右髋 roll |
| 5 | 右髋 yaw |
| 6 | 左踝 / 左轮 |
| 7 | 左膝 |
| 8 | 左髋 pitch |
| 9 | 左髋 roll |
| 10 | 左髋 yaw |
| 11 | 头俯仰 |
| 12 | 脖子俯仰 |
| 13 | 头偏航 |
| 14 | 头侧倾 |
| 15 | 嘴 |

URDF 里还有一套内部顺序 `actuated_joint_order`（从右髋 yaw 排到嘴）。预览写模型时会把本机 ID 重排过去。滚轮不是独立指令，由踝关节按 `mimic_multiplier` 带出来，只用于显示。

---

## 一次编辑背后调用了什么

### 打开

| 步骤 | 调用 |
| --- | --- |
| 把工程加进路径 | `setup_path` |
| 读关节表、限位、默认角 | `cyberduck.loadCatalog`，`cyberduck.defaultPoseDeg` |
| 用 URDF 建刚体树 | `cyberduck.buildRigidBodyTree`（内部是 `importrobot`） |
| 画出当前姿态 | `cyberduck.applyConfig`，再 `show` |

`applyConfig` 做三件事：按关节名写入刚体树，展开左右滚轮，并把 12 号脖子俯仰取反。

### 改一个角度

滑条、滚轮或直接改表格，都只改当前关键帧的度。拖动过程中先记在内存里，约 16 ms 刷新一次预览，松手或停滚后再写回表格。这样不会每个刻度都重画整张表。

预览路径是：

`度 → 弧度 → applyConfig → Robotics System Toolbox 的 show`

### 生成序列

`cyberduck.makeSequence` 先把关键帧时间排成 0、0.5、1.0… 秒，再用 MATLAB 的 `interp1(..., 'linear')` 在每一段里均匀取 25 帧。  
`cyberduck.validateSequence` 检查时间是否递增、有没有非法数、关节有没有超限位。  
通过后 `cyberduck.saveSequence` 用 `jsonencode` 写成 `sequences/<名字>.json`。  
`cyberduck.sequenceFingerprint` 给这套 `t + q` 算指纹，用来确认导出的是同一份数据。

改过关键帧之后，旧的密采样作废，需要重新生成。导入的真机动作在你改表之前可以直接播放。

### 播放和孪生确认

界面里的 ▶ 直接播当前采样，大约 30 帧每秒更新模型。

「孪生确认」调用 `cyberduck.confirmInTwin`：

- 默认走 `cyberduck.playOnRigidBodyTree`（刚体树动画）
- 若 `models/CyberDuck_Twin.slx` 已经接好 `cyberduck_q`，`Backend='auto'` 才会走 `cyberduck.playOnSimscape`
- 模型还没接线时，只打开模型并退回刚体树。接线情况用 `cyberduck.simscapeModelWired` 判断

Simscape 模型由 `cyberduck.importSimscapeModel` 从 URDF 生成，关节驱动由 `cyberduck.wireSimscapeJoints` 说明怎么接。编辑器日常预览不打开 Simulink。

### 导入

| 操作 | 调用 |
| --- | --- |
| 导入一帧姿态 | 编辑器自己解析数字。内置机器人按本机 ID 填进当前行 |
| 导入整段动作 | `cyberduck.loadMotionFile`。CSV 会顺便找同名 `*_deploy.json` 里的关键帧；没有关键帧时按轨迹抽成少量关键帧 |
| 导入别的 URDF | MATLAB `importrobot`。序列契约变成 `generic`，不再要求 15 个 CyberDuck 关节 |

### 导出和下发

`cyberduck.executeOnRobot`：

1. 用 `cyberduck.toMachineSequence` 保证列序是本机 ID 1–15
2. `cyberduck.writeJointCsv` 只写 `<名称>_joints.csv`，不写 JSON
3. `DryRun=false` 且填了端口时，用 `serialport` 发送  
   握手 `CYBERDUCK_SEQ`，每帧是 `uint32` 毫秒时间加 15 个 `float32` 关节角，结束 `CYBERDUCK_SEQ_END`

`cyberduck.machineToActuated` 和 `cyberduck.reorderJoints` 只在本机顺序和 URDF 顺序之间倒腾，不改变角度数值。脖子取反只发生在 `applyConfig` 里。

### 新建

当前表格如果不是「没改过的一帧默认姿态」，就先 `makeSequence` + `saveSequence` 存到 `sequences/`。内置示例名不会被覆盖，会另存成带时间的文件名。然后表格清空，只留一帧 `defaultPoseDeg`。

---

## 目录

| 路径 | 作用 |
| --- | --- |
| `apps/CyberDuckMotionEditor.m` | cyberTwin 编辑器窗口 |
| `+cyberduck/` | 上面列出的关节、序列、预览、导出函数 |
| `robot/CyberDuck_V2.urdf` | 刚体树和 Simscape 用的机器人描述 |
| `robot/joint_catalog.json` | 关节顺序、限位、默认姿态、滚轮倍率 |
| `robot/meshes/` | 预览用的 STL |
| `sequences/` | 生成或新建时保存的动作 |
| `deploy/out/` | 导出的默认目录 |
| `models/` | Simscape 模型 `CyberDuck_Twin.slx` 和关节驱动数据 |
| `setup_path.m` | 把工程加入 MATLAB 路径 |
| `run_editor.m` | 打开编辑器 |
| `open_twin.m` | 打开 Simscape 模型 |

---

## 和实机方向有关的约定

同一条腿上，仿真和电机的正方向并不完全相同。编辑器表格使用你输入的角度；写进 URDF 刚体树时只对 **12 号脖子俯仰** 取反。

左右腿在模型里的关系是：髋 pitch、膝、踝左右同号；髋 roll、髋 yaw 左右相反。点「左右对称」时按这个关系填对侧，不是 15 个数全部取反。
