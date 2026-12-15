# CyberDuck 数字孪生动作编辑器

用 MATLAB 摆 CyberDuck 的关节姿态，在三维预览里看动作，再把同一套关节角导出给实机。

编辑器界面是 `apps/CyberDuckMotionEditor.m`。关节运算、校验、回放和导出都在 `+cyberduck/` 包里。

---

## 它在做什么

一条动作分两层：

1. **关键帧**  
   表格里的少数几行。每行是一个时刻（秒）和 15 个关节角（度）。这是你改的东西。

2. **采样序列**  
   点「生成序列」之后，按采样率把关键帧插成密轨迹（默认 50 Hz，单位弧度）。播放、孪生确认、导出用的都是这一份。

```
摆姿态（度，本机 ID 1–15）
        ↓
生成序列（弧度，同一顺序）
        ↓
左侧预览 / ▶ 播放
        ↓
导出 *_joints.csv 与 *_deploy.json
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
| 右上 | 关键帧表。列顺序是本机 ID 1–15，单位是度 |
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
| 导入动作 | 读回以前导出的 `*_joints.csv` 或 `*_deploy.json`，可直接播放，也能改关键帧 |
| 加载 | 载入内置示例 `home_hold` / `nod_hello` / `lean_forward` |
| 生成序列 | 把表格插成密采样，存到 `sequences/` |
| 孪生确认 | 用刚体树把整段序列再播一遍 |
| 导出 | 先说明命名规则，再用资源管理器选目录和文件名 |
| 回零 | 只把当前关键帧设成默认姿态 |
| 新建 | 先把当前动作存进 `sequences/`，再清空时间轴，留下一帧默认姿态 |
| 追加 / 复制 / 插入 / 删除 | 改关键帧行 |

导出得到两个文件：

- `<名称>_joints.csv`：`t_s` 加 `id01` … `id15`，单位弧度
- `<名称>_deploy.json`：同一条序列，并带上关键帧，方便再导回来编辑

勾选「仅导出」时不打开串口。取消勾选并填写端口（如 `COM3`）才会下发。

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

`cyberduck.makeSequence` 按你选的插值（`pchip` / `linear` / `spline`）填过渡帧。  
`cyberduck.validateSequence` 检查时间是否递增、有没有非法数、关节有没有超限位。  
通过后 `cyberduck.saveSequence` 写成 `sequences/<名字>.json`。  
`cyberduck.sequenceFingerprint` 给这套 `t + q` 算指纹，用来确认导出的是同一份数据。

改过关键帧之后，旧的密采样作废，需要重新生成。导入的动作在你改表之前可以直接播放。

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
2. `saveSequence` 写 JSON，`cyberduck.writeJointCsv` 写 CSV
3. `DryRun=false` 且填了端口时，用 `serialport` 发送  
   握手 `CYBERDUCK_SEQ`，每帧是 `uint32` 毫秒时间加 15 个 `float32` 关节角，结束 `CYBERDUCK_SEQ_END`

`cyberduck.machineToActuated` 和 `cyberduck.reorderJoints` 只在本机顺序和 URDF 顺序之间倒腾，不改变角度数值。脖子取反只发生在 `applyConfig` 里。

### 新建

当前表格如果不是「没改过的一帧默认姿态」，就先 `makeSequence` + `saveSequence` 存到 `sequences/`。内置示例名不会被覆盖，会另存成带时间的文件名。然后表格清空，只留一帧 `defaultPoseDeg`。

---

## 目录

| 路径 | 作用 |
| --- | --- |
| `apps/CyberDuckMotionEditor.m` | 编辑器窗口 |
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
