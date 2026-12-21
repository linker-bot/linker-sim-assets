# 机器人模型参考

[English](asset-reference.md) · [中文首页](../README.zh-CN.md)

## 加载哪个文件

| 你使用 | 加载 |
| --- | --- |
| MuJoCo | `assemblies/lw_v0/lw_v0.xml`（整个工作站）、`assemblies/lw_v0_o30/lw_v0_o30.xml`（配 O30 灵巧手的工作站）或 `assemblies/l30_left_bench/l30_left_bench.xml`，或单个单元：`left.xml`、`right.xml`、`top_camera.xml`。单独加载一个部件：该部件目录中的 `.xml`，例如 `arms/ar5_08/ar5_08_left.xml`、`hands/<hand>/<hand>_<side>.xml` |
| ROS、Isaac Sim、PyBullet、Drake、viser 等 URDF 工具 | `assemblies/lw_v0/lw_v0.urdf`、`assemblies/lw_v0_o30/lw_v0_o30.urdf` 或 `assemblies/l30_left_bench/l30_left_bench.urdf`，或某个部件的 `.urdf`，例如 `hands/<hand>/<hand>_<side>.urdf` |
| Python（`linker-sim-mujoco`、`linker-sim-isaac`） | 从本仓库的某个标签安装 `linker-lw-v0`，例如在 `pyproject.toml` 中写 `"linker-lw-v0 @ git+https://github.com/linker-bot/linker-sim-assets@v3.0.0"`；然后 `importlib.resources.files("linker_lw_v0") / "assemblies/lw_v0/lw_v0.xml"` |

`linker-lw-v0` 包含 LW-v0 的文件（路径与本仓库相同）、它用到的 O6 网格，以及
`hands/o6/sdk_channels.yaml`、`motor.yaml` 以及 `arms/ar5_08/controller.yaml`；配 O30 灵巧手的 LW-v0 也一样
（`assemblies/lw_v0_o30/`、O30 的网格、`sdk_channels.yaml` 和 `motor.yaml`，以及 AR5_08 → O30 转接件的网格）。包中没有代码。其他文件（包括 L30 左手台架）请克隆本仓库或下载 ZIP。

`lw_v0.xml` 用 MuJoCo 的 `<attach>` 放置四个单元：`left.xml`、`right.xml`（各为一个关节链：机械臂、
法兰、灵巧手、相机支架和腕部相机）、`top_camera.xml`（装在立柱支架上的 ZED 2i）以及工作台。不支持
`<attach>` 的仿真器可以分别加载各单元，并按 `lw_v0.xml` 中的位姿自行放置。

## 部件和装配体

每个部件都是一个独立的机器人，有自己的 MJCF、URDF 和网格，可以单独加载：机械臂、灵巧手、法兰、支架、
相机、工作台。部件的根刚体位于其自身原点；在另一个部件连接的位置，它有一个空的坐标系 `mount_<child>`
（安装坐标系），由父部件决定子部件的位置。[MOUNTS.md](../MOUNTS.md) 列出每个安装坐标系、它的坐标轴以及能装在
上面的部件。每项信息只存在于一个文件中：LW-v0 中的 O6 就是 `hands/o6/o6_<side>.xml`，而不是它的副本。

装配体（`assemblies/lw_v0/`、`assemblies/l30_left_bench/`）由部件组成，通过两个手工编辑的文件描述：`assembly.yaml` 列出每个单元的部件、
它们的名称前缀以及各自装在哪个安装坐标系上；`lw_v0.xml` 放置各单元，并包含求解器选项和初始姿态关键帧。
MJCF 无法把一个部件放进另一个已连接的部件内部，因此由 `tools/assemble.py` 生成各单元（`left.xml`、
`right.xml`、`top_camera.xml`）和 `lw_v0.urdf`：它把每个部件的 XML 复制到其安装坐标系中，给名称加上前缀，
并在 `parts_collide: false` 时让同一单元中的不同部件互不碰撞。该工具本身不含任何物理参数；生成的单元编译后
与 MuJoCo 自身的组合方式（`MjSpec`）得到的结果完全相同。生成的文件已提交到仓库，因此无需运行任何程序即可加载。

## 坐标系和单位

- 米、千克、秒、弧度。每个网格都在其连杆坐标系中，单位为米。
- LW-v0 的世界坐标系：原点在两个机械臂底座之间、立柱顶部；x 朝前（朝向工作台，即腕部相机的视野方向），
  y 指向左臂，z 朝上。台面在 z = -0.5 m，地面在 z = -1.267 m（工作台脚底）。
- 名称：在 `lw_v0.xml` 中，每个名称都以其单元和部件作为前缀（`left/` + `arm_`、`flange_`、`hand_`、
  `bracket_`、`camera_`；`top_camera/` + `sensor_`；`support/`），例如
  `left/arm_AR5_5_08L_W4C4A6_joint_1`、`left/hand_lh_index_mcp_pitch`。`lw_v0.urdf` 使用相同的名称。
  部件自己的文件使用部件自身的名称（`lh_index_mcp_pitch`）。
- L30 左手台架使用 LW-v0 的世界坐标系（同一个支撑件、同一位置）和相同的前缀：`left/hand_`（灵巧手）、
  `top_camera/sensor_`、`support/`。

## LW-v0

| | |
| --- | --- |
| 关节 | 每侧：7 个机械臂关节、6 个驱动的手部关节、5 个与之耦合的手部关节；共 36 个 |
| 驱动 | 每侧 7 个机械臂关节和 6 个手部关节上的位置驱动（`<actuator>`） |
| 初始姿态 | `lw_v0.xml` 中的关键帧 `home` |
| 物理 | 480 Hz（`timestep` 1/480 s）、离散时间积分器（`discrete`）、Newton 求解器、椭圆摩擦锥、`impratio` 1000；见 `lw_v0.xml` 的 `<option>` |

相机（相机部件中的 `<camera>`；相机沿其光学坐标系的 +z 方向观察，图像 x 向右、y 向下，与 OpenCV 相同）：

| 相机 | 型号 | 分辨率 | fx, fy（像素） | 真机帧率 |
| --- | --- | --- | --- | --- |
| `left/camera_rgb_optical`、`right/…` | Gemini 335L 彩色 | 1280 × 800 | 596.81, 593.02 | 60 Hz |
| `left/camera_depth_optical`、`right/…` | Gemini 335L 深度 | 1280 × 800 | 640.00, 627.87 | 30 Hz |
| `top_camera/sensor_left_optical` | ZED 2i 左目，2.1 mm 镜头 | 1280 × 720 | 448.13, 514.13 | 60 Hz |

主点位于图像中心。帧率不在文件中。

### MJCF 有而 URDF 无法表达的内容

URDF 无法表达以下内容，因此它们只在 MJCF 中：

- 驱动及其增益（`<position kp kv>`）、电枢惯量（armature）
- 重力补偿：除 O30 的橡胶垫外，所有机器人刚体都开启重力补偿（`gravcomp="1"`）
- 接触参数：摩擦、`condim`、`solref`、`solimp`、`margin`、`gap`；哪些刚体对之间不碰撞
  （`<contact><exclude>`）：一个机械臂单元内部只有不同手指之间会碰撞
- 灵巧手耦合的刚度（`<equality>`）；URDF 的 `mimic` 只有比例
- O30 橡胶垫的弹簧：URDF 没有弹簧，因此每个橡胶垫是处于静止位置的四个固定连杆（`<link>_pad_x`、`_pad_y`、
  `_pad_spin`、`_pad`），带有其质量和接触球
- 求解器选项、初始姿态关键帧和相机内参

`lw_v0.urdf` 包含其余内容：带质量和惯量的连杆、视觉和碰撞网格、带限位的关节、以 `mimic` 表示的耦合、
阻尼和摩擦。其中：
- `effort` 是 MJCF 中的力矩限制（机械臂 J1–J4 120 N·m，J5–J7 100 N·m；手部拇指横摆 10，其他驱动 60）；
  耦合的手部关节没有驱动，因此 effort 为 0
- `velocity` 不由 MJCF 仿真。机械臂的数值是机器人控制器的运动限制（J1–J7：0.39、0.32、0.39、0.39、
  0.49、0.49、0.49 rad/s）；手部驱动为 1 rad/s，耦合关节为其乘以耦合比例

### 实测与建模

- 质量、惯量和运动学：来自制造商的 URDF 和 CAD。
- 驱动、力矩限制和接触参数：建模得到。这些数值用于 LW-v0 抓取策略的训练和推理。
- 碰撞形状：凸包，即抓取策略训练时使用的形状；不是视觉网格。
- 颜色：由硬件团队对照产品照片匹配，不是制造商的色号。工作台台面为防静电垫的绿色（`#2E7D5B`），由我们选定，
  并非实测。
- 相机外壳：制造商自己的网格（见 NOTICE）。

## L30 左手台架

L30 左手放在 LW-v0 的支撑件上，没有机械臂：手掌心朝上平放在工作台中央，手指朝向机械臂底座立柱和顶部
相机。这只手就是手内旋转策略（让一个 4 cm 圆柱绕竖直轴转动）训练所用的模型，训练在 Isaac Lab（MuJoCo-Warp）
和 MuJoCo 中完成；同样的物理参数曾部署到真实的手上。几何是修正后的 L30 左手，已由硬件团队确认。

| | |
| --- | --- |
| 关节 | 21 个：腕部俯仰、16 个驱动的手指关节（拇指 4 个，其他每指 3 个），以及每根手指 1:1 耦合到 PIP 的 DIP 关节 |
| 驱动 | 16 个手指关节上的位置驱动（`<actuator>`），kp 1 N·m/rad，kv 0.1 N·m·s/rad，无力矩限制；腕部俯仰上 kp 1000、kv 20，把腕部保持在目标位置。手指驱动在前，顺序与策略的动作相同 |
| 位置 | 手的底座（`left/hand_lh_hand_base_link`，站点 `wrist_mount`）在 (0.5395, 0.0047, -0.4648)；掌心朝上（底座 +x 沿世界 +z），手指沿 -x，即训练时的朝向。底座连杆的背面贴在台面上（z = -0.4998），整只手的投影（x 0.146 到 0.539）在工作台中央。底座连杆和工作台都是固定的，不会发生碰撞；活动连杆始终高出台面至少 12 mm |
| 初始姿态 | `l30_left_bench.xml` 中的关键帧 `home`：所有关节为 0，手张开 |
| 物理 | 240 Hz（`timestep` 1/240 s）、Euler、Newton 求解器（100 次迭代、50 次线搜索迭代）、棱锥摩擦锥、impratio 1、关闭 multi-CCD；在 `l30_left_bench.xml` 和 `hands/l30/l30_left.xml` 的 `<option>` 中 |
| 相机 | `top_camera/sensor_left_optical`，与 LW-v0 相同 |

与 LW-v0 的手不同，L30 的刚体没有重力补偿。它的关节 armature 5e-4、阻尼 0.01、摩擦损耗 0.01（腕部：
armature 0.1）。碰撞形状是各连杆网格的凸包（`meshes/collision/`），摩擦 0.5。指尖（`lh_<finger>_elastomer`）
有自己的接触参数：摩擦 2.0 / 0.1 / 0.02，solref 0.02 1，solimp 0.95 0.99 0.001。L30 的控制器没有建模：驱动就是
策略训练时的驱动。`l30_left.urdf` 的 effort 和 velocity 为 0，因为没有给出限值。

## LW-v0 配 O30 灵巧手

`assemblies/lw_v0_o30/`：把 LW-v0 两侧机械臂上的 O6 换成 LinkerHand O30。机械臂、相机、支撑件、场景布局、
求解器选项和名称都与 LW-v0 相同（`left/hand_lh_<joint>`、…）；O30 装在 `flanges/ar5_08_o30` 上，位置与 LW-v0
的 O6 在其法兰上的位置相同（机械臂工具点之外 0.0205 m，绕 z 转 π），因此掌心朝向相同。该转接件是建模得到的，
不是硬件上的转接件：一个直径 63 mm、从工具点延伸到 O30 安装面的圆盘（[MOUNTS.md](../MOUNTS.md)）。

| | |
| --- | --- |
| 关节 | 每侧：7 个机械臂关节、20 个手部关节（全部驱动）和 20 个橡胶垫弹簧关节（每个指尖垫 4 个）；共 94 个 |
| 驱动 | 每侧 7 个机械臂关节和 20 个手部关节上的位置驱动，按关节顺序排列 |
| 初始姿态 | `lw_v0_o30.xml` 中的关键帧 `home`：LW-v0 的机械臂姿态，每个手部关节为 0（下限略高于 0 的关节取其下限），橡胶垫处于静止位置 |
| 物理 | 与 LW-v0 相同：480 Hz、`discrete` 积分器、Newton 求解器、椭圆摩擦锥、`impratio` 1000 |
| 相机 | 与 LW-v0 相同 |

O30 的驱动是建模得到的（见[灵巧手](#灵巧手)和[灵巧手电机](#灵巧手电机handshandmotoryaml)）：每个关节的力矩预算是
手册给出的指尖力（四指 30 N，拇指 24 N）乘以该关节的力臂，速度限制是硬件团队 URDF 中的 velocity，传动按其力矩
预算缩放。

已验证：在 Isaac Lab 中用它训练抓取策略，训练方法与 O6 的相同。物体放在桌面上同一位置（x 0.429、y 0.321 m，± 15 mm）时，3,200 个训练物体的
抓取成功率为 96.42 %，93 个 YCB 物体为 83.01 %（发布标准：93.3 % 和 77.7 %）；在整个摆放区域上为
94.46 % 和 82.74 %。这是 3.0.0 的结果：2.3.0 的策略加上橡胶垫后微调 300 次更新（2.3.0：95.65 % 和
82.31 %，整个区域 93.75 % 和 80.38 %；2.0.0：96.84 % 和 80.27 %，整个区域 95.32 % 和 80.81 %）。冻结在
`tests/verified/lw_v0_o30.json` 中。

## 机器人控制器

真实的机械臂和灵巧手在指令与关节之间都有控制器。它们的行为不在 URDF 或 MJCF 中，这两种文件只描述机构和
位置驱动。常数在数据文件中；`linker-sim-mujoco` 和 `linker-sim-isaac` 实现了这两个模型。**只加载 MJCF 的仿真器只有驱动、
没有这些控制器：** 手指会以 60 N·m 驱动所允许的速度到达目标，比真实的手快得多、力量也大得多。

### 灵巧手电机（`hands/<hand>/motor.yaml`）

O6 和 O30 运行 `geared-shaft-v2`。`geared-shaft-v1` 是 1.1.0 及之前 O6 的模型；指定该模型的 `motor.yaml`
保持原来的行为。

灵巧手的每个驱动关节由一根电机轴通过自锁减速器带动。电机轴位置就是关节驱动的目标。MJCF 的 `<position>`
驱动（刚度 `Kp`、阻尼 `kv`，力矩上限为关节的 `actuatorfrcrange`）把关节拉向它，耦合关节通过 `<equality>` 跟随。
电机的常数在 `motor.yaml` 中；`motor.yaml` 的 `model` 指定仿真器必须运行的算法。

#### motor.yaml

| 键 | 类型 | 含义 |
|---|---|---|
| `schema_version` | int | 两个模型都为 `1` |
| `model` | string | `geared-shaft-v1` 或 `geared-shaft-v2` |
| `shafts` | 关节名称列表 | 驱动关节，也是下面每个列表的顺序。`{S}` 表示左右：`l`（左手）或 `r`（右手）。 |
| `motor_stiffness` | 标量 | N·m/rad：每弧度轴误差对应的电机力矩 |
| `advancing_cap` | 列表，每根轴一个 | N·m：推动电机轴的力矩预算 |
| `output_damping` | 列表 | N·m·s/rad：电机轴与关节之间的阻尼 |
| `viscosity` | 列表 | N·m·s/rad：电机和减速器的粘性损耗 |
| `speed_limit` | v1：标量。v2：标量或列表 | rad/s：电机轴的最大速度 |
| `shaft_inertia` | 仅 v2，可选；标量或列表 | kg·m²：电机轴的加速惯量。缺省或为 0：不限制加速 |

**派生常数**，对驱动关节 `j` 的每根轴 `i`：
- `Kp`、`kv` 是驱动的增益。`cap` 是关节 `actuatorfrcrange` 的上界。
- `passive` 是电机轴感受到的被动阻尼：

```
passive_i = damping(j) + kv_i - output_damping_i + Σ_c damping(c) * r_c²
```

其中 `damping` 是 MJCF 中的关节阻尼。求和遍历通过线性关节等式约束 `q_c = r_c * q_j`（polycoef `0 r_c 0 0 0`）
耦合到 `j` 的关节 `c`。例如 O6 拇指屈曲：4 + 40 − 40 + 0.4 × 1.86² = 5.38384。

**定义域。** 每个模型都要求：
- `Kp > 0` 且 `cap > 1` N·m（力矩保护的余量）；
- `motor_stiffness, advancing_cap, output_damping, viscosity, speed_limit ≥ 0`；
- `viscosity + passive ≥ 0`。

v2 还要求 `shaft_inertia ≥ 0`。

#### 指令（两个模型）

每条指令（周期 `dt_c`，我们的产品中为 1/60 s）给每根轴一个目标 `t`：限制在关节范围内的指令。非有限的指令
保留该轴之前的目标。全文中 `sign(0) = 0`。

#### 力矩保护（两个模型）

每个物理步之前，把驱动的位置目标保持在驱动的力矩上限减去 1 N·m 之内：

```
torque = Kp * (target - q) - kv * q̇
if |torque| > cap - 1:
    target = q + (kv * q̇ + clamp(torque, ±(cap - 1))) / Kp
```

`q` 和 `q̇` 是该步测得的关节位置和速度。这样驱动从不被要求超出其能力。没有这一步时，在 MuJoCo 4 中处于力矩
上限的驱动会失去隐式阻尼并振荡，停转的手指可能再也张不开。

#### geared-shaft-v1

每条指令对每根轴 `s`，目标 `t`、测得的关节位置 `q` 及其在上一条指令时的值 `q0`：

```
v      = (q - q0) / dt_c                                          joint speed
tau    = clamp(motor_stiffness * (t - s), ±advancing_cap)          motor torque
load   = (tau - Kp * (s - (q + dt_c*v)) + output_damping * v)
         / (Kp + (output_damping + viscosity) / dt_c)               step the torque can make against the finger
free   = min(dt_c * speed_limit, dt_c * |tau| / (viscosity + passive))   step of the unloaded motor
step   = sign(tau) * min(max(sign(tau) * load, 0), |t - s|, free)    never backwards, never past t
s      = s + step
```

两条指令之间，驱动目标从旧的轴位置线性移动到新的轴位置。它还带有速度前馈 `output_damping / Kp × step / dt_c`，
并最终停在 `s + output_damping/Kp × step/dt_c`。重置时，`s` 为测得的关节位置，限制在关节范围内。

#### geared-shaft-v2

**每根轴的状态：** 轴位置 `s`、其速度 `w` 和目标 `t`。

**重置**（也按每个环境单独进行）：`s = clamp(q, joint range)`，`w = 0`，`t = s`。

**每个物理步**（周期 `dt`，我们的产品中为 1/480 s），在力矩保护之前进行。`q` 和 `q̇` 是被驱动关节在该步开始时
测得的位置和速度：

```
error   = t - s
tau     = clamp(motor_stiffness * error, ±advancing_cap)
d       = sign(tau);  T = |tau|
spring  = d * Kp * (s - q)                                          transmission load against the motion
credit  = min(d * q̇, max(d * w, 0))                                 joint speed counted, at most the shaft's own
loaded  = (T - spring + (output_damping + Kp*dt) * credit)
          / (viscosity + output_damping + Kp*dt)                    speed the torque can hold against the load
free    = speed_limit                                   if viscosity + passive = 0
        = min(speed_limit, T / (viscosity + passive))   otherwise   speed of the unloaded motor
spin_up = max(d * w, 0) + dt * max(T - max(spring, 0), 0) / shaft_inertia   if shaft_inertia > 0, else ∞
speed   = min(loaded, free, spin_up, |error| / dt)
speed   = 0  if spring >= T  or  speed < 0                          budget spent, or no torque: self-locked
s_new   = s + d * speed * dt, clamped into [min(s, t), max(s, t)]   never backwards, never past t
w       = (s_new - s) / dt;   s = s_new
target  = s + output_damping / Kp * w                               the drive's position target for this step
```

**性质。**
- **自锁。** 无论负载如何，电机轴都不会背离其目标运动。传动已经承受全部电机力矩（`spring ≥ T`）的电机轴
  不再前进。
- **自由运动。** 空载时，电机轴以 `min(speed_limit, advancing_cap / (viscosity + passive))` 运行，与 v1 中的
  速度相同。
- **关节速度。** 跑在电机轴前面的关节（例如惯性滑行，或被外部负载拉动）绝不会把电机轴拉得比它自身的速度更快。

**`shaft_inertia` 只限制加速。**
- 电机轴的加速度至多为其净力矩（电机力矩减去传动的负载，不计粘性阻力）除以该惯量。
- 减速不受限制，因为自锁蜗杆在负载下会停住。转子的动能不会带入停止过程。
- 步进本身已经相当于约 `(viscosity + output_damping + Kp*dt) * dt` 的加速惯量。
  - 它与物理步长成正比。
  - 在 O30 上为 0.002–0.01 kg·m²，在 O6 上为 0.09–0.14 kg·m²。
  - 小于它的 `shaft_inertia` 作用不大。
  - 在低阻尼的传动上，真实小电机的惯量（0.001–0.03 kg·m²）可能太小，无法防止电机轴启动时关节的速度
    超调。
- **如何设置。** 若已知转子惯量 × 减速比² 且大于步进本身的值，就使用它。否则使用
  `advancing_cap × 0.03 s / speed_limit`，使空载电机轴在全部力矩预算下约 30 ms 达到速度限制。

**精度。** 状态（`s`、`w`、`t`）为 float64。输入 `q`、`q̇` 和指令按引擎和动作层保存的精度使用：我们的产品中为
float32。驱动目标以引擎的精度（float32）写入。

### AR5_08 机械臂控制器（`arms/ar5_08/controller.yaml`）

xCore 控制器让关节沿时间最优、限制加加速度的轨迹运动，不超过各关节的 `max_velocity`、`max_acceleration`
和 `max_jerk`；一次运动中所有关节同时到达。它让 (J6, J7) 保持在凸八边形 `wrist_region` 内，该八边形的
包围盒就是 URDF/MJCF 中 J6/J7 的范围。驱动的力矩上限（J1–J4 120 N·m，J5–J7 100 N·m）在 MJCF 中。

## 灵巧手

每个灵巧手目录包含 `<hand>_left.urdf`、`<hand>_left.xml`，右手同理，以及 `sdk_channels.yaml` 和 `meshes/`；有电机模型的灵巧手
还有 `motor.yaml`。

- **O6**：LW-v0 中的灵巧手，单独使用：驱动、接触参数、碰撞凸包、耦合和求解器选项都与 LW-v0 中相同；电机模型
  `geared-shaft-v2`。
- **O30**（V3.4）：[LW-v0 配 O30 灵巧手](#lw-v0-配-o30-灵巧手)中的灵巧手，单独使用，带有其求解器选项。20 个驱动
  关节，每个由一个电机通过自锁减速器带动（`motor.yaml`，`geared-shaft-v2`），另有橡胶垫的 20 个弹簧关节（见下）。刚体、惯性参数、关节及其
  范围与硬件团队的交付完全一致（`calibrated.urdf`，V3.4），只是指尖连杆的一部分质量给了橡胶垫（见下）；右手是左手的镜像，(x, y, z) → (x, −y, z)，且与交付的
  右手相同（`tests/test_assets.py` 检查两只手的运动相同）。它的驱动是建模得到的：
  - 力矩预算（`advancing_cap`）：手册给出的指尖力（四指 30 N，拇指 24 N）乘以手指伸直时各关节到其指尖垫的力臂：
    手指 MCP 2.8、PIP 1.6、DIP 0.45 N·m；拇指 CMC 和 MCP 1.8、IP 0.7 N·m；侧摆关节取其手指 MCP 的值；
  - 速度限制：交付的 URDF 中各关节的 velocity（侧摆 0.5–0.6 rad/s，其他关节 1.05–3.0 rad/s）；
  - 每个关节的传动：`kp` = 12 × 力矩预算 / 0.048 rad（O6 手指的倍数和柔度），`kv` = `output_damping` =
    关节惯量临界阻尼的 0.7 倍；驱动的力矩上限（自锁关节能保持的力矩）为 1.15 × 力矩预算 + 1 N·m（2.0.0：
    12 倍预算），配合 1 N·m 的力矩保护，停转的关节最多保持其预算的 1.15 倍；粘性与关节阻尼之和为
    `budget / (1.25 × speed limit)`，使空载手指达到其速度限制；`shaft_inertia` 按上面的备用规则；
  - 驱动关节：armature 0.001，限位 `solimplimit` 0.95；碰撞类：`solref` 和 `solimp` 与 LW-v0 中 O6 的相同，摩擦
    1.5（O6 为 4），并按下面的橡胶垫改动；
  - 橡胶垫（3.0.0）：每个指尖有一个橡胶垫，装在四个弹簧关节上：`<link>_pad_sx` 和 `_sy`（沿表面）、`_tw`（绕法线
    扭转）和 `_n`（压入指尖）；最后一个刚体（`<link>_pad`）上有几排接触球，先接触物体，接触的球越多越硬。弹簧、
    阻尼和接触刚度拟合自橡胶垫的有限元模型：弹性模量 1.14 MPa，密度 1,080 kg/m³，四指厚 3.41 mm，拇指厚
    1.03 mm。橡胶垫的质量从其指尖连杆中扣除，因此连杆与橡胶垫合起来的质量和质心与之前相同；指尖的碰撞凸包在
    橡胶垫下方内缩，只保留滑动摩擦（`condim` 3）。手掌以及四指的近节和中节采用薄橡胶层的接触刚度（直接形式的
    `solref`；层厚 1.5 和 1.2 mm）；除指尖外，手的所有网格都有扭转摩擦和滚动摩擦（`condim` 6），橡胶垫的接触球有
    扭转摩擦（`condim` 4）。手部网格的优先级（priority）为 1，接触球为 2，因此与物体接触时采用手的接触参数，而不是
    物体的。手上各处的滑动摩擦仍为 1.5。橡胶垫的关节是被动的，不做重力补偿；其接触球在几何组（group）4 中。

  颜色依据产品渲染图：哑光白色和浅灰色外壳，指节、关节和腕环处为缎面和抛光金属，手背上有蓝色灯光。每只手 61 个
  凸碰撞块，每块最多 128 个顶点，另有橡胶垫的 88 个接触球。单独做一根手指的侧摆时，几度后就会碰到相邻手指（CAD 中也如此）；各手指一起
  张开时可以走完整个范围。SDK 通道映射（`sdk_channels.yaml`）依据 SDK 的 O30 配置（`linkerbot-hand` 1.0.1），
  该配置写明每个通道 0 和 100 的含义；映射已在两只手上按模型的运动学核对：拇指旋转（朝向食指）是 `cmc_roll`，
  拇指翻滚（从平行于手掌到垂直于手掌）是 `cmc_yaw`；这两个通道和四个侧摆通道的方向与其余通道相反，SDK 100
  对应关节上限（见 [SDK 通道](#sdk-通道)）。已在一只 O30 V3.4 右手上确认：通过 SDK 将这六个通道逐个从 30
  调到 70，每个都按其标注运动。左手是右手的镜像，使用同一映射。
- **L30 左手**：[L30 左手台架](#l30-左手台架)中的灵巧手，单独使用：物理参数和求解器选项与台架中相同。颜色依据硬件
  团队的材质，并调亮以便在查看器中看清手的形状：手上黑色的部分为哑光深灰（`l30_dark`），银色的部分（前臂面板、
  掌缘、手背）为有光泽的金属灰（`l30_grey`）。
- **L30 右手**：L30 左手的镜像，(x, y, z) → (x, −y, z)，即硬件团队由右手生成修正版左手的方式。它的几何就是
  v0.4.0 的右手，没有改变（左手是它的镜像）；驱动、关节和接触物理参数、碰撞凸包、颜色和求解器选项都取自左手并镜像。
  `tests/test_assets.py` 检查它是左手的镜像，并检查在相同指令下两只手的关节角相同。它没有单独的装配体。
- **L6、L20 Lite、L25**：内容与 v0.4.0 相同。它们以视觉网格的凸包进行碰撞。在获得它们的真实颜色之前（O6 已有），它们显示为统一的中性灰色。

### SDK 通道

灵巧手 SDK 为每个驱动关节收发一个 0 到 100 的数值，顺序由 SDK 自己定义。`sdk_channels.yaml` 列出每个
通道驱动哪个关节（`{S}` 为 `l` 或 `r`）：

- `channels`：SDK 的顺序；`reserved` 表示不驱动任何关节的预留位
- `legacy_channels`（L6）：早期设备的顺序
- `slots`（L25）：完整的 20 位 SDK 布局，其中 4 位为预留
- `convention: linear-fit-v0`：SDK 数值 100 对应关节下限，0 对应上限：

  ```
  angle = lower + (100 - value) / 100 * (upper - lower)
  value = 100 - 100 * (angle - lower) / (upper - lower)
  ```

  其中 `lower` 和 `upper` 是 URDF 中的关节限位；若 `clip_overrides` 中有列出，则以其为准。`clip_overrides`
  中的一对数值依次是 SDK 100 和 SDK 0 对应的角度；先写上限、后写下限时该通道反向：SDK 100 对应关节上限，
  0 对应下限（O30 的两个拇指根部通道和四个侧摆通道）。这样的一对数值并非从小到大排列，因此换算前应先把 SDK
  值限制在 0–100，而不是直接用这对数值限制角度（或取其中的最小值和最大值）。

### 尚未验证

L6、L20 Lite 和 L25 能在 MuJoCo 中编译，其 URDF 与 MJCF 一致（见下面的测试），但我们尚未仿真
验证。它们的数据中已知的差异（待与硬件团队一起修正）：

- 左右手不一致：L25 的 URDF effort/velocity（左手 100/1，右手 1/100）；L20 Lite 的连杆质量（最多相差
  2.3 倍）、两个 effort 限制以及无名指/小指耦合（左 1.30，右 1.34）。
- URDF 中的关节阻尼和摩擦与 MJCF 不同（MJCF：阻尼 4–5，摩擦损耗 0.5）。
- 它们的 MJCF 驱动没有力矩限制。

## LW-v0 的已知问题

LW-v0 保留了两个产品验证时的几何。以下问题推迟到后续工作站（LW-v1）解决，因为修正它们会改变物理或相机视角：

- 腕部相机在支架上的位置比支架 CAD 中高 16.4 mm。
- 顶部相机的光学坐标系沿光轴比 ZED 2i 官方描述中的位置靠前 22.7 mm。

## 版本

每个版本是一个 git 标签 `v<主版本>.<次版本>.<修订号>`；`linker-lw-v0` 包的版本号与之相同。固定（pin）一个
标签（或它的提交），得到的就是那一版的文件。

**3.x 保持不变的内容**（从 3.0.0 起，直到 4.0.0），针对已验证的装配体（各自冻结在
`tests/verified/<装配体>.json` 中）及组成它们的部件：

- LW-v0（`assemblies/lw_v0/`）；
- LW-v0 配 O30 灵巧手（`assemblies/lw_v0_o30/`）及其部件：O30 左右手和 AR5_08 → O30 转接件（`flanges/ar5_08_o30`）；
- L30 左手台架（`assemblies/l30_left_bench/`）及其部件（L30 左手、支撑件、ZED 2i 及其支架）；
- 由测试保证为左手镜像的 L30 右手。

保持不变的是：

- **路径：** `assemblies/lw_v0/lw_v0.xml`、`left.xml`、`right.xml`、`top_camera.xml`、`lw_v0.urdf`；
  `assemblies/lw_v0_o30/lw_v0_o30.xml`、`left.xml`、`right.xml`、`top_camera.xml`、`lw_v0_o30.urdf`；
  `assemblies/l30_left_bench/l30_left_bench.xml`、`left.xml`、`top_camera.xml`、`l30_left_bench.urdf`；以及每个
  部件的 MJCF 和 URDF 的当前位置。wheel 中两个工作站的整站文件、网格与支撑件 MJCF 保留源码相对路径，位于
  `linker_lw_v0/` 下，另有 `hands/o6/sdk_channels.yaml`、`hands/o6/motor.yaml`、`hands/o30/sdk_channels.yaml`、
  `hands/o30/motor.yaml` 和 `arms/ar5_08/controller.yaml`。
- **名称：** 每个刚体、关节、站点（site）、相机、驱动（`<actuator>`）和耦合（`<equality>`）的名称，包括
  装配体中的名称（`left/hand_lh_index_mcp_pitch`）和各部件自身文件中的名称（`lh_index_mcp_pitch`）；关键帧
  `home` 及其姿态。
- **物理：** 装配体编译后的模型，即 CI 在每次修改时检查的 `tests/verified/<装配体>.json`：刚体、质量和惯量、
  关节及其限位、驱动及其增益、耦合、接触设置和排除、碰撞形状、求解器选项。灵巧手电机模型（O6 和 O30 均为
  `geared-shaft-v2`）及其常数、O6、O30 和 L30 的 SDK 通道映射，以及机械臂控制器的限值都保持不变（同样记录在该
  文件中）。
- **几何：** 装配体的可视网格保持其形状和位置（同样记录在该文件中）。

**1.x**（1.0.0 到 1.1.0）对 LW-v0 作出同样的承诺，从 1.1.0 起也包括 L30 左手台架和 L30 右手。2.0.0 只在一处
改变了 LW-v0 的物理参数，即 O6（电机模型 `geared-shaft-v2`，关节限位 `solimplimit` 0.95；见
[更新日志](../CHANGELOG.md#200)）。如需保留 1.x 的 O6，请固定一个 1.x 标签。

**例外：2.3.0** 以次版本改变了 LW-v0 和 LW-v0 配 O30 灵巧手的物理参数：两个工作站的求解器选项（`discrete`
积分器和 `impratio` 1000，部件自身的文件也一样），以及 O30 的驱动和接触（每个驱动的力矩上限为 1.15 × 力矩预算
+ 1 N·m，原为 12 倍预算；摩擦 1.5，原为 4）。路径、名称和几何形状与 2.0.0 相同。如需保留 2.0.0 的物理参数，
请固定 `v2.0.0`（见[更新日志](../CHANGELOG.md#230)）。从 2.3.0 到 3.0.0，上述承诺针对 2.3.0 的物理参数。

**3.0.0** 改变了 LW-v0 配 O30 灵巧手及 O30 自身文件的物理参数：O30 指尖加上橡胶垫，手的其余部分采用薄橡胶层的
接触模型（见[更新日志](../CHANGELOG.md#300)）。LW-v0 和 L30 与 2.3.0 相同。如需保留没有橡胶垫的 O30，请固定
`v2.3.0`。

**3.x 中可能变化的内容：**

- **次版本**（3.1.0）新增：新的机器人、部件和装配体，新文件，新名称。也可以修正颜色（可视网格的材质）。
- **修订版本**（3.0.1）修复上述承诺不涵盖的内容：文档、测试、工具、文件格式和注释，以及文件内部网格、材质、
  纹理和默认类（default class）的名称。
- **不在承诺范围内：** L6、L20 Lite、L25 灵巧手，我们尚未在仿真中验证它们（见[尚未验证](#尚未验证)）。
  任何 3.x 版本都可能修改它们；验证之后，它们各自加入承诺。另外，`tools/` 和 `tests/` 面向贡献者，也不在
  承诺范围内。

其他任何改变，例如修改已验证装配体的物理或几何、重命名关节，要么作为与它并列的新装配体（LW-v1，例如修复
上面的已知问题），要么作为 4.0.0。每项改变都会列在更新日志（CHANGELOG）中。

## 贡献者须知

编辑部件的 MJCF、`assembly.yaml` 和装配体的场景文件（`lw_v0.xml`、`l30_left_bench.xml`）；然后生成其余文件：

```
uv run --group test python tools/assemble.py
```

它会重写每个装配体的单元和 URDF，装配体用到的每个部件的 URDF，以及 L30 右手和 O30 的 URDF（尚未验证的灵巧手保留各自的 URDF）。L30 左右手的
MJCF 和网格本身由生成左手训练模型的脚本生成（右手用 `--side right`），因此只整体替换，不在这里编辑。O30 的 MJCF、`motor.yaml`、
`sdk_channels.yaml` 和网格同样由硬件团队的交付生成，并整体替换。
不要编辑生成的文件：每个生成的文件开头都有一条注释说明这一点；如果它们与工具生成的结果不同，CI 会失败。
`tests/test_assets.py` 检查：每个 MJCF 都能编译；每个 URDF 与其 MJCF 一致（关节、耦合、质量、惯量、初始
姿态下的连杆位姿、网格文件）；每个被引用的文件都存在，且每个网格都被使用；网格格式；SDK 通道和控制器文件；
生成的文件是最新的，且与 MuJoCo 自身的组合结果相同；以及每个已验证装配体的物理仍与验证时一致：

```
uv run --group test pytest
```

CI 在 MuJoCo 3.17.0 和 4.2.0 上运行测试，并构建、安装 `linker-lw-v0` 包。

**已验证的装配体是冻结的。** `tests/verified/<装配体>.json`（`lw_v0.json`、`l30_left_bench.json`）是装配体在初始姿态下、世界坐标系中编译后的物理
（刚体、关节、驱动、耦合、接触、碰撞形状、选项、可视几何）及其部件的控制器数据。改变它的部件修改会使测试失败。如果这一改变是有意的，
请重新生成该文件（`python tools/verified.py <装配体>`），并让这次修改成为一个新的主版本；或者新建一个装配体
（见[版本](#版本)）。

网格：每个连杆一个 `.obj`，即 `meshes/visual/<link>_vis.obj`，配一个 `.mtl`；每个部件或机器人一张
`<folder>_palette.png`。使用两种材质的连杆另有一个 `meshes/visual/<link>_<material>_vis.obj`（L30 左右手的底座和
手掌：`_grey`；O30：`_shell`、`_satin`、`_metal`，以及拇指波纹护套的 `_bellows`）。颜色是指向调色板的纹理坐标，因此 URDF 工具和 MuJoCo 显示相同的颜色。调色板以其所在
目录命名，这样把纹理收集到同一目录的工具（如 USD 转换器）不会让不同的调色板互相覆盖。碰撞网格为
`meshes/collision/<link>_col.obj`。不使用 STL、glTF 或其他格式。

## 许可证

Apache-2.0（[LICENSE](../LICENSE)）。相机网格来自制造商，同样是 Apache-2.0（[NOTICE](../NOTICE)）。
