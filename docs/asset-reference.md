# Robot model reference

[Overview](../README.md) · [简体中文](asset-reference.zh-CN.md)

## Which file to load

| You use | Load |
| --- | --- |
| MuJoCo | `assemblies/lw_v0/lw_v0.xml` (the whole station), `assemblies/lw_v0_o30/lw_v0_o30.xml` (the station with O30 hands) or `assemblies/l30_left_bench/l30_left_bench.xml`, or one unit: `left.xml`, `right.xml`, `top_camera.xml`. One part alone: its folder's `.xml`, e.g. `arms/ar5_08/ar5_08_left.xml`, `hands/<hand>/<hand>_<side>.xml` |
| ROS, Isaac Sim, PyBullet, Drake, viser and other URDF tools | `assemblies/lw_v0/lw_v0.urdf`, `assemblies/lw_v0_o30/lw_v0_o30.urdf` or `assemblies/l30_left_bench/l30_left_bench.urdf`, or a part's `.urdf`, e.g. `hands/<hand>/<hand>_<side>.urdf` |
| Python (`linker-sim-mujoco`, `linker-sim-isaac`) | The package `linker-lw-v0` from this repository at a tag, e.g. in `pyproject.toml`: `"linker-lw-v0 @ git+https://github.com/linker-bot/linker-sim-assets@v3.0.0"`; then `importlib.resources.files("linker_lw_v0") / "assemblies/lw_v0/lw_v0.xml"` |

The package `linker-lw-v0` holds LW-v0's files at the same paths as this repository, the O6's
meshes it uses, `hands/o6/sdk_channels.yaml` and `motor.yaml`, and `arms/ar5_08/controller.yaml`; and the
same for LW-v0 with O30 hands (`assemblies/lw_v0_o30/`, the O30's meshes, `sdk_channels.yaml` and `motor.yaml`,
the AR5_08 → O30 adapter's meshes). It contains no code. Everything else, the L30 left bench too:
clone the repository or download its ZIP.

`lw_v0.xml` places four units with MuJoCo's `<attach>`: `left.xml`, `right.xml` (each one
articulation: arm, flange, hand, camera bracket and wrist camera), `top_camera.xml` (the ZED 2i
on its column bracket) and the support. A simulator without `<attach>` can load the units and
place them at the poses in `lw_v0.xml` itself.

## Parts and assemblies

Each part is a robot of its own, with its MJCF, URDF and meshes, and loads alone: an arm, a
hand, a flange, a bracket, a camera, the support. A part's root body sits at its own origin;
where another part attaches it has an empty frame `mount_<child>`, so the parent decides where
the child sits. [MOUNTS.md](../MOUNTS.md) lists every mount, its axes and the parts that fit it.
Every fact is in one file: the O6 in LW-v0 is `hands/o6/o6_<side>.xml`, not a copy.

An assembly (`assemblies/lw_v0/`, `assemblies/l30_left_bench/`) is built from parts by two files edited by hand:
`assembly.yaml` lists each unit's parts, their name prefixes and the mount each goes on; `lw_v0.xml`
places the units and holds the solver options and the home keyframe. MJCF can't place a part
inside another attached part, so `tools/assemble.py` writes the units (`left.xml`, `right.xml`,
`top_camera.xml`) and `lw_v0.urdf`: it copies each part's XML into its mount frame, prefixes the
names, and with `parts_collide: false` keeps different parts of a unit from colliding. It holds no
physics; the units compile to exactly what MuJoCo's own composition (`MjSpec`) gives. The written
files are committed, so you can load them without running anything.

## Frames and units

- Metres, kilograms, seconds, radians. Every mesh is in its link's frame, in metres.
- LW-v0's world frame: origin between the two arm bases, on top of the column; x forward (towards
  the table and the wrist cameras' view), y to the left arm, z up. The table top is at z = -0.5 m,
  the floor at z = -1.267 m (the table's feet).
- Names: in `lw_v0.xml` every name has its unit and part as prefix (`left/` + `arm_`, `flange_`,
  `hand_`, `bracket_`, `camera_`; `top_camera/` + `sensor_`; `support/`), e.g.
  `left/arm_AR5_5_08L_W4C4A6_joint_1`, `left/hand_lh_index_mcp_pitch`. `lw_v0.urdf` uses the same
  names. A part's own files use its own names (`lh_index_mcp_pitch`).
- The L30 left bench uses LW-v0's world frame (the same support in the same place), and the same
  prefixes: `left/hand_` (the hand), `top_camera/sensor_`, `support/`.

## LW-v0

| | |
| --- | --- |
| Joints | Per side: 7 arm joints, 6 driven hand joints, 5 hand joints coupled to them; 36 in total |
| Drives | Position drives on the 7 arm joints and 6 hand joints per side (`<actuator>`) |
| Home pose | Keyframe `home` in `lw_v0.xml` |
| Physics | 480 Hz (`timestep` 1/480 s), discrete-time integrator (`discrete`), Newton solver, elliptic friction cone, `impratio` 1000; in `<option>` of `lw_v0.xml` |

Cameras (`<camera>` in the camera parts; the camera looks along its optical body's +z, image x right,
y down, as in OpenCV):

| Camera | Model | Resolution | fx, fy (px) | Rate on the real robot |
| --- | --- | --- | --- | --- |
| `left/camera_rgb_optical`, `right/…` | Gemini 335L colour | 1280 × 800 | 596.81, 593.02 | 60 Hz |
| `left/camera_depth_optical`, `right/…` | Gemini 335L depth | 1280 × 800 | 640.00, 627.87 | 30 Hz |
| `top_camera/sensor_left_optical` | ZED 2i left, 2.1 mm lens | 1280 × 720 | 448.13, 514.13 | 60 Hz |

The principal point is the image centre. The rates are not in the files.

### What the MJCF carries that URDF can't

URDF has no place for these, so they are only in the MJCF:

- drives and their gains (`<position kp kv>`), armature
- gravity compensation: every robot body is gravity-compensated (`gravcomp="1"`), except the O30's
  rubber pads
- contact settings: friction, `condim`, `solref`, `solimp`, `margin`, `gap`; which body pairs
  don't collide (`<contact><exclude>`): within an arm unit, only different fingers collide
- the stiffness of the hand's couplings (`<equality>`); URDF's `mimic` has only the ratio
- the O30's rubber pads' springs: URDF has no springs, so each pad is four fixed links at rest
  (`<link>_pad_x`, `_pad_y`, `_pad_spin`, `_pad`), with its mass and its contact spheres
- solver options, the home keyframe and the camera intrinsics

`lw_v0.urdf` carries the rest: links with masses and inertias, visual and collision meshes,
joints with limits, couplings as `mimic`, damping and friction. In it:
- `effort` is the MJCF's force limit (arm J1–J4 120 N·m, J5–J7 100 N·m; hand thumb yaw 10, the
  other drives 60); a coupled hand joint has no drive, so its effort is 0
- `velocity` is not simulated by the MJCF. The arm's values are the robot controller's motion
  limits (J1–J7: 0.39, 0.32, 0.39, 0.39, 0.49, 0.49, 0.49 rad/s); a hand drive's is 1 rad/s, a
  coupled joint's that times its ratio

### Measured and modelled

- Masses, inertias and kinematics: from the manufacturers' URDF and CAD.
- Drives, torque limits and contact settings: modelled. LW-v0’s grasp policies use these values during training and inference.
- Collision shapes: convex hulls, the shapes the grasping policies were trained with; not the
  visual meshes.
- Colours: matched to product photos by the hardware team, not to manufacturers' colour codes.
  The table's work surface is an anti-static mat's green (`#2E7D5B`), chosen by us, not measured.
- Camera bodies: the makers' own meshes (see NOTICE).

## L30 left bench

The L30 left hand on LW-v0's support, without the arms: it lies palm up on the centre of the
table, its fingers towards the arm-base column and the top camera. The hand is the model an
in-hand rotation policy (a 4 cm cylinder turned about the vertical) was trained with, in Isaac
Lab on MuJoCo-Warp and in MuJoCo; the same physics were deployed on the real hand. The geometry
is the corrected L30 left, confirmed by the hardware team.

| | |
| --- | --- |
| Joints | 21: the wrist pitch, 16 driven finger joints (thumb 4, each other finger 3), and each finger's DIP joint coupled 1:1 to its PIP |
| Drives | Position drives (`<actuator>`) on the 16 finger joints, kp 1 N·m/rad, kv 0.1 N·m·s/rad, no force limit; and on the wrist pitch, kp 1000, kv 20, which holds the wrist at its target. The finger drives come first, in the policy's action order |
| Placement | The hand base (`left/hand_lh_hand_base_link`, site `wrist_mount`) at (0.5395, 0.0047, -0.4648); palm up (the base's +x along the world's +z), fingers along -x, the orientation it was trained in. The back of the base link lies on the table top (z = -0.4998) and the hand's footprint (x 0.146 to 0.539) is centred on the table. Base link and table are both fixed and never collide; the moving links stay at least 12 mm above the table |
| Home pose | Keyframe `home` in `l30_left_bench.xml`: every joint at 0, the hand open |
| Physics | 240 Hz (`timestep` 1/240 s), Euler, Newton solver (100 iterations, 50 line-search iterations), pyramidal friction cone, impratio 1, multi-CCD off; in `<option>` of `l30_left_bench.xml` and of `hands/l30/l30_left.xml` |
| Camera | `top_camera/sensor_left_optical`, as in LW-v0 |

Unlike LW-v0's hands, the L30's bodies are not gravity-compensated. Its joints have armature
5e-4, damping 0.01 and friction loss 0.01 (the wrist: armature 0.1). Collision shapes are the
convex hulls of the links' meshes (`meshes/collision/`), with friction 0.5. The fingertips
(`lh_<finger>_elastomer`) have their own contact settings: friction 2.0 / 0.1 / 0.02, solref
0.02 1, solimp 0.95 0.99 0.001. The L30's controller is not modelled: the drives are the ones the
policy was trained with. `l30_left.urdf` has effort and velocity 0, because no limit is stated.

## LW-v0 with O30 hands

`assemblies/lw_v0_o30/`: LW-v0 with the LinkerHand O30 in place of the O6 on both arms. The arms,
cameras, support, scene layout, solver options and names are LW-v0's (`left/hand_lh_<joint>`, …); the
O30 sits on `flanges/ar5_08_o30` where LW-v0's O6 sits on its flange (0.0205 m beyond the arm's tool point,
turned π about z), so its palm faces the same way. That adapter is modelled, not the hardware's: a 63 mm
disc from the tool point to the O30's mounting face ([MOUNTS.md](../MOUNTS.md)).

| | |
| --- | --- |
| Joints | Per side: 7 arm joints, 20 hand joints (all driven) and 20 pad springs (4 per fingertip pad); 94 in total |
| Drives | Position drives on the 7 arm joints and the 20 hand joints per side, in joint order |
| Home pose | Keyframe `home` in `lw_v0_o30.xml`: LW-v0's arm poses, every hand joint at 0 (or its lower limit where that is just above 0), the pads at rest |
| Physics | LW-v0's: 480 Hz, `discrete`, Newton solver, elliptic friction cone, `impratio` 1000 |
| Cameras | LW-v0's |

The O30's drives are modelled (see [Hands](#hands) and [Hand motor](#hand-motor-handshandmotoryaml)):
each joint's torque budget is the manual's fingertip force (fingers 30 N, thumb 24 N) at the joint's lever,
its speed limit the hardware team's URDF velocity, and its transmission scaled to its budget.

Verified with a grasp policy trained on it in Isaac Lab, with the same recipe as the O6's: with objects
at one spot on the table (x 0.429, y 0.321 m, ± 15 mm), the policy grasps 96.42 % of 3,200 training objects and
83.01 % of 93 YCB objects (the release bar: 93.3 % and 77.7 %); over the whole placement region,
94.46 % and 82.74 %. These are 3.0.0's numbers, from 2.3.0's policy fine-tuned for 300 updates
with the pads (2.3.0: 95.65 % and 82.31 %, region 93.75 % and 80.38 %; 2.0.0: 96.84 % and 80.27 %,
region 95.32 % and 80.81 %). Frozen in `tests/verified/lw_v0_o30.json`.

## Robot controllers

The real arm and hand have controllers between a command and the joints. Their behaviour is
not in the URDF or MJCF, which only describe the mechanism and its position drives. The
constants are data files; `linker-sim-mujoco` and `linker-sim-isaac` implement both models. **A simulator that
loads only the MJCF has the drives without these controllers:** the fingers reach their
targets as fast as their 60 N·m drives allow, much faster and harder than the real hand.

### Hand motor (`hands/<hand>/motor.yaml`)

The O6 and the O30 run `geared-shaft-v2`. `geared-shaft-v1` is the model of the O6 up to 1.1.0;
a `motor.yaml` that names it keeps that behaviour.

Each driven joint of a hand is moved by a motor shaft through a self-locking gear. The shaft is the
joint drive's target. The MJCF `<position>` drive (stiffness `Kp`, damping `kv`, force limit the joint's
`actuatorfrcrange`) pulls the joint toward it, and any coupled joints follow through `<equality>`. The
motor's constants are in `motor.yaml`; `motor.yaml`'s `model` names the algorithm the simulator must run.

#### motor.yaml

| key | type | meaning |
|---|---|---|
| `schema_version` | int | `1` for both models |
| `model` | string | `geared-shaft-v1` or `geared-shaft-v2` |
| `shafts` | list of joint names | the driven joints, in the order of every list below. `{S}` stands for the side: `l` (left hand) or `r` (right hand). |
| `motor_stiffness` | scalar | N·m/rad: motor torque per radian of shaft error |
| `advancing_cap` | list, one per shaft | N·m: the torque budget for moving the shaft |
| `output_damping` | list | N·m·s/rad: damping between shaft and joint |
| `viscosity` | list | N·m·s/rad: viscous loss of motor and gear |
| `speed_limit` | v1: scalar. v2: scalar or list | rad/s: maximum shaft speed |
| `shaft_inertia` | v2 only, optional; scalar or list | kg·m²: the shaft's spin-up inertia. Absent or 0: no spin-up limit |

**Derived constants**, per shaft `i` driving joint `j`:
- `Kp`, `kv` are the drive's gains. `cap` is the joint's `actuatorfrcrange` upper bound.
- `passive` is the passive damping the shaft sees:

```
passive_i = damping(j) + kv_i - output_damping_i + Σ_c damping(c) * r_c²
```

Here `damping` is the MJCF joint damping. The sum runs over the joints `c` coupled to `j` by a linear
joint equality `q_c = r_c * q_j` (polycoef `0 r_c 0 0 0`). For example, O6 thumb flexion:
4 + 40 − 40 + 0.4 × 1.86² = 5.38384.

**Domains.** Every model requires:
- `Kp > 0` and `cap > 1` N·m (the torque guard's margin);
- `motor_stiffness, advancing_cap, output_damping, viscosity, speed_limit ≥ 0`;
- `viscosity + passive ≥ 0`.

v2 also requires `shaft_inertia ≥ 0`.

#### Commands (both models)

Once per command (period `dt_c`, 1/60 s in our products), each shaft gets its target `t`: the command
clamped into the joint range. A non-finite command keeps the shaft's previous target. Throughout,
`sign(0) = 0`.

#### Torque guard (both models)

Before each physics step, the drive's position target is kept within the drive's force limit, less 1 N·m:

```
torque = Kp * (target - q) - kv * q̇
if |torque| > cap - 1:
    target = q + (kv * q̇ + clamp(torque, ±(cap - 1))) / Kp
```

`q` and `q̇` are the joint's measured position and velocity at that step. A drive is then never asked for
more than it can give. Without this, a drive held at its limit loses its implicit damping on MuJoCo 4 and
oscillates, and a stalled finger may no longer open.

#### geared-shaft-v1

Once per command, for each shaft `s` with target `t`, measured joint position `q` and its value at the
previous command `q0`:

```
v      = (q - q0) / dt_c                                          joint speed
tau    = clamp(motor_stiffness * (t - s), ±advancing_cap)          motor torque
load   = (tau - Kp * (s - (q + dt_c*v)) + output_damping * v)
         / (Kp + (output_damping + viscosity) / dt_c)               step the torque can make against the finger
free   = min(dt_c * speed_limit, dt_c * |tau| / (viscosity + passive))   step of the unloaded motor
step   = sign(tau) * min(max(sign(tau) * load, 0), |t - s|, free)    never backwards, never past t
s      = s + step
```

Between commands, the drive's target moves linearly from the old shaft position to the new one. It also
carries the velocity feed-forward `output_damping / Kp × step / dt_c`, and ends on `s + output_damping/Kp × step/dt_c`.
At reset, `s` is the measured joint position, clamped into the range.

#### geared-shaft-v2

**State per shaft:** the shaft position `s`, its speed `w`, and the target `t`.

**Reset** (also per environment): `s = clamp(q, joint range)`, `w = 0`, `t = s`.

**Per physics step** (period `dt`, 1/480 s in our products), before the torque guard. `q` and `q̇` are the
driven joint's measured position and velocity at the start of the step:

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

**Properties.**
- **Self-locking.** The shaft never moves away from its target, whatever the load. A shaft whose
  transmission already carries the full motor torque (`spring ≥ T`) does not advance.
- **Free motion.** Unloaded, the shaft runs at `min(speed_limit, advancing_cap / (viscosity + passive))`,
  the same speed as in v1.
- **Joint speed.** A joint that runs ahead of the shaft, for example coasting or pulled by an external
  load, never pulls the shaft faster than its own speed.

**`shaft_inertia` limits spin-up only.**
- The shaft speeds up at most by its net torque (motor torque less the transmission's load, without
  viscous drag) over this inertia.
- It slows down without limit, because a self-locking worm stops under load. The rotor's kinetic energy
  is not carried into a stop.
- The step itself already acts like a spin-up inertia of about `(viscosity + output_damping + Kp*dt) * dt`.
  - It is proportional to the physics step.
  - It is 0.002–0.01 kg·m² on the O30 and 0.09–0.14 kg·m² on the O6.
  - A `shaft_inertia` below it has little effect.
  - On a low-damping transmission, a real small-motor inertia (0.001–0.03 kg·m²) may be too small to keep
    the joint from overshooting its speed when the shaft starts.
- **How to set it.** Use the rotor inertia × gear ratio² if it is known and above the step's own value.
  Otherwise use `advancing_cap × 0.03 s / speed_limit`, so the unloaded shaft reaches the speed limit in
  about 30 ms under its full budget.

**Precision.** The state (`s`, `w`, `t`) is float64. The inputs `q`, `q̇` and the commands are used as the
engine and action layer hold them: float32 in our products. The drive target is written in the engine's
precision (float32).

### AR5_08 arm controller (`arms/ar5_08/controller.yaml`)

The xCore controller moves the joints along time-optimal, jerk-limited trajectories within
each joint's `max_velocity`, `max_acceleration` and `max_jerk`; all joints of a move arrive
together. It keeps (J6, J7) inside the convex `wrist_region` octagon, whose bounding box is
the J6/J7 ranges in the URDF/MJCF. The drives' torque caps (120 N·m J1–J4, 100 N·m J5–J7)
are in the MJCF.

## Hands

Each hand folder has `<hand>_left.urdf`, `<hand>_left.xml`, the same for the right hand,
`sdk_channels.yaml` and `meshes/`; a hand with a motor model also has `motor.yaml`.

- **O6**: the hand of LW-v0, standalone: the same drives, contact settings, collision hulls,
  couplings and solver options as in LW-v0; motor model `geared-shaft-v2`.
- **O30** (V3.4): the hand of [LW-v0 with O30 hands](#lw-v0-with-o30-hands), standalone, with its solver
  options. 20 driven joints, each by a motor through a self-locking gear (`motor.yaml`,
  `geared-shaft-v2`), and the rubber pads' 20 spring joints (below). Bodies, inertials, joints and
  their ranges are the hardware team's delivery as delivered (`calibrated.urdf`, V3.4), except that the
  fingertip links give the pads their mass (below); the right is the left mirrored, (x, y, z) → (x, −y, z), and equals
  the delivered right (`tests/test_assets.py` checks both hands move alike). Its drives are modelled:
  - torque budget (`advancing_cap`): the manual's fingertip force (fingers 30 N, thumb 24 N) at each
    joint's lever to its fingertip pad, finger straight: finger MCP 2.8, PIP 1.6, DIP 0.45 N·m; thumb
    CMC and MCP 1.8, IP 0.7 N·m; the side-swing joints take their finger's MCP value;
  - speed limit: the delivery's URDF velocity of each joint (0.5–0.6 rad/s side-swings, 1.05–3.0 rad/s
    the others);
  - the transmission per joint: `kp` = 12 × the budget / 0.048 rad (the O6's finger ratio and
    compliance), `kv` = `output_damping` = 0.7 × the critical damping of the joint's inertia; the
    drive's force limit, what a self-locked joint holds, is 1.15 × the budget + 1 N·m (2.0.0: 12 × the
    budget), so with the 1 N·m torque guard a stalled joint holds at most 1.15 × its budget; viscosity and joint damping together `budget / (1.25 × speed limit)`,
    so the unloaded finger reaches its speed limit; `shaft_inertia` by the fallback rule;
  - the driven joints: armature 0.001, limits `solimplimit` 0.95; the collision class: `solref` and
    `solimp` as the O6's in LW-v0, friction 1.5 (the O6: 4), changed by the pads as below;
  - rubber pads (3.0.0): on each fingertip a pad on four spring joints, `<link>_pad_sx` and `_sy`
    (along its surface), `_tw` (a twist about its normal) and `_n` (into the fingertip), with rows of
    contact spheres on its last body (`<link>_pad`) that touch first and stiffen as more of them touch.
    The springs, dampers and contact stiffness are fitted to a finite-element model of the pad:
    modulus 1.14 MPa, density 1,080 kg/m³, 3.41 mm thick on the fingers and 1.03 mm on the thumb.
    The pad's mass comes off its fingertip link, so the link and pad together weigh and balance as
    before. The fingertip's collision hulls are recessed under the pad and keep sliding friction only
    (`condim` 3). The palm and the four fingers' proximal and middle segments take a thin rubber
    layer's contact stiffness (direct `solref`; layers 1.5 and 1.2 mm); every hand mesh but the
    fingertips' has torsional and rolling friction (`condim` 6), the pad spheres torsional friction
    (`condim` 4). Hand meshes have priority 1 and pad spheres 2, so in a contact with an object the
    hand's contact settings apply, not the object's. Sliding friction stays 1.5 everywhere on the hand.
    Each pad's joints are passive and not gravity-compensated, and its spheres are in geom group 4.

  Coloured after the product renders: matte white and light grey shells, satin and polished metal at the
  knuckles, joints and wrist ring, the blue light on the back. 61 convex collision pieces per hand, at most
  128 vertices each, and the pads' 88 contact spheres. A finger's side-swing alone meets its neighbour after a few degrees (so does the
  CAD); the fingers spread their full range together. The SDK channel map (`sdk_channels.yaml`)
  follows the SDK's O30 profile (`linkerbot-hand` 1.0.1), which says what each channel's 0 and 100
  mean, checked against the model's kinematics on both hands: thumb rotation (toward the index finger)
  is `cmc_roll`, thumb roll (from parallel to perpendicular to the palm) is `cmc_yaw`; these two and the
  four side-swings run the other way from the rest, SDK 100 at the joint's upper limit
  ([SDK channels](#sdk-channels)). Confirmed on a right O30 V3.4: each of those six channels, stepped
  alone from 30 to 70 through the SDK, moved as its label says. The left is the right mirrored and uses
  the same map.
- **L30 left**: the hand of the [L30 left bench](#l30-left-bench), standalone, with the same
  physics and solver options. Coloured after the hardware team's materials, lightened so the
  hand's shape shows in the viewers: what is black on the hand is a matte dark grey
  (`l30_dark`), what is silver (the forearm panel, the palm's rim, the back of the hand) a
  glossy metallic grey (`l30_grey`).
- **L30 right**: the L30 left mirrored, (x, y, z) → (x, −y, z), the way the hardware team made the
  corrected left from the right. Its geometry is v0.4.0's right, unchanged (the left is its
  mirror); its drives, joint and contact physics, collision hulls, colours and solver options are
  the left's, mirrored. `tests/test_assets.py` checks that it is the left mirrored, and that both
  hands take the same joint angles under the same commands. It has no assembly of its own.
- **L6, L20 Lite, L25**: carried over from v0.4.0 unchanged in content. They collide with
  convex hulls of their visual meshes. They are uncoloured (one neutral grey) until we have their
  real colours, as we do for the O6.

### SDK channels

The hand SDK sends and receives one value per driven joint, 0 to 100, in its own order.
`sdk_channels.yaml` lists which joint each channel drives (`{S}` is `l` or `r`):

- `channels`: the SDK's order; `reserved` marks a slot that drives nothing
- `legacy_channels` (L6): the order of early devices
- `slots` (L25): the full 20-slot SDK layout, with 4 reserved slots
- `convention: linear-fit-v0`: SDK 100 is the joint's lower limit and 0 its upper limit:

  ```
  angle = lower + (100 - value) / 100 * (upper - lower)
  value = 100 - 100 * (angle - lower) / (upper - lower)
  ```

  with `lower` and `upper` the joint's limits in the URDF, or `clip_overrides` where listed. A
  `clip_overrides` pair is the angle at SDK 100, then the angle at SDK 0; listed upper limit first, it
  reverses the channel: SDK 100 is then the joint's upper limit and 0 its lower (the O30's two
  thumb-base channels and four side-swings). Such a pair is not ordered, so clamp the SDK value to
  0-100 before converting, not an angle to the pair (or use the pair's minimum and maximum).

### Not yet verified

L6, L20 Lite and L25 compile in MuJoCo and their URDF and MJCF agree (the test
below), but we have not simulated them. Known differences in their data, to be fixed with the
hardware team:

- Left and right disagree: L25's URDF effort/velocity (100/1 left, 1/100 right); L20 Lite's link
  masses (up to 2.3×), two effort limits and the ring/pinky coupling (1.30 left, 1.34 right).
- The URDF's joint damping and friction differ from the MJCF's (MJCF: damping 4–5, friction loss
  0.5).
- Their MJCF drives have no force limits.

## Known issues of LW-v0

LW-v0 keeps the geometry both products were verified with. These are deferred to a later
workstation (LW-v1), because fixing them changes the physics or the camera views:

- The wrist cameras sit 16.4 mm higher on their brackets than in the brackets' CAD.
- The top camera's optical frames lie 22.7 mm in front of where the ZED 2i's own description
  puts them, along the optical axis.

## Versions

Each release is a git tag `v<major>.<minor>.<patch>`; the package `linker-lw-v0` has the same
version. Pin a tag (or its commit) and you get exactly those files.

**What 3.x keeps** (from 3.0.0 on, until 4.0.0), for the verified assemblies, each frozen in
`tests/verified/<assembly>.json`, and the parts they are built from:

- LW-v0 (`assemblies/lw_v0/`);
- LW-v0 with O30 hands (`assemblies/lw_v0_o30/`) and its parts: the O30 left and right and the
  AR5_08 → O30 adapter (`flanges/ar5_08_o30`);
- the L30 left bench (`assemblies/l30_left_bench/`) and its parts (the L30 left, the support, the
  ZED 2i and its bracket);
- the L30 right, which the tests keep the left mirrored.

What is kept:

- **Paths:** `assemblies/lw_v0/lw_v0.xml`, `left.xml`, `right.xml`, `top_camera.xml`,
  `lw_v0.urdf`; `assemblies/lw_v0_o30/lw_v0_o30.xml`, `left.xml`, `right.xml`, `top_camera.xml`,
  `lw_v0_o30.urdf`; `assemblies/l30_left_bench/l30_left_bench.xml`, `left.xml`, `top_camera.xml`,
  `l30_left_bench.urdf`; and each part's MJCF and URDF where they are today. The wheel preserves the
  repository paths of both stations' assembled files, meshes and support MJCF under `linker_lw_v0/`,
  alongside `hands/o6/sdk_channels.yaml`, `hands/o6/motor.yaml`, `hands/o30/sdk_channels.yaml`,
  `hands/o30/motor.yaml` and `arms/ar5_08/controller.yaml`.
- **Names:** every body, joint, site, camera, drive (`<actuator>`) and coupling (`<equality>`)
  name, in the assembly (`left/hand_lh_index_mcp_pitch`) and in each part's own files
  (`lh_index_mcp_pitch`); the keyframe `home` and its pose.
- **Physics:** the assembly's compiled model, frozen in `tests/verified/<assembly>.json`, which
  CI checks on every change: bodies, masses and inertias, joints and their limits, drives and their gains,
  couplings, contact settings and exclusions, collision shapes, solver options. The hand motor model
  (`geared-shaft-v2` for the O6 and the O30) and its constants, the SDK channel maps of the O6, the
  O30 and the L30, and the arm controller's limits stay as they are (also in that file).
- **Geometry:** the assembly's visual meshes keep their shape and place (also in that file).

**1.x** (1.0.0 to 1.1.0) kept the same for LW-v0, and from 1.1.0 on for the L30 left bench and
the L30 right. 2.0.0 changed LW-v0's physics in one place, the O6 (the motor model
`geared-shaft-v2` and joint limits `solimplimit` 0.95; see the [changelog](../CHANGELOG.md#200)). Pin
a 1.x tag to keep 1.x's O6.

**The exception: 2.3.0** changed the physics of LW-v0 and LW-v0 with O30 hands in a minor version:
both stations' solver options (the `discrete` integrator and `impratio` 1000, also in the parts' own
files) and the O30's drives and contacts (each drive's force limit 1.15 × its torque budget + 1 N·m,
was 12 × the budget; friction 1.5, was 4). Paths, names and geometry are 2.0.0's. Pin `v2.0.0` to keep
2.0.0's physics ([changelog](../CHANGELOG.md#230)). From 2.3.0 to 3.0.0 the promise held for 2.3.0's physics.

**3.0.0** changed the physics of LW-v0 with O30 hands and the O30's own files: rubber pads on the
O30's fingertips and a thin rubber layer's contact law on the rest of the hand ([changelog](../CHANGELOG.md#300)).
LW-v0 and the L30 are 2.3.0's. Pin `v2.3.0` to keep the O30 without pads.

**What may change in 3.x:**

- A **minor** version (3.1.0) adds: new robots, parts and assemblies, new files, new names. It
  may correct a colour (a material of a visual mesh).
- A **patch** version (3.0.1) fixes what the promise doesn't cover: documentation, tests, tools,
  file formatting and comments, and the names of meshes, materials, textures and default classes
  inside a file.
- **Not covered:** the L6, L20 Lite and L25 hands, which we haven't verified in simulation
  ([Not yet verified](#not-yet-verified)). Any 3.x version may change them; once verified, each
  joins the promise. Also `tools/` and `tests/`, which are for contributors.

Anything else, such as a change to a verified assembly's physics or geometry or a renamed joint,
is either a new assembly next to it (LW-v1, for example with the issues above fixed), or 4.0.0. The changelog
lists every change.

## For contributors

Edit the parts' MJCF, `assembly.yaml` and the assembly's scene (`lw_v0.xml`,
`l30_left_bench.xml`); then write the rest:

```
uv run --group test python tools/assemble.py
```

It rewrites each assembly's units and URDF, the URDF of every part an assembly uses, and the
L30 right's and the O30's (the unverified hands keep their own URDFs). The L30 hands' MJCF and meshes are
themselves generated, by the script that built the model the left's policy was trained with (the
right with `--side right`), so they are replaced as a whole, not edited here. The O30's MJCF, `motor.yaml`,
`sdk_channels.yaml` and meshes are generated too, from the hardware team's delivery, and replaced as a
whole. Don't edit written files: each starts with a comment
saying so, and CI fails if they differ from what the tool writes. `tests/test_assets.py` checks
that every MJCF compiles and that each URDF matches its MJCF (joints, couplings, masses, inertias,
link poses at the home pose, mesh files), that every referenced file exists and every mesh is
used, the mesh format, the SDK channel and controller files, that the written files are current
and equal MuJoCo's own composition, and that each verified assembly's physics is still what was
verified:

```
uv run --group test pytest
```

CI runs it on MuJoCo 3.17.0 and 4.2.0, with the package `linker-lw-v0` built and installed.

**Verified assemblies are frozen.** `tests/verified/<assembly>.json` (`lw_v0.json`,
`l30_left_bench.json`) is the assembly's compiled physics at the home pose, in the world frame (bodies, joints, drives, couplings, contacts, collision shapes,
options, visual geometry) and its parts' controller data. A part change that alters it fails the test. If the change is meant, write the file
again (`python tools/verified.py <assembly>`) in a change that is a new major version, or make a new
assembly ([Versions](#versions)).

Meshes: one `.obj` per link, `meshes/visual/<link>_vis.obj`, with an `.mtl` and one
`<folder>_palette.png` per part or robot. A link in two materials has a second one,
`meshes/visual/<link>_<material>_vis.obj` (the L30 hands' bases and palms: `_grey`; the O30: `_shell`, `_satin`,
`_metal`, and `_bellows` for the thumb's bellows). Colours are texture coordinates into the palette, so URDF tools and
MuJoCo show the same colours. The palette is named after its folder so that tools which gather
textures into one folder (USD converters) keep the palettes apart. Collision meshes are
`meshes/collision/<link>_col.obj`. No STL, glTF or other formats.

## Licence

Apache-2.0 ([LICENSE](../LICENSE)). The camera meshes are the makers', also Apache-2.0
([NOTICE](../NOTICE)).
