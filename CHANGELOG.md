# Changelog

The version is the git tag; the `linker-lw-v0` package carries the same version.

## 3.0.0

**The O30 gets rubber fingertip pads, which changes the physics of LW-v0 with O30 hands and of the
O30's own files (the 2.x promise). LW-v0 and the L30 are 2.3.0's. Pin `v2.3.0` to keep the O30
without pads.**

- **Rubber pads** on each O30 fingertip (`hands/o30`, the O30 units): a pad on four spring joints,
  `<link>_pad_sx` and `_sy` (slides along its surface), `_tw` (a twist about its normal) and `_n` (a
  slide into the fingertip), whose last body (`<link>_pad`) carries rows of contact spheres that touch
  first and stiffen as more of them touch. The springs, dampers and contact stiffness are fitted to a
  finite-element model of the pad (modulus 1.14 MPa, density 1,080 kg/m³, 3.41 mm thick on the fingers
  and 1.03 mm on the thumb). On loads of 1 to 20 N left out of the fit, the median error is 13 % in
  travel, 23 % in normal stiffness, 19 and 22 % in shear and 26 % in twist stiffness. The pad uses only
  what reaches Isaac Lab intact (spheres, linear springs, one joint per body, no tendons), checked
  through the USD conversion into the GPU solver.
- **Mass and shape.** The pad's mass comes off its fingertip link, so link and pad together weigh and
  balance as before. The fingertip's collision hulls are recessed under the pad (the same files,
  reshaped) and keep sliding friction only (`condim` 3), so an object meets the pad first.
- **The rest of the hand** gets a thin rubber layer's contact law: the palm and the four fingers'
  proximal and middle segments a direct contact stiffness (`solref`) from the layer's modulus and
  thickness (1.5 and 1.2 mm); every hand mesh but the fingertips' torsional and rolling friction
  (`condim` 6), the pad spheres torsional friction (`condim` 4). Hand meshes have priority 1 and the
  pad spheres 2, so in a contact with an object the hand's contact settings apply, not the object's
  (in 2.3.0 the two geoms' settings were mixed). Sliding friction stays 1.5.
- **The URDF has no springs**, so each pad is four fixed links at rest there, with its mass and
  contact spheres: the O30's URDF still has 20 moving joints per hand. `tools/urdf.py` writes a spring joint
  (stiffness, no actuator) as fixed and a sphere as a sphere.
- **The `home` keyframe** of LW-v0 with O30 hands lists the pad joints, at rest (0).
- **Cost.** In a CPU grasp rig, 1.2 to 1.7 times the time per step; Isaac Lab training on the GPU, about 1.3 times the time per training update (70 s against 55 s on 8 GPUs).

In a grasp rig on the station (6 grasps: pinch of a cube, a card and a box, a tripod sphere, power
grasps of a cylinder and a can; lift, 3 s hold, 3 Hz shake), every grasp holds with and without pads.
With pads the pinched card turns less in the hold (351 → 125 °/s RMS) and drifts less (1.47 → 0.35 mm).
The pads' compression shows as contact penetration, by design: 0.4 to 1.3 mm deeper than without
in the hold.

**Frozen physics.** `tests/verified/lw_v0_o30.json` changes in the pads' 40 joints and bodies (both
hands), their spheres and exclusions, the fingertip links' mass, centre of mass and inertia and their
recessed hulls, every hand collision geom's contact settings, and the keyframe. `lw_v0.json` and
`l30_left_bench.json` are unchanged. The tests take a spring joint as fixed in the URDF and mirror a
slide's axis as a direction (a hinge's as a rotation).

**If you use 2.3.0:**

- a simulator that loads the O30: each hand has 20 more joints (4 per pad), passive springs without
  actuators. They sit in the tree after each fingertip's joint, so they interleave with the driven
  joints in `qpos` (94 entries for the station, was 54): select the driven joints by name
  (`motor.yaml` `shafts`), never by position or as all of the hand's joints;
- a converter must carry what the pads use: joint stiffness, damping, limit `margin` and direct-form
  `solreflimit`; the spheres' and the palm's and segments' direct-form `solref`; `priority` and
  `condim` per geom; the pad bodies' missing gravity compensation. The pad spheres are in geom group 4,
  with no class: a simulator that picks collision shapes by group 3 or by class misses them. Convert
  cached files (USD) again;
- a padded hand makes more contacts: one hand around a cylinder about 66 contacts and 288 constraint
  rows, against 28 and 113. That is within the stations' 256 contacts and 512 rows per environment
  for one hand; two padded hands gripping at once can exceed 512 rows, so raise `njmax` for
  two-handed tasks;
- a policy trained on 2.3.0's O30: evaluate it again. 2.3.0's grasp policy, unchanged, still passes the
  release bar at the spot with the pads (94.44 % and 82.26 %). Fine-tuned with the pads for 300 updates, it
  passes the release bar: at the spot 96.42 % of training objects and
  83.01 % of YCB objects (bars 93.3 % and 77.7 %), over the whole placement region 94.46 % and
  82.74 %.

## 2.3.0

**LW-v0 and LW-v0 with O30 hands get new solver options, and the O30 a lower holding force and
friction: held objects stay put when the arm moves, and the O30 grips with its budgets' forces.
This changes the physics of both verified stations in a minor version, the one exception to the 2.x
promise ([version contract](docs/asset-reference.md#versions)). Pin `v2.0.0` to keep 2.0.0's physics.
Paths, names and geometry are 2.0.0's.**

- **Integrator `discrete`** (was `implicitfast`), in `lw_v0.xml`, `lw_v0_o30.xml` and the arm's,
  O6's and O30's own files. Under `implicitfast` the contact solver planned friction for a hand
  acceleration the integrator did not deliver, so a held object slid whenever the arm accelerated: in
  a 3 Hz shake of the O30 station, 75 to 204 mm/s, and 6 of 10 fingertip grasps dropped the object.
  Under `discrete`, 0.1 mm/s and all 10 held. Halving the time step twice moves `implicitfast`
  toward `discrete`'s result, not the other way. Cost: none measurable on one CPU thread, 0 to 6 %
  of throughput on the GPU.
- **`impratio` 1000** (was 10), in the same files: friction stays stiff relative to the normal force,
  so a pinched object hardly turns about the pinch axis in a still hold (2.2° in 3 s with 2.0.0's
  settings, 0.2° or less now).
- **O30 drive force limits** (`actuatorfrcrange`, what a self-locked joint holds): 1.15 × the joint's
  torque budget + 1 N·m (was 12 × the budget). With the 1 N·m torque guard, a stalled joint holds at
  most 1.15 × its budget. Before, a finger that stalled on an object wound up and held many times its
  budget. With the integrator change, a fingertip pinch now pushes about 35 N per fingertip (was 56 to
  63 N) and a power grasp of a 60 mm cylinder about 83 N (was about 430 N). `kp` and every other drive
  value are 2.0.0's; `motor.yaml` changes in comments only; the URDF's `effort` follows the limit.
- **O30 hand friction 1.5** (was 4).
- **MuJoCo 4.2.** MuJoCo 4.1 removed the geom attribute `solmix` (4.2 reads it, ignores it and will
  drop it). Every geom wrote `solmix="1"`, MuJoCo's default, so the files no longer write it: on
  MuJoCo 3.17 and 4.0 they compile to the same model as before, and on 4.1 and later the default
  options (`solmix` average, `fricmix` max) mix contacts as the equal weights did. The frozen physics
  records the mixing rule as these two options instead of each collision geom's `solmix`. CI tests on
  MuJoCo 3.17.0, the oldest these files support, and 4.2.0 (was 4.0.1); both load `discrete`.

**Frozen physics.** `tests/verified/lw_v0.json` changes in the two options; `lw_v0_o30.json` in the
two options, the 40 hand force limits and the hand's collision friction. Everything else is 2.0.0's,
apart from the `solmix` format change above: the arms, cameras, the O6's motor model, the L30 left
bench and the L30 right are unchanged.

**If you use 2.0.0:**

- move your pin to `v2.3.0`. No controller code changes: `geared-shaft-v2` and every `motor.yaml`
  value are 2.0.0's. A simulator that sets the solver options in code instead of reading the files
  must set `discrete` and `impratio` 1000 itself; one that caches converted files (USD) must convert
  them again;
- a policy trained on 2.0.0's O30 grips with a different force: evaluate it again. The O30 grasp
  policy trained on 2.0.0 falls below the release bar under 2.3.0's physics (87.33 % of training
  objects and 77.26 % of YCB objects, with objects at one spot on the table: x 0.429, y 0.321 m,
  ± 15 mm). Fine-tuned for 300 updates on 2.3.0, it passes: at the spot 95.65 % and 82.31 % (bars 93.3 % and 77.7 %); over
  the whole placement region, 93.75 % and 80.38 %;
- the O6 grasps differently too: an O6 grasp policy that scores 92.62 % of training objects and
  80.43 % of YCB objects at the spot under 2.0.0 scores 90.05 % and 79.57 % under 2.3.0.
  Evaluate O6 policies again, and fine-tune them if they fall short;
- anything recorded or tuned under 2.0.0's integrator (a drive recording, a scripted controller) must
  be recorded or checked again.

## 2.0.0

**LW-v0's O6 hands get a new motor model and softer joint limits, which changes LW-v0's verified
physics (the 1.x promise); and the LinkerHand O30 is verified, in a new assembly, LW-v0 with O30
hands.**

**Breaking: LW-v0's physics.** LW-v0's O6 hands (and the standalone O6) change in two ways: the
hand motor model is `geared-shaft-v2` (`hands/o6/motor.yaml`, `shaft_inertia` 0.15 / 0.09 kg·m²; was
`geared-shaft-v1`), and the joint limits are softer (`solimplimit` 0.95, was 0.9999). Why: under v1, a
fast finger that hit an object jammed at several times its torque budget, and the stiff limits
oscillated at the stops. A stalled O6 finger now holds 1.0-1.3 × its budget from rest (v1: up to
2.9 ×) and 1.6-3 × after a fast approach (v1: 5-6 ×); free speeds are unchanged. Everything else in
LW-v0 is 1.1.0's: paths, names, geometry, the arms, cameras, contact settings and solver options.
`tests/verified/lw_v0.json` is re-frozen with these changes. If you use 1.x:

- a simulator that runs the hand motor must implement `geared-shaft-v2` (docs, "Hand motor") to load
  2.0.0's O6; `geared-shaft-v1` stays documented, and a 1.x tag keeps it;
- the O6 squeezes less hard when it stalls, so a policy trained on 1.x's O6 may grasp differently:
  evaluate it again before you rely on it;
- pin a 1.x tag (`v1.1.0`) to keep 1.x's O6.

**Verified, and covered by the 2.x promise:** the O30 left and right, the AR5_08 → O30 adapter, and
LW-v0 with O30 hands (frozen in `tests/verified/lw_v0_o30.json`). A grasp policy trained on it in
Isaac Lab, with the same recipe as the O6's, passes the release bar: with objects at one spot on the
table (x 0.429, y 0.321 m, ± 15 mm), 96.84 % of 3,200 training objects and 80.27 % of 93 YCB objects (bars 93.3 % and 77.7 %); over
the whole placement region, 95.32 % and 80.81 %.

- **New hand `hands/o30/`** (V3.4), left and right: the hardware team's delivery (`calibrated.urdf`),
  bodies, inertials, joints and ranges as delivered; the right is the left mirrored and equals the
  delivered right. 20 joints, all driven through self-locking gears (`motor.yaml`, `geared-shaft-v2`):
  torque budgets from the manual's fingertip forces, speed limits from the delivery's URDF, the
  transmission scaled per joint. Coloured as the real hand looks: brushed-silver shells (their own
  metallic material, `_shell`), matte grey pads, silver joints, the thumb's bellows included;
  61 convex collision pieces per hand. `sdk_channels.yaml` from the SDK's O30 profile (`linkerbot-hand`
  1.0.1), checked against the hand's kinematics: thumb rotation is `cmc_roll`, thumb roll `cmc_yaw`, and
  these two and the four side-swings run from the joint's lower limit at SDK 0 to its upper at 100, the
  reverse of the other channels (`clip_overrides` listed upper limit first). Confirmed on a right O30
  V3.4: each of those six channels, stepped alone through the SDK, moved as its label says; the left
  is the right mirrored and uses the same map.
- **New assembly `assemblies/lw_v0_o30/`**: LW-v0 with the O30 on both arms, on a new part
  `flanges/ar5_08_o30` (a modelled AR5_08 → O30 adapter that holds the O30 where LW-v0's O6 sits).
- **Hand motor model `geared-shaft-v2`** (docs, "Hand motor"): the shaft is updated every physics step
  instead of once per command; joint speed counts as progress only up to the shaft's own speed; a shaft
  whose transmission carries the full budget does not advance; an optional `shaft_inertia` limits its
  spin-up; `speed_limit` may be one value per shaft. Under v1, a fast O30 finger hitting an object jammed
  at up to 9 × its torque budget and coasted through loads twice its budget; under v2, under 3 × and at
  most 20 mrad (the O6's numbers are above).
  `geared-shaft-v1` stays documented and is what a v1 `motor.yaml` means.
- Tools and tests: `tools/urdf.py` reads one speed limit per shaft; the mirror tests run for every
  mirrored hand (L30, O30), the motor test for every hand with a `motor.yaml`; a test moves each O30
  channel from SDK 0 to 100 and checks the joint moves the way the SDK's profile says.
- **Package `linker-lw-v0` 2.0.0** carries LW-v0 and LW-v0 with O30 hands (`assemblies/lw_v0_o30/`,
  the O30's meshes, `sdk_channels.yaml` and `motor.yaml`, the adapter's meshes).

## 1.1.0

**The L30 left is verified, in a new assembly, and the L30 right is its mirror; LW-v0 is
unchanged** (its files, its frozen physics and the `linker-lw-v0` package are those of 1.0.1).

- **New assembly `assemblies/l30_left_bench/`:** the L30 left hand lying palm up on the centre
  of LW-v0's table, fingers towards the arm-base column, with LW-v0's top camera and no arms. Its scene holds the solver options the hand was trained with (240 Hz,
  Euler, Newton, pyramidal cone, impratio 1, multi-CCD off). Frozen in
  `tests/verified/l30_left_bench.json`; from 1.1.0 on it is covered by the 1.x promise like
  LW-v0.
- **L30 left: the corrected geometry, confirmed by the hardware team.** At the zero pose, in the
  hand base's frame:
  - the four `mcp_roll` joints turn the other way (their axes are reversed);
  - the thumb: `cmc_yaw` is unchanged, `cmc_roll`'s axis turns by 7°, the `mcp` and `dip`
    axes by 40°;
  - the wrist joint is 1 mm farther from the base (229.5 → 230.5 mm), and so is everything beyond it;
  - `lh_index_mcp_pitch` upper limit 1.57 → 1.518 rad, as on the right hand;
  - masses: wrist carpal link 0.707 → 0.076 kg (as on the right hand), index, middle and ring
    proximal links 5.07 → 4.79 g; the hand 1.90 → 1.27 kg;
  - the visual meshes are those of the corrected model, coloured after the hardware team's
    materials and lightened for the viewers: the hand a matte dark grey (`l30_dark`), the forearm
    panel, the palm's rim and the back of the hand a glossy metallic grey (`l30_grey`). The base
    and the palm have a second visual mesh for the grey (`lh_<link>_grey_vis.obj`).
    `l30_palette.png` is now a 3072 × 2048 atlas, shared by both hands.
- **L30 left: the physics a deployed in-hand rotation policy was trained with:**
  - position drives kp 1, kv 0.1 on the 16 finger joints, with joint armature 5e-4, damping 0.01
    and friction loss 0.01; before, kp 200, kv 0, damping 4, friction loss 0.5;
  - the wrist pitch drive kp 1000, kv 20 (armature 0.1), which holds the wrist;
  - contact: collision shapes are convex hulls in `meshes/collision/` (before: hulls MuJoCo built
    from the visual meshes), friction 0.5; the fingertips (`lh_<finger>_elastomer`) 2.0 / 0.1 /
    0.02 with solref 0.02 1 and solimp 0.95 0.99 0.001;
  - the drives are ordered as the policy's actions: the 16 finger drives, then the wrist.
    The names are unchanged.
  - `l30_left.xml` carries the training solver options, so it loads alone with them.
- **L30 left URDF** is now written by `tools/assemble.py`. Effort and velocity are 0: the MJCF
  states no force limit, and the L30 has no controller data (`tools/urdf.py` now writes velocity
  0 for a robot without any, as it writes effort 0 without a force limit).
- **L30 right: the verified left, mirrored.** Its geometry is unchanged: it was already the
  model the hardware team mirrored, (x, y, z) → (x, −y, z), to make the corrected left. It now
  takes everything else from the left, mirrored by the same build (`--side right`): the drives,
  joint and contact physics, the convex-hull collision shapes, the colours (`rh_<link>_vis.obj`,
  `rh_<link>_grey_vis.obj`, texture coordinates into the shared palette) and the solver options;
  its drives are ordered as the left's. Its URDF is now written by `tools/assemble.py` (its
  `STANDALONE` list). `tests/test_assets.py` checks that it is the left mirrored (frames,
  inertias, joint axes, every mesh, every physics parameter) and that, driven by the same
  commands, both hands take the same joint angles. It has no assembly; from 1.1.0 on it is
  covered by the 1.x promise with the left.
- Package `linker-lw-v0` 1.1.0, with the same files as 1.0.1.

## 1.0.1

A matte table, and documentation, tests and CI; LW-v0's paths, names, physics and geometry are
those of 1.0.0.

- **The table is matte** (material `workstation_table`: `roughness` 0.6 → 0.9). LW-v0 defines no
  lights, so MuJoCo's Filament renderer (the one MuJoCo Studio uses) adds a default environment
  light, and at 0.6 the work surface reflected it as a bright square. An anti-static mat is
  matte. MuJoCo's classic renderer does not use `roughness` and draws the table as before.
- **Documentation:** the README is a short overview with a quick start; the reference
  (which file to load, frames, controllers, hands, the 1.x promise, contributing) moved
  unchanged to `docs/asset-reference.md` and `docs/asset-reference.zh-CN.md`. The products are
  named `linker-sim-mujoco` and `linker-sim-isaac`. NOTICE gives the camera meshes' current
  paths (`cameras/…`); MOUNTS.md writes the arm flange's rotation as its Euler angles, and a
  test checks them against the arm's MJCF.
- **Example:** `examples/load_lw_v0.py` loads the installed package's `lw_v0.xml` and resets it
  to `home`, without a viewer.
- **CI:** checks the documentation's links; records SHA-256 of the wheel and sdist, and both
  MuJoCo jobs verify them and run the example. A tag `v*` publishes the tested wheel, sdist and
  `SHA256SUMS` on GitHub Releases once both MuJoCo jobs pass (`docs/releasing.md`).

## 1.0.0

The files of 0.7.0 with a promise: within 1.x, LW-v0's paths, names, physics and geometry stay
as they are (README "Versions"; README.zh-CN "版本"). The L6, L20 Lite, L25 and L30 hands are not
covered until they are verified.

- **The table's work surface is green** (`#2E7D5B`, an anti-static mat's green), the rest of the
  support grey as before. Only the colour of the table's visual mesh changes (its texture
  coordinates and `lw_v0_palette.png`); its geometry and all physics are the same as 0.7.0's.

- Package `linker-lw-v0` 1.0.0; products install it at the tag `v1.0.0`.
- Speeds measured with 0.6.0's and 0.7.0's files in linker-lab and linker-sim: the same.

## 0.7.0

**Parts and assemblies; no physics change.** LW-v0 is now built from parts, each a robot of its
own with its MJCF, URDF and meshes: `arms/ar5_08/` (left, right), `flanges/ar5_08_o6/` (one for
both sides), `brackets/gemini335l_wrist/` (left, right), `brackets/zed2i_column/`,
`cameras/gemini335l/`, `cameras/zed2i/`, `supports/lw_v0/` and `hands/o6/`.

- **Moved:** `workstations/lw_v0/` → `assemblies/lw_v0/`; the meshes into their parts' folders.
  Products change one path (`importlib.resources.files("linker_lw_v0") / "assemblies/lw_v0"`).
  Body, joint, site, camera, drive and coupling names are unchanged.
- **Written, not edited:** `assemblies/lw_v0/{left,right,top_camera}.xml`, `lw_v0.urdf` and each
  part's URDF are written by `tools/assemble.py` from the parts and `assembly.yaml`; CI checks
  they are current.
- **The same physics:** LW-v0 compiles to the same model as 0.6.0 on MuJoCo 3.17.0 and 4.0.1
  (bodies, joints, drives, couplings, contacts, exclusions, collision shapes, options, keyframe).
  It is frozen in `tests/verified/lw_v0.json`.
- **ZED 2i body frame on the camera:** `top_camera/sensor_camera`'s frame was 0.43 m from the
  camera; it is now the maker's camera frame (x forward, y left, z up). The camera's numbers in
  the files change (its mount, inertia frame, optical frames, collision mesh); in the world
  nothing moves (within 1e-8 m: the collision mesh's single-precision vertices).
- **Palettes:** one per part, `<folder>_palette.png`; colours unchanged.
- [MOUNTS.md](MOUNTS.md): every mount frame, its axes and the parts that fit it.

## 0.6.0

**Physics change** (the O6 standalone and LW-v0's hands):

- **Thumb yaw passive damping on the joint:** `lh/rh_thumb_cmc_yaw` joint `damping` 0 → 4, its
  drive's `kv` 24 → 20. The real passive damping is 4; until now it sat inside the drive
  (24 = the motor's output damping 20 + 4), so it vanished whenever the drive's 10 N·m limit
  saturated (fast moves, pressing an object). On the joint it always acts. The motor model's
  derived passive damping is 4 either way (README "Robot controllers").
- **Hand mount at exactly π:** LW-v0's hand bodies sit on the flange with `quat="0 0 0 1"`
  instead of the rounded `euler="0 0 ±3.14159265"` (+ left, − right); each hand moves by
  3.6 nrad and both sides now use the same rotation. The URDF writes π to 10 digits.
- URDFs regenerated from the MJCF (`o6_left/right.urdf`, `lw_v0.urdf`).

**O6 motor model `geared-shaft-v1`** (`hands/o6/motor.yaml`; README "Robot controllers"):
each physics step the drive's target is kept so the drive's torque stays 1 N·m within its force
limit, as the products already do for the arm. On MuJoCo 4 a drive held at its limit loses its
implicit damping (MuJoCo 4.0.0) and oscillates there; the motor model read that as a load and
stopped the finger for good. The constants are unchanged; the model has a new name, so
products that read 0.5.0's model name refuse this one.

- `hands/o6/motor.yaml` and `arms/ar5_08/controller.yaml`: the O6 motor's constants and the
  AR5_08 controller's limits as data (until now written in linker-sim's and linker-lab's
  code); README "Robot controllers" writes out both models. In `linker-lw-v0`.

## 0.5.0

The repository now holds robot files, not tools: LW-v0 and five LinkerHand models, each as URDF
and MJCF with its meshes, edited directly.

- **LW-v0** (`workstations/lw_v0/`): the camera workstation linker-sim and linker-lab simulate.
  Its physics is the version both products were verified with: the same bodies, joints, drives,
  contact settings and collision shapes.
  - Visual meshes coloured with the hardware team's materials; the geometry is unchanged.
  - Camera bodies are the makers' meshes (Orbbec, Stereolabs), placed in the same camera frames.
  - Camera intrinsics on `<camera>` and the `home` keyframe are in the MJCF.
  - `lw_v0.urdf`: the whole station as one tree.
- **Hands** (`hands/{o6,l6,l20lite,l25,l30}/`): URDF + MJCF per side and `sdk_channels.yaml`.
  - O6: LW-v0's hand (drives, contact, collision hulls, couplings) as a standalone robot, coloured.
    This changes the standalone O6's physics from v0.4.0's.
  - L6, L20 Lite, L25, L30: unchanged in content, renamed; neutral grey until their real colours
    are known (v0.4.0's URDF colours were not matched to the products). L30's actuators
    now follow its joint order (ctrl order changed).
- **Package** `linker-lw-v0`: LW-v0's files for Python products (`importlib.resources`),
  installed from this repository at a tag; not on PyPI.
- **Removed** (still at tag `v0.4.0`): the composer, recipes, units, manifests, validators, the
  `linker_robot_assets` Python package, the other arms (AR5, A7, A7 Lite, P7), torsos, the bench
  table, the standalone camera and attachment components, and every other workstation.
- Licence: Apache-2.0. Meshes are plain git files; nothing new is in Git LFS.
