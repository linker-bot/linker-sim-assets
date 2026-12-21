# linker-sim-assets

[Linker Sim project hub](https://github.com/linker-bot/linker-sim) · [简体中文](README.zh-CN.md)

![LinkerBot robot assets with an exploded illustration of the two arms, hands, cameras and table](docs/images/banner.png)

URDF, MJCF, meshes and controller parameters for robot simulation and visualization. The Python data package `linker-lw-v0` contains the files needed to load the LW-v0 workstation. The full checkout also includes standalone components, other hand models and assembly tools.

## Quick start

With Git and uv installed, run the following commands to install the `linker-lw-v0` package from the checkout, load LW-v0 in MuJoCo and reset it to the `home` pose. The example runs headless on a CPU.

```bash
git clone https://github.com/linker-bot/linker-sim-assets.git
cd linker-sim-assets
uv run --no-project --python 3.12 --with . --with "mujoco==4.2.0" python examples/load_lw_v0.py
```

Expected output — `LW-v0: 36 joints; keyframe: home`. [Read the Python example](examples/load_lw_v0.py)

To depend on the package in your own project, pin a release tag: see [Which file to load](docs/asset-reference.md#which-file-to-load).

Load the station directly from a checkout · [MJCF](assemblies/lw_v0/lw_v0.xml) · [URDF](assemblies/lw_v0/lw_v0.urdf)

## Workstations and components

| Asset | Contents | Validation |
| --- | --- | --- |
| [LW-v0 workstation](assemblies/lw_v0) | Two AR5_08 arms with O6 hands, Gemini 335L wrist cameras, a ZED 2i overhead camera and the table | Simulated in MuJoCo and Isaac. The wrist cameras sit 16.4 mm above their bracket CAD positions. The top optical frames are 22.7 mm ahead of the manufacturer's positions. [Camera offsets](docs/asset-reference.md#known-issues-of-lw-v0) |
| [LW-v0 with O30 hands](assemblies/lw_v0_o30) | LW-v0 with LinkerHand O30 hands (20 driven joints each, rubber fingertip pads) on a modelled AR5_08 adapter | Simulated in MuJoCo and Isaac. Verified: a grasp policy trained on it in Isaac Lab passes the release bar (96.42 % of 3,200 training objects, 83.01 % of 93 YCB objects, with 3.0.0's pads). The hand's geometry and masses are the hardware team's delivery; its drives are modelled from the product manual. [LW-v0 with O30 hands](docs/asset-reference.md#lw-v0-with-o30-hands) |
| [L30 left bench](assemblies/l30_left_bench) | The L30 left hand lying palm up on LW-v0's table, with the ZED 2i overhead camera | Verified: the hand's geometry is confirmed by the hardware team, and its physics are those an in-hand rotation policy was trained with. Coloured after the hardware team's materials: a matte dark grey hand, metallic grey trim. [L30 left bench](docs/asset-reference.md#l30-left-bench) |
| [AR5_08](arms/ar5_08), [O6](hands/o6), [O30](hands/o30), [L30 left and right](hands/l30), [flanges](flanges), [brackets](brackets), [cameras](cameras), [support](supports/lw_v0) | Standalone component models in the checkout | Verified as parts of LW-v0, LW-v0 with O30 hands or the L30 left bench; the L30 right is the verified left mirrored, with its physics (checked by the tests). The downstream simulators implement the arm and hand controllers. [Controller models](docs/asset-reference.md#robot-controllers) |
| [L6](hands/l6), [L20 Lite](hands/l20lite), [L25](hands/l25) | Left and right URDF, MJCF, meshes and SDK channel maps | Models compile and pass structural checks. Dynamics still need validation. [Known differences](docs/asset-reference.md#not-yet-verified) |
| [Earlier workstations and components](https://github.com/linker-bot/linker-sim-assets/tree/v0.4.0) | A7, A7 Lite, P7 and other workstation models | Use the historical revision for these assets. A7 Lite replay uses the specific Viser pin in the table below. |

### Downstream projects

| Project | Use | Asset dependency |
| --- | --- | --- |
| [linker-sim-mujoco](https://github.com/linker-bot/linker-sim-mujoco) | Simulate LW-v0 on a CPU | Loads MJCF from the `linker-lw-v0` package at [v1.0.1](CHANGELOG.md#101). |
| [linker-sim-isaac](https://github.com/linker-bot/linker-sim-isaac) | Run LW-v0 environments on a GPU | Loads the `linker-lw-v0` package at [v1.0.0](https://github.com/linker-bot/linker-sim-assets/tree/v1.0.0) and converts its component MJCF to cached USD on first use. 1.0.1 changes only how the table looks in MuJoCo's Filament renderer, which Isaac does not use. |
| [linker-sim-viser](https://github.com/linker-bot/linker-sim-viser) | Replay A7 Lite recordings | Viser v0.1.0 pins its submodule to [321a1af](https://github.com/linker-bot/linker-sim-assets/tree/321a1afc4db70ec5366eafc556f03626e6e848ba) for the `linker-robot-assets` models and hand decoders. Follow the [Viser installation guide](https://github.com/linker-bot/linker-sim-viser/blob/v0.1.0/README.md) to fetch the Git LFS meshes. |

## Workstation architecture

```mermaid
flowchart TD
    P["Component MJCF and mount frames"] --> A["tools/assemble.py"]
    Y["assembly.yaml"] --> A
    A --> U["left.xml · right.xml · top_camera.xml"]
    A --> D["Component URDFs"]
    U --> W["Compiled workstation MJCF"]
    S["support.xml"] --> W
    X["lw_v0.xml scene"] --> W
    W -->|tool export| R["lw_v0.urdf"]
```

Edit the component MJCF, [assembly manifest](assemblies/lw_v0/assembly.yaml) or [station scene](assemblies/lw_v0/lw_v0.xml). The scene defines the unit poses, solver settings and `home` keyframe. The [assembly tool](tools/assemble.py) regenerates the unit MJCF, workstation URDF and URDFs of the components used by the assembly. These generated files ship in the checkout.

## Documentation

- [Frames and units](docs/asset-reference.md#frames-and-units) · [What the MJCF carries that URDF can't](docs/asset-reference.md#what-the-mjcf-carries-that-urdf-cant) · [Measured and modelled](docs/asset-reference.md#measured-and-modelled)

- [Robot controllers](docs/asset-reference.md#robot-controllers) · [Hand motor](docs/asset-reference.md#hand-motor-handshandmotoryaml) · [AR5_08 controller](docs/asset-reference.md#ar5_08-arm-controller-armsar5_08controlleryaml)

- [SDK channels](docs/asset-reference.md#sdk-channels) · [Mount frames](MOUNTS.md) · [For contributors](docs/asset-reference.md#for-contributors)

## Versions

The 3.x series preserves the paths, names, physics and geometry of LW-v0, LW-v0 with O30 hands (the O30 left and right, the AR5_08 → O30 adapter), the L30 left bench and the L30 right (the left mirrored). 2.0.0 changed LW-v0's physics in one place, its O6 hands (motor model `geared-shaft-v2`, softer joint limits); pin a 1.x tag to keep 1.x's O6. 2.3.0 is the one exception in 2.x: it changed both stations' solver options and the O30's grip and friction; pin `v2.0.0` to keep 2.0.0's physics. 3.0.0 gave the O30 rubber fingertip pads; pin `v2.3.0` to keep the O30 without them. See the [version contract](docs/asset-reference.md#versions) and [changelog](CHANGELOG.md).

## Licence

[Apache-2.0](LICENSE) · [Camera mesh sources and attribution](NOTICE)
