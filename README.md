# linker-sim-assets

[Linker Sim project hub](https://github.com/linker-bot/linker-sim) · [简体中文](README.zh-CN.md)

![LinkerBot robot assets with an exploded illustration of the two arms, hands, cameras and table](docs/images/banner.png)

URDF, MJCF, meshes and controller parameters for robot simulation and visualization. The Python data package `linker-lw-v0` contains the files needed to load the LW-v0 workstation. The full checkout also includes standalone components, other hand models and assembly tools.

<a name="which-file-to-load"></a>

## Quick start

With Git and uv installed, run the following commands to load the packaged LW-v0 in MuJoCo and reset it to the `home` pose. The example runs headless on a CPU.

```bash
git clone https://github.com/linker-bot/linker-sim-assets.git
cd linker-sim-assets
uv run --no-project --python 3.12 \
  --with "linker-lw-v0 @ git+https://github.com/linker-bot/linker-sim-assets@v1.0.0" \
  --with "mujoco==4.0.1" python examples/load_lw_v0.py
```

Expected output — `LW-v0: 36 joints; keyframe: home`. [Read the Python example](examples/load_lw_v0.py)

Load the station directly from a checkout · [MJCF](assemblies/lw_v0/lw_v0.xml) · [URDF](assemblies/lw_v0/lw_v0.urdf)

<a name="lw-v0"></a>
<a name="hands"></a>
<a name="not-yet-verified"></a>
<a name="known-issues-of-lw-v0"></a>

## Workstations and components

| Asset | Contents | Validation |
| --- | --- | --- |
| [LW-v0 workstation](assemblies/lw_v0) | Two AR5_08 arms with O6 hands, Gemini 335L wrist cameras, a ZED 2i overhead camera and the table | Simulated in MuJoCo and Isaac. The wrist cameras sit 16.4 mm above their bracket CAD positions. The top optical frames are 22.7 mm ahead of the manufacturer's positions. [Camera offsets](docs/asset-reference.md#known-issues-of-lw-v0) |
| [AR5_08](arms/ar5_08), [O6](hands/o6), [flanges](flanges), [brackets](brackets), [cameras](cameras), [support](supports/lw_v0) | Standalone component models in the checkout | Verified as parts of LW-v0. The downstream simulators implement the arm and hand controllers. [Controller models](docs/asset-reference.md#robot-controllers) |
| [L6](hands/l6), [L20 Lite](hands/l20lite), [L25](hands/l25), [L30](hands/l30) | Left and right URDF, MJCF, meshes and SDK channel maps | Models compile and pass structural checks. Dynamics still need validation. The L30 wrist masses are recorded as 0.707 kg on the left and 0.076 kg on the right. [Known differences](docs/asset-reference.md#not-yet-verified) |
| [Earlier workstations and components](https://github.com/linker-bot/linker-sim-assets/tree/v0.4.0) | A7, A7 Lite, P7 and other workstation models | Use the historical revision for these assets. A7 Lite replay uses the specific Viser pin in the table below. |

### Downstream projects

| Project | Use | Asset dependency |
| --- | --- | --- |
| [linker-sim-mujoco](https://github.com/linker-bot/linker-sim-mujoco) | Simulate LW-v0 on a CPU | Loads MJCF from the `linker-lw-v0` package at [v1.0.0](https://github.com/linker-bot/linker-sim-assets/tree/v1.0.0). |
| [linker-sim-isaac](https://github.com/linker-bot/linker-sim-isaac) | Run LW-v0 environments on a GPU | Uses the same version of `linker-lw-v0` and converts its component MJCF to cached USD on first use. |
| [linker-sim-viser](https://github.com/linker-bot/linker-sim-viser) | Replay A7 Lite recordings | Viser v0.1.0 pins its submodule to [321a1af](https://github.com/linker-bot/linker-sim-assets/tree/321a1afc4db70ec5366eafc556f03626e6e848ba) for the `linker-robot-assets` models and hand decoders. Follow the [Viser installation guide](https://github.com/linker-bot/linker-sim-viser/blob/v0.1.0/README.md) to fetch the Git LFS meshes. |

<a name="parts-and-assemblies"></a>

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

<a name="frames-and-units"></a>
<a name="what-the-mjcf-carries-that-urdf-cant"></a>
<a name="measured-and-modelled"></a>

- [Frames and units](docs/asset-reference.md#frames-and-units) · [What the MJCF carries that URDF can't](docs/asset-reference.md#what-the-mjcf-carries-that-urdf-cant) · [Measured and modelled](docs/asset-reference.md#measured-and-modelled)

<a name="robot-controllers"></a>
<a name="o6-hand-motor-handso6motoryaml-model-geared-shaft-v1"></a>
<a name="ar5_08-arm-controller-armsar5_08controlleryaml"></a>

- [Robot controllers](docs/asset-reference.md#robot-controllers) · [O6 motor](docs/asset-reference.md#o6-hand-motor-handso6motoryaml-model-geared-shaft-v1) · [AR5_08 controller](docs/asset-reference.md#ar5_08-arm-controller-armsar5_08controlleryaml)

<a name="sdk-channels"></a>
<a name="for-contributors"></a>

- [SDK channels](docs/asset-reference.md#sdk-channels) · [Mount frames](MOUNTS.md) · [For contributors](docs/asset-reference.md#for-contributors)

## Versions

The 1.x series preserves the verified LW-v0 paths, names, physics and geometry. See the [version contract](docs/asset-reference.md#versions) and [changelog](CHANGELOG.md).

## Licence

[Apache-2.0](LICENSE) · [Camera mesh sources and attribution](NOTICE)
