# linker-sim-assets

[Linker Sim 项目总览](https://github.com/linker-bot/linker-sim/blob/main/README_zh.md) · [English](README.md)

![LinkerBot 机器人资产：双臂、灵巧手、相机与工作台的装配示意](docs/images/banner.png)

用于仿真与机器人可视化的 URDF、MJCF、网格和控制器参数。Python 数据包 `linker-lw-v0` 提供加载 LW-v0 整站所需的文件。源码仓库还包含独立部件、其他手型和装配工具。

<a name="加载哪个文件"></a>

## 快速开始

安装 Git 和 uv 后运行以下命令。示例使用固定版本的数据包在 MuJoCo 中加载 LW-v0，并将模型置于 `home` 初始姿态。运行时无需 GPU 或显示器。

```bash
git clone https://github.com/linker-bot/linker-sim-assets.git
cd linker-sim-assets
uv run --no-project --python 3.12 \
  --with "linker-lw-v0 @ git+https://github.com/linker-bot/linker-sim-assets@v1.0.0" \
  --with "mujoco==4.0.1" python examples/load_lw_v0.py
```

预期输出为 `LW-v0: 36 joints; keyframe: home`。 [查看 Python 示例](examples/load_lw_v0.py)

直接加载源码中的整站模型 · [MJCF](assemblies/lw_v0/lw_v0.xml) · [URDF](assemblies/lw_v0/lw_v0.urdf)

<a name="lw-v0"></a>
<a name="灵巧手"></a>
<a name="尚未验证"></a>
<a name="lw-v0-的已知问题"></a>

## 工作站与部件

| 资产 | 内容 | 验证范围 |
| --- | --- | --- |
| [LW-v0 整站](assemblies/lw_v0) | AR5_08 双臂、两只 O6、Gemini 335L 腕部相机、ZED 2i 顶部相机、工作台 | 已在 MuJoCo 和 Isaac 后端仿真。腕部相机相对支架 CAD 高 16.4 mm，顶部光学坐标系相对厂商定义前移 22.7 mm。[相机偏差说明](docs/asset-reference.zh-CN.md#lw-v0-的已知问题) |
| [AR5_08](arms/ar5_08)、[O6](hands/o6)、[法兰](flanges)、[支架](brackets)、[相机](cameras)、[支撑件](supports/lw_v0) | 独立部件，可从源码加载 | 已随 LW-v0 验证。机械臂和手的控制器由下游实现。[控制模型](docs/asset-reference.zh-CN.md#机器人控制器) |
| [L6](hands/l6)、[L20 Lite](hands/l20lite)、[L25](hands/l25)、[L30](hands/l30) | 左右手 URDF、MJCF、网格和 SDK 通道表 | 已通过编译和结构对照；动力学待验证。L30 左右腕质量分别记录为 0.707 kg 和 0.076 kg。[已知差异](docs/asset-reference.zh-CN.md#尚未验证) |
| [历史工作站与部件](https://github.com/linker-bot/linker-sim-assets/tree/v0.4.0) | A7、A7 Lite、P7 等机械臂和其他工作站 | 按历史版本使用；回放 A7 Lite 数据请参考下表中 Viser 的固定提交。 |

### 下游项目

| 项目 | 用途 | 使用的资产 |
| --- | --- | --- |
| [linker-sim-mujoco](https://github.com/linker-bot/linker-sim-mujoco) | 在 CPU 上仿真 LW-v0 | 安装 [v1.0.0](https://github.com/linker-bot/linker-sim-assets/tree/v1.0.0) 的 `linker-lw-v0`，直接加载 MJCF。 |
| [linker-sim-isaac](https://github.com/linker-bot/linker-sim-isaac) | 在 GPU 上运行 LW-v0 | 安装相同版本的 `linker-lw-v0`，首次使用时将部件 MJCF 转换为 USD 并缓存。 |
| [linker-sim-viser](https://github.com/linker-bot/linker-sim-viser) | 回放 A7 Lite 数据 | Viser v0.1.0 的子模块锁定在 [321a1af](https://github.com/linker-bot/linker-sim-assets/tree/321a1afc4db70ec5366eafc556f03626e6e848ba)，从该提交加载 `linker-robot-assets` 模型与手部解码器。按 [Viser 安装说明](https://github.com/linker-bot/linker-sim-viser/blob/v0.1.0/README_zh.md) 拉取 Git LFS 网格。 |

<a name="部件和装配体"></a>

## 装配流程

```mermaid
flowchart TD
    P["部件 MJCF 与挂载坐标系"] --> A["tools/assemble.py"]
    Y["assembly.yaml"] --> A
    A --> U["left.xml · right.xml · top_camera.xml"]
    A --> D["部件 URDF"]
    U --> W["整站 MJCF 模型"]
    S["support.xml"] --> W
    X["lw_v0.xml 装配场景"] --> W
    W -->|工具导出| R["lw_v0.urdf"]
```

修改部件的 MJCF、[装配清单](assemblies/lw_v0/assembly.yaml) 或[整站场景](assemblies/lw_v0/lw_v0.xml)。场景定义单元位姿、求解器参数和 `home` 关键帧。运行[装配工具](tools/assemble.py)可重新生成单元 MJCF、整站 URDF 以及装配所用部件的 URDF。生成结果已随仓库提供。

## 文档

<a name="坐标系和单位"></a>
<a name="mjcf-有而-urdf-无法表达的内容"></a>
<a name="实测与建模"></a>

- [坐标系和单位](docs/asset-reference.zh-CN.md#坐标系和单位) · [MJCF 有而 URDF 无法表达的内容](docs/asset-reference.zh-CN.md#mjcf-有而-urdf-无法表达的内容) · [实测与建模](docs/asset-reference.zh-CN.md#实测与建模)

<a name="机器人控制器"></a>
<a name="o6-灵巧手电机handso6motoryaml模型-geared-shaft-v1"></a>
<a name="ar5_08-机械臂控制器armsar5_08controlleryaml"></a>

- [机器人控制器](docs/asset-reference.zh-CN.md#机器人控制器) · [O6 电机](docs/asset-reference.zh-CN.md#o6-灵巧手电机handso6motoryaml模型-geared-shaft-v1) · [AR5_08 控制器](docs/asset-reference.zh-CN.md#ar5_08-机械臂控制器armsar5_08controlleryaml)

<a name="sdk-通道"></a>
<a name="贡献者须知"></a>

- [SDK 通道](docs/asset-reference.zh-CN.md#sdk-通道) · [机械安装坐标系](MOUNTS.md) · [贡献者须知](docs/asset-reference.zh-CN.md#贡献者须知)

## 版本

1.x 保持已验证 LW-v0 的公开路径、名称、物理参数和几何形状稳定。具体兼容承诺和未验证手型的适用范围见[版本约定](docs/asset-reference.zh-CN.md#版本)和[变更记录](CHANGELOG.md)。

## 许可证

[Apache-2.0](LICENSE) · [第三方相机网格来源及归属](NOTICE)
