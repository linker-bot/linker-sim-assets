"""Load the installed LW-v0 workstation and reset it to its home pose."""

from importlib.resources import files

import mujoco


def main():
    scene = files("linker_lw_v0").joinpath("assemblies", "lw_v0", "lw_v0.xml")
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    home = model.key("home")
    mujoco.mj_resetDataKeyframe(model, data, home.id)
    mujoco.mj_forward(model, data)
    print(f"LW-v0: {model.njnt} joints; keyframe: {home.name}")


if __name__ == "__main__":
    main()
