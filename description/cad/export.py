"""Regenerate the robot's CAD: each link's STEP (description/cad/generated/) and visual STL mesh (data/robot/meshes/),
and the neutral-pose assembly's STEP, from the parametric sources in this directory (millimetres, link frames).

    pip install build123d==0.14.0
    python3 description/cad/export.py

The URDF is written separately (description/urdf/mobile_manipulator.py); it references the meshes and scales them to
metres.
"""
import importlib
import sys
from pathlib import Path

from build123d import export_step, export_stl

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LINKS = ["base_link", "wheel_link", "arm_mount_link", "shoulder_pan_link", "upper_arm_link", "forearm_link",
         "wrist_1_link", "wrist_2_link", "wrist_3_link"]


def main():
    sys.path.insert(0, str(HERE))
    generated, meshes = HERE / "generated", ROOT / "data/robot/meshes"
    generated.mkdir(exist_ok=True)
    meshes.mkdir(parents=True, exist_ok=True)
    for name in LINKS + ["mobile_manipulator"]:
        shape = importlib.import_module(name).gen_step()
        if not export_step(shape, str(generated / f"{name}.step")):
            sys.exit(f"export.py: writing {name}.step failed")
        if name != "mobile_manipulator":  # the assembly is for viewing; the URDF places the links
            if not export_stl(shape, str(meshes / f"{name}.stl")):
                sys.exit(f"export.py: writing {name}.stl failed")
        print(f"wrote {name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
