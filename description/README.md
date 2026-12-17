# The robot's description

A four-wheel skid-steer base with a six-axis arm that carries a 1.2 m panel, and a Livox Mid-360 on top of the chassis.
Everything the simulation uses is generated from the sources here:

```
cad/*.py (build123d, millimetres)  ──export.py──►  cad/generated/*.step, data/robot/meshes/*.stl
urdf/mobile_manipulator.py         ─────────────►  data/robot/mobile_manipulator.urdf
URDF + data/robot/profile.yaml     ──tools/generate_robot_model.py──►  data/robot/robot.xml, robot_wheels.xml
```

- `cad/geometry.py` holds the parametric geometry; each `cad/<link>.py` returns one link's shape in its URDF frame,
  `cad/mobile_manipulator.py` the neutral-pose assembly.
- `urdf/mobile_manipulator.py` writes the URDF: masses, inertias, joint limits, collision primitives and the visual
  meshes (`package://mujoco_site_testbed/robot/meshes/...`, scaled from millimetres).
- `tools/generate_robot_model.py` turns the URDF and the robot profile into the MuJoCo models: the planar base
  (`robot.xml`) and the base on its wheels (`robot_wheels.xml`). They have no meshes: collisions use the URDF's
  primitives.

Regenerate after a change, in this order:

```bash
pip install build123d==0.14.0               # only for the CAD (the version it was checked with)
python3 description/cad/export.py           # STEP and STL
python3 description/urdf/mobile_manipulator.py
python3 tools/generate_robot_model.py
```

The tests (`test/python/`) check that the committed URDF and models equal what the generators write.
