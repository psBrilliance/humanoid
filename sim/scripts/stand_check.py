"""Headless sanity check: hold the stand pose for a few seconds on the servo model."""
import sys
from dataclasses import replace

import mujoco
import numpy as np
from mjlab.entity.entity import Entity

from humanoid.v1.mjcf import stand_qpos, standing_height
from humanoid.v1.robot import get_v1_robot_cfg
from humanoid.v1.spec import STS3215_7V4, STS3215_12V, V1Spec

for servo in (STS3215_12V, STS3215_7V4):
  spec = replace(V1Spec(), servo=servo)
  mjspec = Entity(get_v1_robot_cfg(spec)).spec
  floor = mjspec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE)
  floor.size = [5, 5, 0.1]
  floor.condim = 3
  model = mjspec.compile()
  model.opt.timestep = 0.005
  data = mujoco.MjData(model)
  data.qpos[2] = standing_height(spec) + 0.002
  data.qpos[3] = 1.0
  targets = stand_qpos(spec)
  for name, q in targets.items():
    data.qpos[model.joint(name).qposadr[0]] = q
  for i in range(model.nu):
    data.ctrl[i] = targets[model.actuator(i).name]
  peak = np.zeros(model.nu)
  for _ in range(int(4.0 / model.opt.timestep)):
    mujoco.mj_step(model, data)
    peak = np.maximum(peak, np.abs(data.actuator_force))
  up = data.xmat[model.body("torso").id].reshape(3, 3)[2, 2]
  tilt = np.degrees(np.arccos(np.clip(up, -1, 1)))
  worst = int(peak.argmax())
  print(
    f"{servo.name}: torso z {data.qpos[2]:.3f} m (start {standing_height(spec):.3f}), "
    f"tilt {tilt:.1f} deg, peak torque {peak[worst]:.2f} N*m on {model.actuator(worst).name} "
    f"({100 * peak[worst] / servo.stall_torque:.0f}% of stall), nu={model.nu}"
  )
