"""Render a trained policy to an mp4, headless (no viewer/display).

Usage:
  ./sim/run python scripts/render.py <TASK> <checkpoint.pt> [out.mp4] [n_steps] [cmd_x]

With cmd_x, the robot is driven straight ahead at that speed and filmed from
the side at near-ground level, so stride length and foot lift are visible.
Without it, play-mode random commands and the default camera are used.
"""

import math
import sys
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import torch

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

import mjlab.tasks  # noqa: F401  (populate registry)


def main() -> None:
  task = sys.argv[1]
  ckpt = Path(sys.argv[2])
  out = Path(sys.argv[3]) if len(sys.argv) > 3 else Path("videos") / f"{task}.mp4"
  n_steps = int(sys.argv[4]) if len(sys.argv) > 4 else 500
  cmd_x = float(sys.argv[5]) if len(sys.argv) > 5 else None
  out.parent.mkdir(parents=True, exist_ok=True)

  device = "cuda:0" if torch.cuda.is_available() else "cpu"
  env_cfg = load_env_cfg(task, play=True)
  env_cfg.scene.num_envs = 1
  env_cfg.viewer.width = 720
  env_cfg.viewer.height = 540
  if cmd_x is not None:
    # Side view: start facing +x, camera looks along +y from near the ground.
    env_cfg.events["reset_base"].params["pose_range"]["yaw"] = (0.0, 0.0)
    # Play mode otherwise parks some robots on "stand" and steers others toward
    # random headings every step, overriding the forced command.
    twist = env_cfg.commands["twist"]
    twist.rel_heading_envs = 0.0
    twist.rel_standing_envs = 0.0
    env_cfg.viewer.azimuth = 90.0
    env_cfg.viewer.elevation = -8.0
    env_cfg.viewer.distance = 1.1
  agent_cfg = load_rl_cfg(task)

  env = ManagerBasedRlEnv(cfg=env_cfg, device=device, render_mode="rgb_array")
  env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

  runner_cls = load_runner_cls(task) or MjlabOnPolicyRunner
  from dataclasses import asdict

  runner = runner_cls(env, asdict(agent_cfg), device=device)
  runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
  policy = runner.get_inference_policy(device=device)

  obs, _ = env.reset()
  cmd = env.unwrapped.command_manager.get_term("twist")
  robot = env.unwrapped.scene["robot"]
  frames = []
  fell = 0
  for _ in range(n_steps):
    if cmd_x is not None:
      cmd.command[:, 0] = cmd_x
      cmd.command[:, 1] = 0.0
      cmd.command[:, 2] = 0.0
    with torch.inference_mode():
      actions = policy(obs)
    obs, _, dones, _ = env.step(actions)
    fell += int(dones[0].item())
    if cmd_x is not None:
      # Keep the camera square to the robot's side even if its heading drifts.
      w, x, y, z = robot.data.root_link_quat_w[0].tolist()
      yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
      r = getattr(env.unwrapped, "_offline_renderer", None)
      if r is not None:
        r._cam.azimuth = yaw + 90.0
    frame = env.unwrapped.render()
    if frame is not None:
      frames.append(np.asarray(frame))
  env.close()

  fps = round(1.0 / (env_cfg.sim.mujoco.timestep * env_cfg.decimation))
  imageio.mimsave(str(out), frames, fps=fps, macro_block_size=1)
  print(f"wrote {out} ({len(frames)} frames @ {fps} fps, resets during clip: {fell})")


if __name__ == "__main__":
  main()
