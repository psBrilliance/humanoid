"""Render a scripted "gamepad session": the robot driven through a sequence of
commands (stand, walk, turn, sidestep, back up, stop, top speed), filmed from a
fixed oblique angle that follows the robot, with the current command captioned.

Usage:
  ./sim/run python scripts/render_demo.py <TASK> <checkpoint.pt> [out.mp4]
"""

import sys
from dataclasses import asdict
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

import mjlab.tasks  # noqa: F401  (populate registry)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

# (seconds, forward m/s, sideways m/s [+ = left], turn rad/s [+ = left], caption)
SCRIPT = [
  (2.0, 0.0, 0.0, 0.0, "Stand still"),
  (4.0, 0.4, 0.0, 0.0, "Walk forward  0.4 m/s"),
  (3.0, 0.4, 0.0, 0.6, "Turn left while walking"),
  (3.0, 0.0, -0.15, 0.0, "Sidestep right"),
  (3.0, -0.2, 0.0, 0.0, "Back up"),
  (3.0, 0.0, 0.0, 0.8, "Turn in place"),
  (2.0, 0.0, 0.0, 0.0, "Stop"),
  (4.0, 0.7, 0.0, 0.0, "Top speed  0.7 m/s"),
  (2.0, 0.0, 0.0, 0.0, "Stop"),
]


def main() -> None:
  task, ckpt = sys.argv[1], Path(sys.argv[2])
  out = Path(sys.argv[3]) if len(sys.argv) > 3 else Path("videos") / "demo_drive.mp4"
  out.parent.mkdir(parents=True, exist_ok=True)
  device = "cuda:0" if torch.cuda.is_available() else "cpu"

  cfg = load_env_cfg(task, play=True)
  cfg.scene.num_envs = 1
  cfg.viewer.width, cfg.viewer.height = 960, 640
  cfg.viewer.azimuth, cfg.viewer.elevation, cfg.viewer.distance = 135.0, -22.0, 1.7
  cfg.events["reset_base"].params["pose_range"]["yaw"] = (0.0, 0.0)
  cfg.events["reset_base"].params["pose_range"]["x"] = (0.0, 0.0)
  cfg.events["reset_base"].params["pose_range"]["y"] = (0.0, 0.0)
  twist = cfg.commands["twist"]
  twist.rel_heading_envs = 0.0  # we drive every command ourselves
  twist.rel_standing_envs = 0.0
  agent_cfg = load_rl_cfg(task)

  env = ManagerBasedRlEnv(cfg=cfg, device=device, render_mode="rgb_array")
  env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
  runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=device)
  runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
  policy = runner.get_inference_policy(device=device)

  u = env.unwrapped
  cmd = u.command_manager.get_term("twist")
  dt = u.step_dt
  try:
    font = ImageFont.truetype("DejaVuSans-Bold.ttf", 30)
    small = ImageFont.truetype("DejaVuSans.ttf", 22)
  except OSError:
    font = small = ImageFont.load_default()

  obs, _ = env.reset()
  frames, falls = [], 0
  for seconds, vx, vy, wz, caption in SCRIPT:
    for _ in range(int(round(seconds / dt))):
      cmd.command[:, 0], cmd.command[:, 1], cmd.command[:, 2] = vx, vy, wz
      with torch.inference_mode():
        a = policy(obs)
      obs, _, dones, _ = env.step(a)
      falls += int(dones[0].item())
      im = Image.fromarray(np.asarray(u.render()))
      d = ImageDraw.Draw(im)
      d.rectangle([0, 0, im.width, 78], fill=(0, 0, 0))
      d.text((16, 8), caption, fill=(255, 255, 255), font=font)
      d.text(
        (16, 46),
        f"command: forward {vx:+.2f} m/s   sideways {vy:+.2f} m/s   turn {wz:+.2f} rad/s",
        fill=(190, 190, 190),
        font=small,
      )
      frames.append(np.asarray(im))
  env.close()
  imageio.mimsave(str(out), frames, fps=round(1 / dt), macro_block_size=1)
  print(f"wrote {out} ({len(frames)} frames, {len(frames) * dt:.0f} s, falls during clip: {falls})")


if __name__ == "__main__":
  main()
