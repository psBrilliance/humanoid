"""Two walks side by side under the same leash pulls: a video (the leash an orange arrow from the hand, its length the
pull's size).

  ./sim/run python scripts/leash_video.py "LABEL A=a.pt[@TASK]" "LABEL B=b.pt[@TASK]" [out.mp4]
      -> videos/leash_side_by_side.mp4 by default
Each walk in its task's play setup (default the hand-point leash, Leash-Dw): a task decides where the leash pulls (the
hand, or the leash sensor's swivel on the pelvis: Leash3N/F/T-Dw), and a walk that reads the sensor needs its own.

The script (the same for both robots, walking forward at 0.4 m/s; the dog's direction is relative to where the robot
faced at the start, + toward the hand's side):
  0-2 s slack; 2-5 s rising to 20 N from 30 deg, held to 7 s; a 30 N lunge from the side at 8.5 s (0.3 s), then 15 N
  from the side to 11 s; 12-16 s rising to 35 N from ahead, held to 18 s; a 45 N lunge from 45 deg at 19 s; 21 s end.
"""

import math
import sys
from dataclasses import asdict
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
import mjlab.tasks  # noqa: F401

TASK = "Humanoid-V3-RS01-Leash-Dw"  # the default
SECONDS = 21.0
SPEED = 0.4


def pull(t: float) -> tuple[float, float]:
  """(N, direction deg) at time t."""
  if 2 <= t < 5:
    return 20 * (t - 2) / 3, 30
  if 5 <= t < 7:
    return 20, 30
  if 8.5 <= t < 8.8:
    return 30, 90
  if 8.8 <= t < 11:
    return 15, 90
  if 12 <= t < 16:
    return 35 * (t - 12) / 4, 0
  if 16 <= t < 18:
    return 35, 0
  if 19 <= t < 19.3:
    return 45, 45
  return 0, 0


def film(ckpt: Path, label: str, device: str, task: str = TASK) -> list[np.ndarray]:
  cfg = load_env_cfg(task, play=True)
  cfg.scene.num_envs = 1
  cfg.viewer.width, cfg.viewer.height = 640, 480
  cfg.events["reset_base"].params["pose_range"]["yaw"] = (0.0, 0.0)
  cfg.events["foot_friction"].params["ranges"] = (0.8, 0.8)
  tw = cfg.commands["twist"]
  tw.rel_heading_envs = 0.0
  tw.rel_standing_envs = 0.0
  tw.debug_vis = False  # the command's arrows: only the leash is drawn
  cfg.viewer.azimuth = 135.0
  cfg.viewer.elevation = -15.0
  cfg.viewer.distance = 1.6
  agent = load_rl_cfg(task)
  env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode="rgb_array"),
                           clip_actions=agent.clip_actions)
  runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent), device=device)
  runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
  policy = runner.get_inference_policy(device=device)
  u = env.unwrapped
  term = u.event_manager.get_term_cfg("leash").func
  term.set_scripted(True)
  term.side[:] = 1.0
  cmd = u.command_manager.get_term("twist")
  robot = u.scene["robot"]
  obs, _ = env.reset()
  heading0 = float(robot.data.heading_w[0])
  font = _font(22)
  frames, falls = [], 0
  dt = u.step_dt
  for k in range(int(round(SECONDS / dt))):
    t = k * dt
    f, a = pull(t)
    yaw = heading0 + math.radians(a)
    e = math.radians(5)
    term.force_w = torch.tensor([[f * math.cos(e) * math.cos(yaw), f * math.cos(e) * math.sin(yaw), f * math.sin(e)]],
                                device=device)
    cmd.command[:, 0] = SPEED
    cmd.command[:, 1:] = 0.0
    with torch.inference_mode():
      act = policy(obs)
    obs, _, dones, extras = env.step(act)
    if bool(dones[0]) and not bool(extras.get("time_outs", torch.zeros(1))[0]):
      falls += 1
    img = Image.fromarray(np.asarray(u.render()))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, img.width, 64), fill=(255, 255, 255))
    d.text((12, 6), label, fill=(0, 0, 0), font=font)
    d.text((12, 34), f"t {t:4.1f} s   leash {f:3.0f} N   falls {falls}", fill=(170, 60, 0) if f else (90, 90, 90),
           font=font)
    frames.append(np.asarray(img))
  env.close()
  return frames


def _font(size: int):
  for path in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/TTF/DejaVuSans.ttf"):
    if Path(path).exists():
      return ImageFont.truetype(path, size)
  return ImageFont.load_default()


def main() -> int:
  walks = [w.split("=", 1) for w in sys.argv[1:3]]
  out = Path(sys.argv[3]) if len(sys.argv) > 3 else Path("videos") / "leash_side_by_side.mp4"
  out.parent.mkdir(parents=True, exist_ok=True)
  device = "cuda:0" if torch.cuda.is_available() else "cpu"
  clips = []
  for label, p in walks:
    path, _, task = p.partition("@")
    clips.append(film(Path(path), label, device, task or TASK))
  n = min(len(c) for c in clips)
  frames = [np.concatenate([c[i] for c in clips], axis=1) for i in range(n)]
  imageio.mimsave(str(out), frames, fps=50, macro_block_size=1, quality=7)
  print(f"wrote {out} ({n} frames)")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
