"""Gait clock: a metronome that defines a human step directly.

Coaxing a step out of indirect foot rewards failed twice: with no air-time
reward the policy slid its feet (5 mm lift), and with a continuous air-time
reward it learned that falling over also puts the feet in the air. Instead,
give the policy a phase signal and reward its feet for matching an
alternating left/right stance-swing rhythm, with a smooth lift during swing.
Standing still scores half, falling scores half and ends the episode; only
real alternating steps score full marks.

On the real robot the same clock is a software timer -- no extra sensor.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
  from mjlab.envs import ManagerBasedRlEnv


Period = float | tuple[float, float, float, float]


def _phase(env: ManagerBasedRlEnv, period: Period, command_name: str = "twist") -> torch.Tensor:
  """Gait phase in [0, 1), shape [B].

  period is either a fixed cycle time (s), or (v_slow, v_fast, T_slow, T_fast):
  a cycle time that shortens linearly from T_slow at v_slow to T_fast at
  v_fast (commanded m/s), the way people step faster as they walk faster.
  A speed-dependent cycle has to be integrated (phase += dt / T) so a change
  in cadence never makes the phase jump; that state is advanced once per env
  step no matter how many terms read it.
  """
  if isinstance(period, (int, float)):
    t = env.episode_length_buf.float() * env.step_dt
    return torch.remainder(t / period, 1.0)

  st = getattr(env, "_gait_state", None)
  n = env.episode_length_buf.shape[0]
  if st is None or st["phase"].shape[0] != n:
    # Random start per robot: a phase-0 start for everyone means the same leg
    # always takes the first step (the fixed-cadence clock did this every
    # episode, a likely seed of the right-leading limp).
    st = {"phase": torch.rand(n, device=env.device), "step": -1}
    env._gait_state = st
  step = int(env.common_step_counter)
  if st["step"] != step:
    v_slow, v_fast, t_slow, t_fast = period
    cmd = env.command_manager.get_command(command_name)
    assert cmd is not None
    a = torch.clamp((torch.norm(cmd[:, :2], dim=1) - v_slow) / (v_fast - v_slow), 0.0, 1.0)
    cycle = t_slow + a * (t_fast - t_slow)
    st["phase"] = torch.remainder(st["phase"] + env.step_dt / cycle, 1.0)
    st["step"] = step
  return st["phase"]


def _leg_phase(env: ManagerBasedRlEnv, period: Period, command_name: str = "twist") -> torch.Tensor:
  """Per-foot phase, feet half a cycle apart, shape [B, 2]."""
  p = _phase(env, period, command_name)
  return torch.stack([p, torch.remainder(p + 0.5, 1.0)], dim=1)


def _moving(env: ManagerBasedRlEnv, command_name: str, threshold: float) -> torch.Tensor:
  """True where the robot is commanded to move, shape [B]."""
  cmd = env.command_manager.get_command(command_name)
  assert cmd is not None
  total = torch.norm(cmd[:, :2], dim=1) + torch.abs(cmd[:, 2])
  return total > threshold


def gait_phase(env: ManagerBasedRlEnv, period: Period, command_name: str = "twist") -> torch.Tensor:
  """Observation: sin/cos of the gait phase, shape [B, 2]."""
  p = 2.0 * math.pi * _phase(env, period, command_name)
  return torch.stack([torch.sin(p), torch.cos(p)], dim=1)


def gait_contact(
  env: ManagerBasedRlEnv,
  sensor_name: str,
  command_name: str,
  period: Period,
  stance_ratio: float,
  command_threshold: float,
) -> torch.Tensor:
  """+1 per foot whose ground contact matches the clock (standing: both down)."""
  contact = env.scene[sensor_name].data.found > 0  # [B, 2]
  stance = _leg_phase(env, period, command_name) < stance_ratio  # [B, 2]
  moving = _moving(env, command_name, command_threshold)
  stance = torch.where(moving.unsqueeze(1), stance, torch.ones_like(stance))
  match = (contact == stance).float()
  env.extras["log"]["Metrics/gait_contact_match"] = match.mean()
  return match.sum(dim=1)


def gait_swing_height(
  env: ManagerBasedRlEnv,
  height_sensor_name: str,
  command_name: str,
  period: Period,
  stance_ratio: float,
  target_height: float,
  ground_height: float,
  command_threshold: float,
) -> torch.Tensor:
  """Penalize swing feet that miss a smooth bell-shaped lift peaking at target.

  The reference is ground + target * sin(pi * s) over swing progress s in
  [0, 1]: zero at lift-off and touchdown, full height mid-swing. Normalised by
  target so a foot left on the ground mid-swing costs 1.
  """
  leg = _leg_phase(env, period, command_name)
  swing = leg >= stance_ratio
  s = torch.clamp((leg - stance_ratio) / (1.0 - stance_ratio), 0.0, 1.0)
  ref = ground_height + target_height * torch.sin(math.pi * s)
  h = env.scene[height_sensor_name].data.heights  # [B, 2]
  err = torch.square((h - ref) / target_height) * swing.float()
  moving = _moving(env, command_name, command_threshold).float()
  return err.sum(dim=1) * moving


def touchdown_bounce(env: ManagerBasedRlEnv, sensor_name: str, min_air_time: float) -> torch.Tensor:
  """Count touchdowns that end an air phase shorter than min_air_time.

  A real swing lasts ~0.25-0.35 s; a foot that is airborne for under ~0.1 s
  and lands again is a bounce or a stutter, which on hardware means impact
  chatter. One count per such landing.
  """
  sensor = env.scene[sensor_name]
  first = sensor.compute_first_contact(dt=env.step_dt)  # [B, 2] landed this step
  short = sensor.data.last_air_time < min_air_time
  bounce = first & short
  landings = torch.clamp(first.float().sum(), min=1.0)
  env.extras["log"]["Metrics/bounce_share_of_landings"] = bounce.float().sum() / landings
  return bounce.float().sum(dim=1)
