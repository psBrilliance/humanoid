"""Leash pulls: a dog on a leash held in one hand, for training the walk to brace (the builder, 2026-12-24).

The robot has no arms yet, so the pull acts on the torso at where a hand holding a leash would be (a little forward
of the hip, at the side, ~0.44 m up), through `xfrc_applied` (a force at the torso's centre of mass plus the torque of
it acting at the hand). Each robot gets its own dog: slack for a while, then a pull that rises to a sampled strength,
holds (the dog keeps pulling, drifting around, now and then lunging harder for a moment), and lets off again. Mostly
ahead of the robot, sometimes to the side or behind; either hand, so the left/right mirror of the walk stays exact.
The strongest pull grows with training (`max_force` by iteration), from what the robot can just take standing (the
walk it starts from falls at 12-20 N: data/leash/leash_test.md) to well past it, where the only way not to fall is
to step with the dog. Round 1 (Leash-Dw) showed the catch: pushed far past what a walk can take, the policy stops
walking and stamps on the spot (Leash2-Dw in tasks/__init__.py is the fix); check a leash walk's speed first.

Without a sensor the policy doesn't see the pull: it has to feel it, the way it feels a push. The critic sees it
(`leash_obs`), which makes learning easier and is never needed on the robot.

The leash sensor (2026-12-25, cad leg/leash_sensor.py): until the robot has arms the leash clips to a swivel on the side
of the pelvis (LEASH_MOUNT, ~0.60 m up), an S-type load cell as its arm and a magnet encoder on its yaw axle. The
policy reads it (`leash_sensor_obs`, "force": the pull's horizontal size and direction in the torso frame from the
tension and the arm's yaw; "tension": the tension alone), as the hardware would give it: the arm stops at +-85 deg yaw
round the outboard direction and -8..+35 deg pitch (past a stop the cell sees only the pull's share along it), a
per-robot gain error (+-5%) and zero offset (+-0.5 N), noise (0.3 N, 2 deg), a 1.5 N dead band (the arm's direction
means nothing on a slack leash), and the reading 0-20 ms old (HX711 at 80 Hz).
"""

from __future__ import annotations

import math

import torch

from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.utils.lab_api.math import quat_apply, quat_apply_inverse, yaw_quat

from humanoid.tasks.v1_velocity import STEPS_PER_ITER

# Where the hand holding the leash is, in the torso frame (from the torso origin): forward of the hip, at the side,
# below the torso. With the torso origin at 0.593 m standing, that puts the hand at ~0.44 m.
HAND_OFFSET = (0.06, 0.12, -0.15)  # y is mirrored for the right hand
# The leash sensor's swivel centre on the pelvis (torso frame, m): cad leg/leash_sensor.py pivot_in_torso().
LEASH_MOUNT = (0.050, 0.150, 0.0065)
FORCE_SCALE = 1 / 50.0  # observation scale (N -> ~1)
SENSOR = {"yaw_stop": 85.0, "pitch_stop": (-8.0, 35.0), "gain": 0.05, "zero": 0.5, "noise_n": 0.3, "noise_deg": 2.0,
          "dead_n": 1.5}
SENSOR_DIMS = {"force": 3, "tension": 2}  # the reading(s), then which side
SENSOR_SPREAD = {"force": (0.4, 0.4, 1.0), "tension": (0.4, 1.0)}  # normaliser spread to widen a walk with (widen_actor.py)

SLACK, RISING, HOLDING, FALLING = 0, 1, 2, 3


def max_force(iteration: float, start: float, end: float, ramp_iters: float) -> float:
  return start + (end - start) * min(1.0, max(0.0, iteration / ramp_iters))


class leash_pull:
  """Step event: one dog per robot. See the module docstring. Parameters (EventTermCfg.params):

  asset_cfg: the robot, body_names=("torso",).
  force_start, force_end, ramp_iters: the strongest steady pull (N), growing linearly over training iterations.
  slack_s, rise_s, hold_s, fall_s: (min, max) durations of each phase.
  lunge_rate: lunges per second while holding; lunge_s: (min, max) duration; lunge_gain: (min, max) extra pull as a
    share of the steady pull.
  ahead_share: share of pulls from ahead (within +-ahead_deg of the robot's heading); the rest from anywhere.
  elevation_deg: (min, max) of the leash's angle above horizontal (the dog's collar is a little higher than the hand).
  drift: how fast the dog wanders round (rad/s, a random walk on the pull's direction).
  point: where the leash pulls (torso frame, left side; y mirrored for the right): HAND_OFFSET or LEASH_MOUNT.
  sensor: True to keep the leash sensor's reading (`reading`) up to date.
  """

  def __init__(self, cfg, env) -> None:
    p = cfg.params
    self.asset = env.scene[p["asset_cfg"].name]
    ids = p["asset_cfg"].body_ids
    self.body_ids = ids if isinstance(ids, list) else [ids]
    assert len(self.body_ids) == 1, "the leash acts on one body (the torso)"
    n, dev = env.num_envs, env.device
    self.n, self.dev, self.dt = n, dev, env.step_dt
    self.p = p
    self.state = torch.zeros(n, dtype=torch.long, device=dev)
    self.timer = self._u(p["slack_s"], n)
    self.f = torch.zeros(n, device=dev)  # steady pull now (N)
    self.target = torch.zeros(n, device=dev)
    self.rate = torch.zeros(n, device=dev)  # N/s while rising or falling
    self.yaw = torch.zeros(n, device=dev)  # world-frame direction of the pull
    self.elev = torch.zeros(n, device=dev)
    self.side = torch.ones(n, device=dev)  # +1 left hand, -1 right hand
    self.lunge_t = torch.zeros(n, device=dev)
    self.lunge_f = torch.zeros(n, device=dev)
    self.force_w = torch.zeros(n, 3, device=dev)  # what was applied this step (world frame)
    self.offset = torch.tensor(p.get("point", HAND_OFFSET), device=dev)
    self.iteration = 0.0
    self.scripted = False  # True: a test script sets force_w itself (see set_scripted)
    # the leash sensor: what acted during the last step and the one before, and the reading (tension; the horizontal
    # pull it reports, x and y in the torso frame), N
    self.sensor = bool(p.get("sensor", False))
    self._acting = torch.zeros(n, 3, device=dev)
    self._before = torch.zeros(n, 3, device=dev)
    self.reading = torch.zeros(n, 3, device=dev)
    self.gain = torch.ones(n, device=dev)
    self.zero = torch.zeros(n, device=dev)
    self.delay = torch.zeros(n, dtype=torch.bool, device=dev)
    self._sensor_reset(slice(None))

  def _u(self, rng, n) -> torch.Tensor:
    lo, hi = rng
    return lo + (hi - lo) * torch.rand(n, device=self.dev)

  def _sensor_reset(self, env_ids) -> None:
    n = self.gain[env_ids].numel()
    self.gain[env_ids] = 1.0 + SENSOR["gain"] * (2 * torch.rand(n, device=self.dev) - 1)
    self.zero[env_ids] = SENSOR["zero"] * (2 * torch.rand(n, device=self.dev) - 1)
    self.delay[env_ids] = torch.rand(n, device=self.dev) < 0.5
    for t in (self._acting, self._before, self.reading):
      t[env_ids] = 0.0

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    if env_ids is None:
      env_ids = slice(None)
    self._sensor_reset(env_ids)
    if self.scripted:
      return
    self.state[env_ids] = SLACK
    self.f[env_ids] = 0.0
    self.lunge_t[env_ids] = 0.0
    n = self.state[env_ids].numel()
    self.timer[env_ids] = self._u((0.5, self.p["slack_s"][1]), n)
    self.force_w[env_ids] = 0.0

  def set_scripted(self, on: bool = True) -> None:
    """For tests: stop the random dog; the caller writes `force_w` (and `side`) before each env step."""
    self.scripted = on
    self.force_w.zero_()

  def __call__(self, env, env_ids, **_) -> None:
    if self.sensor:  # the pull that has just acted (written last step), or the one before
      self._measure(torch.where(self.delay[:, None], self._before, self._acting))
    if not self.scripted:
      self._dog(env)
    self._apply()
    self._before, self._acting = self._acting, self.force_w.clone()

  def _measure(self, f_w: torch.Tensor) -> None:
    """The leash sensor's reading of the pull f_w (see the module docstring)."""
    b = self.body_ids[0]
    f = quat_apply_inverse(self.asset.data.body_link_quat_w[:, b], f_w)
    t = f.norm(dim=-1)
    out = self.side * (math.pi / 2)  # the arm's straight-out direction (left: +y)
    rel = torch.remainder(torch.atan2(f[:, 1], f[:, 0]) - out + math.pi, 2 * math.pi) - math.pi
    ys = math.radians(SENSOR["yaw_stop"])
    lo, hi = (math.radians(a) for a in SENSOR["pitch_stop"])
    elev = torch.atan2(f[:, 2], f[:, :2].norm(dim=-1))
    past = (rel.abs() - ys).clamp(min=0), (elev - hi).clamp(min=0) + (lo - elev).clamp(min=0)
    t = t * torch.cos(past[0].clamp(max=math.pi / 2)) * torch.cos(past[1].clamp(max=math.pi / 2))
    t = self.gain * t + self.zero + SENSOR["noise_n"] * torch.randn(self.n, device=self.dev)
    t = torch.where(t < SENSOR["dead_n"], 0.0, t)
    yaw = out + rel.clamp(-ys, ys) + math.radians(SENSOR["noise_deg"]) * torch.randn(self.n, device=self.dev)
    self.reading = torch.stack([t, t * torch.cos(yaw), t * torch.sin(yaw)], dim=-1)

  def _dog(self, env) -> None:
    p, dt = self.p, self.dt
    self.iteration = env.common_step_counter / STEPS_PER_ITER
    fmax = max_force(self.iteration, p["force_start"], p["force_end"], p["ramp_iters"])
    self.timer -= dt

    # Slack -> a new pull.
    start = (self.state == SLACK) & (self.timer <= 0)
    if start.any():
      i = start.nonzero(as_tuple=False).squeeze(-1)
      k = len(i)
      self.target[i] = fmax * self._u((0.15, 1.0), k)
      self.rate[i] = self.target[i] / self._u(p["rise_s"], k)
      heading = self.asset.data.heading_w[i]
      ahead = torch.rand(k, device=self.dev) < p["ahead_share"]
      a = math.radians(p["ahead_deg"])
      rel = torch.where(ahead, self._u((-a, a), k), self._u((-math.pi, math.pi), k))
      self.yaw[i] = heading + rel
      self.elev[i] = torch.deg2rad(self._u(p["elevation_deg"], k))
      self.side[i] = torch.where(torch.rand(k, device=self.dev) < 0.5, 1.0, -1.0)
      self.state[i] = RISING

    rising = self.state == RISING
    self.f = torch.where(rising, torch.minimum(self.f + self.rate * dt, self.target), self.f)
    up = rising & (self.f >= self.target)
    if up.any():
      i = up.nonzero(as_tuple=False).squeeze(-1)
      self.state[i] = HOLDING
      self.timer[i] = self._u(p["hold_s"], len(i))

    holding = self.state == HOLDING
    # The dog wanders round while it pulls.
    self.yaw = self.yaw + holding * p["drift"] * math.sqrt(dt) * torch.randn(self.n, device=self.dev)
    # Lunges: a short extra pull on top of the steady one.
    self.lunge_t = torch.clamp(self.lunge_t - dt, min=0.0)
    new = holding & (self.lunge_t <= 0) & (torch.rand(self.n, device=self.dev) < p["lunge_rate"] * dt)
    if new.any():
      i = new.nonzero(as_tuple=False).squeeze(-1)
      self.lunge_t[i] = self._u(p["lunge_s"], len(i))
      self.lunge_f[i] = self.f[i] * self._u(p["lunge_gain"], len(i))
    down = holding & (self.timer <= 0)
    if down.any():
      i = down.nonzero(as_tuple=False).squeeze(-1)
      self.state[i] = FALLING
      self.rate[i] = self.f[i] / self._u(p["fall_s"], len(i))

    falling = self.state == FALLING
    self.f = torch.where(falling, torch.clamp(self.f - self.rate * dt, min=0.0), self.f)
    slack = falling & (self.f <= 0)
    if slack.any():
      i = slack.nonzero(as_tuple=False).squeeze(-1)
      self.state[i] = SLACK
      self.timer[i] = self._u(p["slack_s"], len(i))
      self.lunge_t[i] = 0.0

    mag = self.f + (self.lunge_t > 0) * self.lunge_f
    ce = torch.cos(self.elev)
    d = torch.stack([ce * torch.cos(self.yaw), ce * torch.sin(self.yaw), torch.sin(self.elev)], dim=-1)
    self.force_w = mag[:, None] * d

  def hand_point_w(self) -> torch.Tensor:
    """World position of the hand holding the leash, per robot."""
    b = self.body_ids[0]
    pos = self.asset.data.body_link_pos_w[:, b]
    quat = self.asset.data.body_link_quat_w[:, b]
    off = self.offset.expand(self.n, 3).clone()
    off[:, 1] = off[:, 1] * self.side
    return pos + quat_apply(quat, off)

  VIS_SCALE = 0.012  # m of arrow per N of pull (30 N: 36 cm)

  def debug_vis(self, visualizer) -> None:
    """The leash as an arrow from the hand, along the pull, its length the pull's size."""
    mag2 = (self.force_w * self.force_w).sum(-1)
    hand = self.hand_point_w()
    for i in visualizer.get_env_indices(self.n):
      if mag2[i].item() < 1.0:
        continue
      s = hand[i].cpu().numpy()
      visualizer.add_arrow(start=s, end=s + self.force_w[i].cpu().numpy() * self.VIS_SCALE,
                           color=(0.95, 0.45, 0.0, 1.0), width=0.022)

  def _apply(self) -> None:
    b = self.body_ids[0]
    r = self.hand_point_w() - self.asset.data.body_com_pos_w[:, b]
    torque = torch.cross(r, self.force_w, dim=-1)
    self.asset.write_external_wrench_to_sim(self.force_w[:, None], torque[:, None], body_ids=self.body_ids)


def leash_obs(env, event_name: str = "leash") -> torch.Tensor:
  """Critic only: the leash's pull in the robot's yaw frame (scaled) and which hand holds it (+1 left, -1 right)."""
  term = env.event_manager.get_term_cfg(event_name).func
  robot = term.asset
  f_b = quat_apply_inverse(yaw_quat(robot.data.root_link_quat_w), term.force_w)
  return torch.cat([f_b * FORCE_SCALE, term.side[:, None]], dim=-1)


LEASH_OBS_DIM = 4


def leash_sensor_obs(env, event_name: str = "leash", kind: str = "force") -> torch.Tensor:
  """Policy: the leash sensor's reading (scaled), then which side it's on (+1 left, -1 right). kind "force": the
  horizontal pull (x, y, torso frame); "tension": its size alone."""
  term = env.event_manager.get_term_cfg(event_name).func
  r = term.reading * FORCE_SCALE
  v = r[:, 1:3] if kind == "force" else r[:, 0:1]
  return torch.cat([v, term.side[:, None]], dim=-1)


def add_leash(cfg, force_start: float = 8.0, force_end: float = 60.0, ramp_iters: float = 1000.0,
              play: bool = False, point: tuple = HAND_OFFSET, sensor: str | None = None) -> None:
  """Add the dog to a walking task's config (and the critic's view of it); with sensor ("force" or "tension"), the
  leash sensor's reading as the policy's last observation term."""
  from mjlab.managers.event_manager import EventTermCfg
  from mjlab.managers.observation_manager import ObservationTermCfg

  cfg.events["leash"] = EventTermCfg(
    func=leash_pull,
    mode="step",
    params={
      "asset_cfg": SceneEntityCfg("robot", body_names=("torso",)),
      "force_start": force_end if play else force_start,
      "force_end": force_end,
      "ramp_iters": ramp_iters,
      "slack_s": (1.0, 4.0),
      "rise_s": (0.15, 1.5),
      "hold_s": (1.0, 4.0),
      "fall_s": (0.1, 0.6),
      "lunge_rate": 0.3,
      "lunge_s": (0.1, 0.3),
      "lunge_gain": (0.3, 1.0),
      "ahead_share": 0.65,
      "ahead_deg": 60.0,
      "elevation_deg": (-5.0, 20.0),
      "drift": 0.5,
      "point": tuple(point),
      "sensor": sensor is not None,
    },
  )
  cfg.observations["critic"].terms["leash"] = ObservationTermCfg(func=leash_obs, params={"event_name": "leash"})
  if sensor is not None:
    assert sensor in SENSOR_DIMS, sensor
    cfg.observations["actor"].terms["leash_sensor"] = ObservationTermCfg(
      func=leash_sensor_obs, params={"event_name": "leash", "kind": sensor})
