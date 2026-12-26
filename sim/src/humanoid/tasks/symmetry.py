"""Left/right mirror symmetry for the V2 walking policy.

Every training mini-batch is augmented with its mirror image (legs swapped,
sideways quantities negated), so the policy can't settle into a favourite leg
-- the fix for the right-leading "limp" in the Gait2 walk. Method: Mittal et
al., "Symmetry Considerations for Learning Task Symmetric Robot Policies"
(ICRA 2024), via rsl_rl's built-in Symmetry extension.

Layouts and joint-axis signs were READ FROM THE BUILT ENV (2026-11-20), not
assumed:
  actor (47):  base_ang_vel[0:3] projected_gravity[3:6] joint_pos[6:18]
               joint_vel[18:30] actions[30:42] command[42:45] gait_phase[45:47]
  critic (62): base_lin_vel[0:3] base_ang_vel[3:6] projected_gravity[6:9]
               joint_pos[9:21] joint_vel[21:33] actions[33:45] command[45:48]
               foot_height[48:50] foot_air_time[50:52] foot_contact[52:54]
               foot_contact_forces[54:60] gait_phase[60:62]
  joints: left yaw, roll, pitch, knee, ankle_pitch, ankle_roll, then the same
  six on the right. Both legs use identical world axes (z, x, y, y, y, x), so
  the mirror swaps legs, negates yaw / hip roll / ankle roll and keeps the
  pitch joints. The standing pose is mirror-symmetric and the action scale is
  uniform (0.25), so offsets, velocities and actions all mirror the same way.

Mirror of the reflection y -> -y in the body frame:
  angular velocity (wx, wy, wz) -> (-wx, wy, -wz)
  gravity / linear velocity    (x, y, z)    -> (x, -y, z)
  command (vx, vy, wz)         -> (vx, -vy, -wz)
  gait phase: the legs swap, i.e. the clock shifts half a cycle -> (sin, cos) negate
Approximation (critic only, never on the robot): foot contact forces are
world-frame, so swapping feet and negating y is exact only at zero heading.
"""

from __future__ import annotations

import torch

from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner

ACTOR_DIM, CRITIC_DIM = 47, 62
LEASH_DIM = 4  # critic only, leash tasks (tasks/leash.py): the pull in the yaw frame (x, y, z), then which hand
# actor, leash-sensor tasks: the sensor's reading after the 47 (tasks/leash.py SENSOR_DIMS): "tension" (2): the
# tension, which side; "force" (3): the horizontal pull x, y (torso frame), which side
SENSOR_SIGNS = {2: [1, -1], 3: [1, -1, -1]}
_PERM = list(range(6, 12)) + list(range(0, 6))  # swap left/right legs
_SIGN = [-1.0, -1.0, 1.0, 1.0, 1.0, -1.0] * 2  # yaw, roll, pitch, knee, ankle pitch, ankle roll


def _signs(x: torch.Tensor, s) -> torch.Tensor:
  return x * torch.tensor(s, device=x.device, dtype=x.dtype)


def mirror_joints(x: torch.Tensor) -> torch.Tensor:
  """Mirror a [..., 12] joint-space tensor (positions, velocities or actions)."""
  return _signs(x[..., _PERM], _SIGN)


def mirror_actor_obs(o: torch.Tensor) -> torch.Tensor:
  extra = o.shape[-1] - ACTOR_DIM
  assert extra == 0 or extra in SENSOR_SIGNS, o.shape
  m = o.clone()
  if extra:  # the leash sensor: the pull reflects (y negated), the other side
    m[..., ACTOR_DIM:] = _signs(o[..., ACTOR_DIM:], SENSOR_SIGNS[extra])
  m[..., 0:3] = _signs(o[..., 0:3], [-1, 1, -1])  # gyro
  m[..., 3:6] = _signs(o[..., 3:6], [1, -1, 1])  # gravity direction
  m[..., 6:18] = mirror_joints(o[..., 6:18])
  m[..., 18:30] = mirror_joints(o[..., 18:30])
  m[..., 30:42] = mirror_joints(o[..., 30:42])
  m[..., 42:45] = _signs(o[..., 42:45], [1, -1, -1])  # command
  m[..., 45:47] = -o[..., 45:47]  # gait clock, half a cycle on
  return m


def mirror_critic_obs(o: torch.Tensor) -> torch.Tensor:
  assert o.shape[-1] in (CRITIC_DIM, CRITIC_DIM + LEASH_DIM), o.shape
  m = o.clone()
  if o.shape[-1] == CRITIC_DIM + LEASH_DIM:  # the leash: the pull reflects (y negated), the other hand holds it
    m[..., 62:65] = _signs(o[..., 62:65], [1, -1, 1])
    m[..., 65] = -o[..., 65]
  m[..., 0:3] = _signs(o[..., 0:3], [1, -1, 1])  # body linear velocity
  m[..., 3:6] = _signs(o[..., 3:6], [-1, 1, -1])
  m[..., 6:9] = _signs(o[..., 6:9], [1, -1, 1])
  m[..., 9:21] = mirror_joints(o[..., 9:21])
  m[..., 21:33] = mirror_joints(o[..., 21:33])
  m[..., 33:45] = mirror_joints(o[..., 33:45])
  m[..., 45:48] = _signs(o[..., 45:48], [1, -1, -1])
  for a in (48, 50, 52):  # foot height, air time, contact: swap the two feet
    m[..., a] = o[..., a + 1]
    m[..., a + 1] = o[..., a]
  f = o[..., 54:60]  # [f0x f0y f0z f1x f1y f1z] under an odd log transform
  m[..., 54:57] = _signs(f[..., 3:6], [1, -1, 1])
  m[..., 57:60] = _signs(f[..., 0:3], [1, -1, 1])
  m[..., 60:62] = -o[..., 60:62]
  return m


_MIRRORS = {"actor": mirror_actor_obs, "critic": mirror_critic_obs}


def mirror_obs_actions(env=None, obs=None, actions=None):
  """rsl_rl data_augmentation_func: return [original; mirrored] along the batch."""
  obs_aug = None
  if obs is not None:
    mirrored = obs.clone()
    for key in obs.keys():
      if key not in _MIRRORS:
        raise KeyError(f"no mirror defined for observation group {key!r}")
      mirrored[key] = _MIRRORS[key](obs[key])
    obs_aug = torch.cat([obs, mirrored], dim=0)
  act_aug = None
  if actions is not None:
    act_aug = torch.cat([actions, mirror_joints(actions)], dim=0)
  return obs_aug, act_aug


MIRROR_LOSS_COEFF = 20.0


class SymmetricVelocityRunner(VelocityOnPolicyRunner):
  """Velocity runner with a mirror loss: penalize the policy when its response to
  a mirrored situation differs from the mirror of its normal response.

  NOT data augmentation: tried first (2026-11-20, run rs01_gait3_sym) on a
  fine-tune of the lopsided Gait2 policy and it destabilized training -- the
  near-deterministic (std ~0.03), 35%-asymmetric policy finds its own mirrored
  actions wildly improbable, so PPO's importance ratios blew up (surrogate loss
  ~100x, action noise doubled, symmetry got worse). Augmentation suits training
  from scratch; the mirror loss is a plain supervised term with no ratios.
  """

  def __init__(self, env, train_cfg: dict, log_dir: str | None = None, device: str = "cpu") -> None:
    train_cfg["algorithm"]["symmetry_cfg"] = {
      "data_augmentation_func": mirror_obs_actions,
      "use_data_augmentation": False,
      "use_mirror_loss": True,
      "mirror_loss_coeff": MIRROR_LOSS_COEFF,
    }
    super().__init__(env, train_cfg, log_dir, device)


class SymmetricAugmentRunner(VelocityOnPolicyRunner):
  """For training FROM SCRATCH (2026-11-30, leg D): every mini-batch is augmented with its mirror image
  (as the module docstring describes) plus the mirror loss, so a one-sided habit never forms. Leg D's
  Gait-D walk, trained without either, kept a lopsided load (right hip pitch / knee doing far more work)
  that the mirror-loss fine-tune (Gait3-D) only softened."""

  def __init__(self, env, train_cfg: dict, log_dir: str | None = None, device: str = "cpu") -> None:
    train_cfg["algorithm"]["symmetry_cfg"] = {
      "data_augmentation_func": mirror_obs_actions,
      "use_data_augmentation": True,
      "use_mirror_loss": True,
      "mirror_loss_coeff": MIRROR_LOSS_COEFF,
    }
    super().__init__(env, train_cfg, log_dir, device)


class WarmStartRunner(SymmetricVelocityRunner):
  """For a fine-tune whose starting checkpoint has a trained actor but a fresh critic (one rebuilt from an exported
  .onnx policy: scripts/onnx_to_checkpoint.py; the .pt files stay on the PC that trained them). For the first
  FREEZE_ITERS updates only the critic learns (the actor's weights and action noise are frozen), so a critic that
  knows nothing yet can't wreck the walk; then everything trains, the learning rate restarting low."""

  FREEZE_ITERS = 100
  UNFREEZE_LR = 1e-4

  def __init__(self, env, train_cfg: dict, log_dir: str | None = None, device: str = "cpu") -> None:
    super().__init__(env, train_cfg, log_dir, device)
    self._updates = 0
    update = self.alg.update

    def gated_update(*args, **kwargs):
      frozen = self._updates < self.FREEZE_ITERS
      if self._updates == self.FREEZE_ITERS:
        self.alg.learning_rate = self.UNFREEZE_LR
        for g in self.alg.optimizer.param_groups:
          g["lr"] = self.UNFREEZE_LR
      for prm in self.alg._raw_actor.parameters():
        prm.requires_grad_(not frozen)
      self._updates += 1
      return update(*args, **kwargs)

    self.alg.update = gated_update
