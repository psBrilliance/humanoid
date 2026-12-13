"""Check the mirror map in src/humanoid/tasks/symmetry.py, and measure how
lopsided a trained policy is.

Usage:
  ./sim/run python scripts/check_mirror.py <TASK> <checkpoint.pt>

1. mirror(mirror(x)) == x for actor obs, critic obs and joint vectors.
2. Drives 256 robots with random forward/sideways/turn commands, then compares
   policy(mirror(obs)) with mirror(policy(obs)) -- RMS in action units. The
   correct mirror map should fit best among plausible sign variants; the value
   itself measures the policy's left/right asymmetry. Reference (2026-11-20):
   the lopsided Gait2 walk scored 0.198 against a typical action size of 0.573.
"""

import sys
from dataclasses import asdict

import torch
from tensordict import TensorDict

import humanoid.tasks.symmetry as S
import mjlab.tasks  # noqa: F401  (populate registry)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

task, ckpt = sys.argv[1], sys.argv[2]

for f, n in ((S.mirror_actor_obs, S.ACTOR_DIM), (S.mirror_critic_obs, S.CRITIC_DIM), (S.mirror_joints, 12)):
  x = torch.randn(1000, n)
  assert torch.allclose(f(f(x)), x), f.__name__
print("1) mirror(mirror(x)) == x: OK")

cfg = load_env_cfg(task, play=True)
cfg.scene.num_envs = 256
tw = cfg.commands["twist"]
tw.rel_standing_envs = 0.0
tw.rel_heading_envs = 0.0
ac = load_rl_cfg(task)
env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device="cuda:0"), clip_actions=ac.clip_actions)
runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(ac), device="cuda:0")
runner.load(ckpt, load_cfg={"actor": True}, strict=True, map_location="cuda:0")
policy = runner.get_inference_policy(device="cuda:0")
cmd = env.unwrapped.command_manager.get_term("twist")
g = torch.Generator(device="cuda:0").manual_seed(0)
c = torch.stack(
  [
    torch.rand(256, device="cuda:0", generator=g) * 0.6,
    (torch.rand(256, device="cuda:0", generator=g) - 0.5) * 0.3,
    (torch.rand(256, device="cuda:0", generator=g) - 0.5) * 1.6,
  ],
  dim=1,
)
obs, _ = env.reset()
O, A = [], []
for i in range(300):
  cmd.command[:] = c
  with torch.inference_mode():
    a = policy(obs)
  if i >= 100:
    O.append(obs["actor"].clone())
    A.append(a.clone())
  obs, _, _, _ = env.step(a)
env.close()
O, A = torch.cat(O), torch.cat(A)


def asymmetry(sign6) -> float:
  saved = S._SIGN[:]
  S._SIGN[:] = list(sign6) * 2
  try:
    with torch.inference_mode():
      mo = S.mirror_actor_obs(O)
      td = TensorDict({"actor": mo, "critic": torch.zeros(mo.shape[0], S.CRITIC_DIM, device=mo.device)}, batch_size=[mo.shape[0]])
      return (policy(td) - S.mirror_joints(A)).pow(2).mean().sqrt().item()
  finally:
    S._SIGN[:] = saved


print(f"2) asymmetry, RMS action units (typical action size {A.pow(2).mean().sqrt().item():.3f}):")
for name, sign in {
  "mirror map in symmetry.py": S._SIGN[:6],
  "no sign flips": [1, 1, 1, 1, 1, 1],
  "flip pitch joints instead": [1, 1, -1, -1, -1, 1],
  "forget ankle roll": [-1, -1, 1, 1, 1, 1],
}.items():
  print(f"   {name:28s} {asymmetry(sign):.4f}")
