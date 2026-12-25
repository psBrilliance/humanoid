"""Rebuild a trainable checkpoint from an exported .onnx walking policy.

The .pt checkpoints stay on the PC that trained them (git keeps only each run's .onnx and params: .gitignore), so a
fine-tune elsewhere starts from the .onnx: its observation normaliser and MLP are the actor exactly; the critic and
the optimiser start fresh (train with a runner that freezes the actor while the critic warms up: WarmStartRunner in
tasks/symmetry.py). Checks the rebuilt actor against the .onnx on random observations before saving.

  ./sim/run python scripts/onnx_to_checkpoint.py TASK POLICY.onnx RUN_NAME [--std 0.05]
      -> logs/rsl_rl/<the task's experiment>/RUN_NAME/model_0.pt; then
  ./sim/run train TASK --agent.resume True --agent.load-run RUN_NAME --agent.load-checkpoint model_0.pt
"""

import argparse
from dataclasses import asdict
from pathlib import Path

import numpy as np
import onnx
import torch
from onnx import numpy_helper

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
import mjlab.tasks  # noqa: F401

SIM = Path(__file__).resolve().parents[1]
NORM_EPS = 1e-2  # rsl_rl EmpiricalNormalization: (x - mean) / (std + eps); the .onnx folds std + eps together
NORM_COUNT = 10**10  # so the normaliser's running stats barely move during the fine-tune


def onnx_actor(path: Path) -> dict[str, np.ndarray]:
  m = onnx.load(str(path))
  init = {t.name: numpy_helper.to_array(t) for t in m.graph.initializer}
  div = next(n for n in m.graph.node if n.op_type == "Div")
  out = {k: v for k, v in init.items() if k.startswith(("mlp.", "obs_normalizer."))}
  out["obs_normalizer._std"] = init[div.input[1]] - NORM_EPS
  return out


def onnx_forward(w: dict[str, np.ndarray], obs: np.ndarray) -> np.ndarray:
  x = (obs - w["obs_normalizer._mean"]) / (w["obs_normalizer._std"] + NORM_EPS)
  layers = sorted({int(k.split(".")[1]) for k in w if k.startswith("mlp.")})
  for i, li in enumerate(layers):
    x = x @ w[f"mlp.{li}.weight"].T + w[f"mlp.{li}.bias"]
    if i < len(layers) - 1:
      x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))  # ELU
  return x


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("task")
  ap.add_argument("onnx", type=Path)
  ap.add_argument("run_name")
  ap.add_argument("--std", type=float, default=0.05, help="starting action noise (the .onnx has none)")
  args = ap.parse_args()
  device = "cuda:0" if torch.cuda.is_available() else "cpu"

  env_cfg = load_env_cfg(args.task)
  env_cfg.scene.num_envs = 8
  agent = load_rl_cfg(args.task)
  env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=env_cfg, device=device), clip_actions=agent.clip_actions)
  runner = (load_runner_cls(args.task) or MjlabOnPolicyRunner)(env, asdict(agent), device=device)
  actor = runner.alg._raw_actor

  w = onnx_actor(args.onnx)
  sd = actor.state_dict()
  for k, v in w.items():
    assert sd[k].shape == v.shape, (k, sd[k].shape, v.shape)
    sd[k] = torch.as_tensor(v, dtype=sd[k].dtype)
  sd["obs_normalizer._var"] = sd["obs_normalizer._std"] ** 2
  sd["obs_normalizer.count"] = torch.tensor(NORM_COUNT, dtype=torch.long)
  sd["distribution.std_param"] = torch.full_like(sd["distribution.std_param"], args.std)
  actor.load_state_dict(sd, strict=True)

  # Check: the rebuilt actor's mean action matches the .onnx on random observations around the normaliser's means.
  rng = np.random.default_rng(0)
  obs = (w["obs_normalizer._mean"] + rng.normal(size=(256, w["obs_normalizer._mean"].shape[1]))
         * w["obs_normalizer._std"]).astype(np.float32)
  want = onnx_forward(w, obs)
  with torch.inference_mode():  # MLPModel's deterministic path: normaliser, then the MLP
    got = actor.mlp(actor.obs_normalizer(torch.as_tensor(obs, device=device))).cpu().numpy()
  err = float(np.abs(got - want).max())
  print(f"rebuilt actor vs .onnx: max |difference| {err:.2e} over {obs.shape[0]} observations")
  assert err < 1e-4, err

  log_root = SIM / "logs" / "rsl_rl" / agent.experiment_name / args.run_name
  log_root.mkdir(parents=True, exist_ok=True)
  path = log_root / "model_0.pt"
  runner.current_learning_iteration = 0
  runner.save(str(path), infos={"from_onnx": str(args.onnx), "std": args.std})
  print(f"wrote {path}")
  env.close()
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
