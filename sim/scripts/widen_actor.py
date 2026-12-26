"""Give a trained walk new inputs (a leash sensor) without changing what it does: a checkpoint to fine-tune from.

The new inputs go after the old ones (the task appends its sensor term to the actor's observations). Their first-layer
weights start at zero, so the widened walk acts exactly as before until training finds a use for them; the
normaliser gets a fixed mean 0 and the given spread for each (its running stats are frozen: onnx_to_checkpoint.py), and
Adam's moments are padded with zeros, so the optimiser and its learning rate carry on. The env step counter goes back
to 0, so the new task's pull curriculum starts at its beginning (resuming restores the counter: mjlab rl/runner.py).
With no new inputs it only resets the counter (the control run). --std sets the action noise to start from: a walk
fine-tuned with no entropy bonus ends near-deterministic (round 2: 0.005), too little exploration to learn a new input.

  ./sim/run python scripts/widen_actor.py SRC.pt RUN_DIR [--scale 0.4 0.4 1.0] [--std 0.05]
      -> RUN_DIR/model_<same iteration>.pt (RUN_DIR under logs/rsl_rl/<experiment>/); then
  ./sim/run train TASK --agent.resume True --agent.load-run RUN_DIR_NAME --agent.load-checkpoint model_<it>.pt
"""

import argparse
from pathlib import Path

import torch

FIRST = "mlp.0.weight"


def forward(sd: dict, obs: torch.Tensor) -> torch.Tensor:
  x = (obs - sd["obs_normalizer._mean"]) / (sd["obs_normalizer._std"] + 1e-2)
  layers = sorted({int(k.split(".")[1]) for k in sd if k.startswith("mlp.") and k.endswith(".weight")})
  for i, li in enumerate(layers):
    x = x @ sd[f"mlp.{li}.weight"].T + sd[f"mlp.{li}.bias"]
    if i < len(layers) - 1:
      x = torch.nn.functional.elu(x)
  return x


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("src", type=Path)
  ap.add_argument("run_dir", type=Path)
  ap.add_argument("--scale", type=float, nargs="*", default=[], help="normaliser spread of each new input")
  ap.add_argument("--std", type=float, default=None, help="starting action noise (default: keep the checkpoint's)")
  args = ap.parse_args()
  ck = torch.load(args.src, map_location="cpu", weights_only=False)
  old = {k: v.clone() for k, v in ck["actor_state_dict"].items()}
  a = ck["actor_state_dict"]
  n0, k = a[FIRST].shape[1], len(args.scale)
  if k:
    w = a[FIRST]
    a[FIRST] = torch.cat([w, torch.zeros(w.shape[0], k, dtype=w.dtype)], dim=1)
    s = torch.tensor([args.scale], dtype=a["obs_normalizer._std"].dtype)
    a["obs_normalizer._mean"] = torch.cat([a["obs_normalizer._mean"], torch.zeros_like(s)], dim=1)
    a["obs_normalizer._std"] = torch.cat([a["obs_normalizer._std"], s], dim=1)
    a["obs_normalizer._var"] = torch.cat([a["obs_normalizer._var"], s**2], dim=1)
    # Adam's state for the first actor layer: the one parameter shaped like the old weight
    st = [v for v in ck["optimizer_state_dict"]["state"].values() if v["exp_avg"].shape == w.shape]
    assert len(st) == 1, f"{len(st)} optimiser entries shaped {tuple(w.shape)}"
    for key in ("exp_avg", "exp_avg_sq"):
      st[0][key] = torch.cat([st[0][key], torch.zeros(w.shape[0], k, dtype=st[0][key].dtype)], dim=1)
  std0 = a["distribution.std_param"].mean().item()
  if args.std is not None:
    a["distribution.std_param"] = torch.full_like(a["distribution.std_param"], args.std)
  ck["infos"] = {**(ck.get("infos") or {}), "env_state": {"common_step_counter": 0},
                 "widened_from": str(args.src), "new_inputs": k}

  # Check: the same actions as before on random observations, whatever the new inputs read.
  g = torch.Generator().manual_seed(0)
  obs = old["obs_normalizer._mean"] + torch.randn(512, n0, generator=g) * old["obs_normalizer._std"]
  extra = torch.randn(512, k, generator=g) * 3.0
  with torch.no_grad():
    err = (forward(a, torch.cat([obs, extra], dim=1)) - forward(old, obs)).abs().max().item()
  print(f"inputs {n0} -> {n0 + k}; widened vs original actions: max |difference| {err:.2e}; action noise "
        f"{std0:.4f} -> {a['distribution.std_param'].mean().item():.4f}")
  assert err < 1e-5, err

  args.run_dir.mkdir(parents=True, exist_ok=True)
  out = args.run_dir / f"model_{ck['iter']}.pt"
  torch.save(ck, out)
  print(f"wrote {out} (iteration {ck['iter']}, env step counter reset to 0)")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
