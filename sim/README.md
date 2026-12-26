# sim/ — the simulator

The robot learns to walk here, in a physics simulator, before anything moves on the bench.

**How it works:** `src/humanoid/v1/` describes the robot as numbers (leg lengths, masses, motors, joint limits) and turns
them into a MuJoCo model. `src/humanoid/tasks/` is the training setup: the walking reward, the gait clock, left/right
mirror symmetry and the list of tasks (one per robot version / training recipe). Training is mjlab + PPO on the GPU,
4096 robots at a time; each run saves checkpoints in `logs/rsl_rl/`. The scripts then measure a trained walk (gait,
torque, joint ranges, ankle loads), render videos and export a stride for the bench.

**Run everything through `./sim/run`** (from the repo root, or `./run` in here). It carries a WSL2 CUDA fix and always
works inside `sim/`, so the paths below are relative to this folder.

```bash
./sim/run list-envs                                    # the tasks
./sim/run train <TASK> --agent.run-name <name> --agent.logger tensorboard     # full run: ask the builder first
./sim/run python scripts/watch_training.py logs/console/<run>.txt             # one line per milestone
./sim/run python scripts/gait_metrics.py <TASK> <ckpt> 0.4    # steps, lift, cadence, left/right evenness
./sim/run python scripts/torque_check.py <TASK> <ckpt> 0.4 17.0 6.0
./sim/run python scripts/render.py <TASK> <ckpt> [videos/out.mp4] 600 0.4     # side-view video
./sim/run python scripts/check_model_symmetry.py      # after any change to the robot's numbers
./sim/run python scripts/leg_weight_check.py         # leg D's weight in the sim vs the bench's weighings
./sim/run python -m humanoid.v1.mjcf                   # mass/height summary, writes build/v1.xml
./sim/run python scripts/finger_compare.py             # hands: one finger, five drive designs (CPU, ~40 s)
./sim/run python scripts/hand_compare.py [--mu 0.1]    # hands: the whole hand on a leash handle (CPU, all cores, 5-15 min);
                                                       #   --mu: friction in the cord channels (hand_friction.md: all side by side)
./sim/run python scripts/leash_test.py NAME=<ckpt>[@TASK] ... [--out leash_mount]  # how hard a leash can pull a walk
                                                       #   before it falls (GPU, a few min a walk; a walk with the leash
                                                       #   sensor needs its own task, Leash3F-Dw / Leash3T-Dw)
./sim/run python scripts/leash_video.py "A=<ckpt>" "B=<ckpt>"   # two walks side by side under the same leash pulls (videos/)
./sim/run python scripts/onnx_to_checkpoint.py <TASK> <policy.onnx> <run>   # a trainable checkpoint from a run's .onnx
                                                       #   (the .pt files stay on the PC that trained them); fine-tune
                                                       #   with --agent.resume True --agent.load-run <run> --agent.load-checkpoint model_0.pt
./sim/run python scripts/widen_actor.py <ckpt> logs/rsl_rl/<exp>/<run> --scale 0.4 0.4 1.0   # give a walk new inputs
                                                       #   (the leash sensor) that start with zero weight; resets the
                                                       #   pull curriculum's step counter
```

The current best walk and the full command list: `PLAN.md` → *STATUS* and *How to run things*.

| Folder | What |
|---|---|
| `src/humanoid/v1/` | the robot as numbers (`spec.py`, `layout.py`), the model generator (`mjcf.py`), the motor model |
| `src/humanoid/tasks/` | walking task, gait clock, mirror symmetry, task registry; `leash.py` the dog on a leash (training the walk to brace) and the leash sensor (`docs/LEASH_SENSOR.md`) |
| `src/humanoid/hand/` | the hand sims (plain MuJoCo, no GPU): `finger.py` one finger, its servo and spool models; `hand.py` the whole hand and its tests (`docs/HAND_OPTIONS.md`) |
| `scripts/` | measure, render, compare and export trained walks; `export_stride.py` makes the stride the bench plays |
| `logs/rsl_rl/` | training runs: checkpoints (big, backed up, not in git) + ONNX exports and settings (in git) |
| `logs/console/` | training console logs |
| `data/` | recorded sim data (ankle loads, shove tests) the CAD reads for the ankle design; `data/hand/` the hand comparisons (reports, pictures); `data/leash/` leash-pull tests of the walks |
| `videos/` | rendered walks and hand sims (not in git) |
| `build/` | generated model (`v1.xml`) |

**Tests:** none of its own yet; `scripts/check_model_symmetry.py`, `scripts/leg_weight_check.py --check` and `scripts/stand_check.py` are the sanity checks (`./check sim` runs the first two).

**Connects to:** `cad/` reads `src/humanoid/v1/layout.py` + `spec.py` (stdlib only, never the torch side) and `data/`;
the bench tools in `pi/` play strides exported by `scripts/export_stride.py`; `scripts/bench_fit.py` fits the motor
model from the bench logs in `pi/logs/`.

**Rules:** long training runs need the builder's OK; full runs only (no short ones); never `uv add` here without asking —
this environment (torch cu130 for WSL) is fragile.
