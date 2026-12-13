"""Measure actuator torque demand of a trained policy while walking.

The go/no-go number for the QDD build: if the policy saturates the modelled
peak torque to walk, the real motor is too weak (go bigger gear ratio or motor).
If it walks with headroom, the cheap 5010 is enough.

Usage:
  ./sim/run python scripts/torque_check.py <TASK> <checkpoint.pt>
"""
import sys
from pathlib import Path
from dataclasses import asdict
import numpy as np, torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
import mjlab.tasks  # noqa

task, ckpt = sys.argv[1], Path(sys.argv[2])
CMD_X = float(sys.argv[3]) if len(sys.argv) > 3 else 0.35
LIMIT = float(sys.argv[4]) if len(sys.argv) > 4 else 5.6  # modelled peak torque, N*m
CONT = float(sys.argv[5]) if len(sys.argv) > 5 else None  # continuous (thermal) rating, N*m
device = "cuda:0" if torch.cuda.is_available() else "cpu"
env_cfg = load_env_cfg(task, play=True); env_cfg.scene.num_envs = 256
# Drive every robot straight at the commanded speed: play mode otherwise parks
# 10% of robots on "stand" and steers 30% toward random headings every step.
_tw = env_cfg.commands["twist"]
_tw.rel_heading_envs = 0.0; _tw.rel_standing_envs = 0.0
agent_cfg = load_rl_cfg(task)
env = ManagerBasedRlEnv(cfg=env_cfg, device=device, render_mode=None)
env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=device)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
policy = runner.get_inference_policy(device=device)

robot = env.unwrapped.scene["robot"]
cmd = env.unwrapped.command_manager.get_term("twist")
names = list(robot.joint_names)
# actuator_force is in ACTUATOR order, which differs from joint order when the joints use several actuator
# groups (leg D: hips + knees first, then the ankles); read each joint's own actuator (2026-11-30 fix).
_act = list(robot.actuator_names)
ACT = [_act.index(n) for n in names]

obs, _ = env.reset()
peak = torch.zeros(len(names), device=device)
acc = torch.zeros(len(names), device=device)
acc_sq = torch.zeros(len(names), device=device)  # heating ~ I^2 R -> RMS torque
n = 0
for i in range(600):
    # steady brisk forward walk command
    cmd.command[:, 0] = CMD_X; cmd.command[:, 1] = 0.0; cmd.command[:, 2] = 0.0
    with torch.inference_mode(): a = policy(obs)
    obs, _, _, _ = env.step(a)
    if i < 100:  # drop startup
        continue
    tau = robot.data.actuator_force[:, ACT].abs()  # (num_envs, num_joints), joint order
    peak = torch.maximum(peak, tau.max(dim=0).values)
    acc += tau.mean(dim=0)
    acc_sq += tau.square().mean(dim=0)
    n += 1
env.close()

peak = peak.cpu().numpy(); mean = (acc / n).cpu().numpy()
rms = (acc_sq / n).sqrt().cpu().numpy()
print(f"command {CMD_X} m/s, torque cap {LIMIT} N*m")
cont_hdr = f"{'rms %cont':>11}" if CONT else ""
print(f"{'joint':<24}{'mean Nm':>9}{'rms Nm':>9}{'peak Nm':>9}{'peak %cap':>11}" + cont_hdr)
order = np.argsort(peak)[::-1]
for j in order:
    cont_col = f"{100*rms[j]/CONT:>10.0f}%" if CONT else ""
    print(f"{names[j]:<24}{mean[j]:>9.2f}{rms[j]:>9.2f}{peak[j]:>9.2f}{100*peak[j]/LIMIT:>10.0f}%" + cont_col)
print("-"*45)
print(f"worst joint peak: {peak.max():.2f} Nm = {100*peak.max()/LIMIT:.0f}% of the {LIMIT} Nm cap")
print(f"mean over all joints: {mean.mean():.2f} Nm")
if CONT:
    j = int(np.argmax(rms))
    print(f"hottest joint (RMS): {names[j]} {rms[j]:.2f} Nm = {100*rms[j]/CONT:.0f}% of the {CONT} Nm continuous rating")
