"""Measure achieved forward speed and step cadence of a trained policy."""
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
device = "cuda:0" if torch.cuda.is_available() else "cpu"
env_cfg = load_env_cfg(task, play=True); env_cfg.scene.num_envs = 64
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

# Force a steady max-forward command on the twist term.
cmd = env.unwrapped.command_manager.get_term("twist")
obs, _ = env.reset()
dt = env_cfg.sim.mujoco.timestep * env_cfg.decimation
robot = env.unwrapped.scene["robot"]
speeds = []
for _ in range(400):
    cmd.command[:, 0] = CMD_X; cmd.command[:, 1] = 0.0; cmd.command[:, 2] = 0.0
    with torch.inference_mode(): a = policy(obs)
    obs, _, _, _ = env.step(a)
    v = robot.data.root_link_lin_vel_b[:, 0]  # forward body vel
    speeds.append(float(v.mean().item()))
env.close()
sp = np.array(speeds[50:])  # drop startup
h = 0.276  # torso-origin standing height
print(f"commanded forward: {CMD_X} m/s")
print(f"achieved forward:  {sp.mean():.3f} m/s  (±{sp.std():.3f})")
print(f"= {sp.mean()*3.6:.2f} km/h = {sp.mean()*2.237:.2f} mph")
print(f"in body-heights/sec: {sp.mean()/0.49:.2f}  (human ~0.8 at normal walk)")
