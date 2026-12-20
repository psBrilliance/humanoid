# Capability layers: from "it walks" to "bring me the hammer"

Written 2026-12-12 from the builder's questions about motion-imitation research (ZEST, SONIC, BeyondMimic) and
NVIDIA GR00T. Claims from the web are marked with where they came from; anything **unverified** was not opened or
tested here.

**Two different "layers" in these docs.** `ARCHITECTURE.md` describes **compute tiers** (which computer runs what:
offboard PC, Jetson, balance computer, microcontrollers, drivers). This file describes **capability layers**
(L1-L4: what the robot can *do*). One capability layer can run on one tier, or several tiers can serve one layer.

## The map

| Layer | Job | Rate | Built with | Needs | Runs on (compute tier) | Status |
|---|---|---|---|---|---|---|
| **L1** Reflexes | Stay upright, walk, follow a velocity command | 50 Hz | an RL policy trained in `sim/` (mjlab) | IMU, 12 motors | balance computer | leg D walks in the air on the bench; IMU, pelvis, second leg pending |
| **L2** Whole-body coordination | Keep balance while the arms move; follow whole-body motions | 50 Hz | a whole-body motion-tracking policy (BeyondMimic-style) | arms, hands | balance computer | not started (no arms yet). Legs-only: the velocity-command policy already is the simple version |
| **L3** Navigation + perception | Map, know where it is, plan a route, avoid obstacles, recognise things | 10-30 Hz | ROS 2, slam_toolbox, Nav2, depth + a detector | lidar, stereo camera, IMU | Jetson | not started; plan in `LAYER3_PLAN.md` |
| **L4a** Voice + task steps | Hear a request, pick the steps ("go to the kitchen") | ~1 s | speech-to-text + a small local language model calling a fixed set of tools | microphone | Jetson (speech) + PC or Jetson (model) | not started; plan in `LAYER3_PLAN.md` P6 |
| **L4b** Manipulation brain | Hand-eye work: reach, grasp, hand over | 10-40 Hz | a vision-language-action model (GR00T) fine-tuned on the builder's demonstrations | arms, hands, a 16 GB+ GPU | offboard PC, or a bigger Jetson | deferred until arms exist |

### Example: "take the hammer off the bench and bring it to me"
1. Voice (L4a) turns the request into steps. 2. Perception (L3) finds the bench and the hammer. 3. Navigation (L3)
sends velocity commands to the walking policy (L1), the same commands the gamepad sends today. 4. At the bench,
the manipulation brain (L4b) drives the arm and hand while the whole-body policy (L2) keeps the legs balanced.
5. Navigation walks back and finds the builder. **Today only step 3's receiving end (L1) exists, in part.**

### The connections between layers (the contract that lets us build them separately)

| From -> to | What passes | Notes |
|---|---|---|
| L3 -> L1 | velocity command `(vx, vy, wz)` | the same channel the gamepad uses; the gamepad stays the override and the emergency stop; speed cap ~0.45 m/s |
| L4a -> L3 | named goals: `go_to(place)`, `find(object)`, `follow_me`, `stop`, `status` | "stop" never passes through a language model (`ARCHITECTURE.md`: it goes straight to the reflex layer) |
| L4b -> L2 | arm and hand targets | only once arms exist |
| L1 -> the motors | joint targets over CAN | the walking policy, 50 Hz, with the 200 Hz stream in the leg programs (`pi/`) |
| failure | each layer's failure never stops the one below it standing | watchdog rules in `ARCHITECTURE.md` |

## Plain-language glossary

- **Policy:** a small neural network used as a reflex. Every 20 ms it takes what the robot senses (joint angles and
  speeds, body tilt from the IMU, the command, where it is in the step) and outputs a target for every motor. It is
  not a script: if the robot is pushed, the inputs change and so do the outputs. The current best walk
  (`Humanoid-V3-RS01-Gait4-C`) exports to a ~450 KB ONNX file (about 100,000 numbers). **It runs on a CPU; the GPU is
  only for training.** (The Pi 3B has not been timed on it.) For scale, GR00T N1.7 has 3 billion parameters.
- **Reward:** the score the simulator gives while thousands of simulated robots try; the network is adjusted toward
  higher scores. Today's walk uses a hand-written gait clock and rewards (`sim/src/humanoid/tasks/gait.py`).
- **Reference motion / motion tracking:** instead of writing rewards for each skill, give the simulator a motion to
  copy (human mocap, video, animation); the reward is "match it while staying balanced". Same kind of policy, different
  way of teaching it. New skills mean new clips instead of new reward design.
- **VLA (vision-language-action):** a big model taking camera images + text + joint state and outputting actions.
  Sits above the motion policies.
- **Sim-to-real:** a policy only handles situations like its training; it needs an accurate robot model. The bench
  measurements (motor friction, inertia, leg weights, timing) are this work.

## The motion-imitation family

| Name | What | Open? | Fit for this robot |
|---|---|---|---|
| **ZEST** | Boston Dynamics + RAI Institute; RL from mocap, video or animation to Atlas, G1, Spot; ~10 h on one NVIDIA L4 per policy; demos on flat ground | Paper only; no public code found | Shows the idea; not usable directly |
| **BeyondMimic** | Open framework: track human motion clips, then (second stage) distill policies into one steerable model | Yes (code on GitHub) | **`mjlab` already ships a re-implementation** (`sim/.venv/.../mjlab/tasks/tracking`, G1 config only): the practical start |
| **SONIC** (NVIDIA GEAR, part of GR00T-WholeBodyControl) | one 42M-parameter network trained on 100M+ motion frames (up to 128 GPUs in the paper), G1 checkpoints released; **training code released with a "Training on New Embodiments" guide and an H2 example**; Isaac Lab, not mjlab | Yes | Approach fits; scale and Isaac Lab on a 16 GB card under WSL do not. Hardware needs of its training not checked |
| wbc-mjlab, GMTrack, MOSAIC, MultiModalWBC | third-party "one policy, any motion" tracking projects (mjlab or Isaac Lab); wbc-mjlab takes a robot from MJCF/URDF | Yes | **Found by search, not opened or tested.** wbc-mjlab is the closest match; all are written for full-body humanoids (this robot is legs only) |
| **GMR** (General Motion Retargeting) | converts human motion to a robot's skeleton | Yes | needed to retarget clips to leg C proportions |

**What these do not remove:** the simulator, an accurate robot model, and stepwise validation on the bench. They remove
the per-skill reward design.

### A collection of skills (L1 / L2)
1. **Mode switch over small policies (start here).** One policy file per skill (walk, stairs, get up...), a small program
   chooses by mode (limp / stand / walk already planned). Hand-overs go through a stable pose (standing) so every skill
   starts and ends there; hand-overs are where falls happen.
2. **One multi-clip tracking policy** (SONIC / wbc-mjlab idea): new skills are clips, not policies. Unproven at this
   robot's scale.
3. **Train experts, then distill into one** (BeyondMimic's second stage): later.

**Experiment to run after the legs stand (sim only, needs the builder's go for any training):** retarget one human
walking clip to leg C (legs only, GMR), train it with mjlab's tracking task, and compare with Gait4-C (evenness, motor
heating, push robustness). If it matches, try wbc-mjlab for several clips and a stair clip. **Fixed 2026-12-15:** the
training sim's leg was ~0.5 kg light (its knee load 13% light, not half as first thought: that was the bench rig's own
guess); the weighed leg is task `Humanoid-V3-RS01-Gait4-Dw` (`sim/scripts/leg_weight_check.py`). Tracking policies are
sensitive to this: train them on it.

## What GR00T is, and is not
- **Is:** NVIDIA's open vision-language-action model (N1.7: 3B parameters; a Cosmos-Reason2-2B backbone built on
  Qwen3-VL, an action head that denoises continuous actions). Code Apache 2.0; weights under the NVIDIA Open Model
  License; the Cosmos-Reason2 backbone is a gated download. Inputs: camera video, robot joint state, a text
  instruction. Output: chunks of arm / hand actions. Pretrained on a mix of robots and 20K hours of human video; a
  `NEW_EMBODIMENT` path exists (its worked example is a small arm).
- **Is not:** a walking or balance controller (that is L1/L2; NVIDIA's own humanoid setup puts a whole-body controller,
  SONIC, under it); a route planner; a chat assistant; plug-and-play on a new body; free of demonstrations; usable
  with the lidar (it takes cameras). The pretrained SONIC checkpoints are G1-only.
- **Hardware per NVIDIA's repo:** inference on a GPU with 16 GB+ (so not the 8 GB Orin Nano; the desktop's 4060 Ti 16 GB
  could, off the robot); fine-tuning 40 GB+ (rent a GPU for hours). Speed: ~28 Hz on a Jetson AGX Thor, ~40 Hz on an
  RTX PRO 6000 (no Orin figure given). Fine-tuning needs demonstrations in LeRobot v2 format; no minimum count stated.
- **So it is L4b, after arms exist.** It does not fill the navigation gap (L3); established software does.

## Ready-made versus ours to train

| Layer | Ready-made? | What is still ours |
|---|---|---|
| L3 map, route, obstacles | **Yes** (ROS 2, slam_toolbox, Nav2): no training | install, configure, calibrate, tune on the platform |
| L3 object recognition | **Yes** (pretrained detectors) | fine-tune for odd objects (a hammer is not a standard class) |
| L4a voice + steps | **Yes** (Whisper-class speech-to-text, a small local model with a tool schema) | the tool set, a test set, picking the model |
| L4b hands | **Mostly** (GR00T pretrained) | demonstrations on this robot, fine-tune, arms and hands |
| L1, L2 body | **No** | the sim, the policies, the bench validation: this repo |

## Order of work
1. Legs on the real robot (IMU, pelvis, second leg, hanging, then standing). Everything above sits on this.
2. Layer 3 on a wheeled rover in parallel (no legs needed): `LAYER3_PLAN.md`.
3. Voice -> action on the rover (L4a), fully local.
4. Skill-learning experiment (BeyondMimic -> wbc-mjlab), sim only, after the legs stand and the sim masses are fixed.
5. Arms and hands -> L2 whole-body policy -> L4b GR00T.

## Sources
- ZEST: [Science Robotics](https://www.science.org/doi/10.1126/scirobotics.aec7695), [arXiv 2602.00401](https://arxiv.org/abs/2602.00401)
- SONIC: [paper](https://arxiv.org/html/2511.07820), [GR00T-WholeBodyControl repo](https://github.com/NVlabs/GR00T-WholeBodyControl), [docs](https://nvlabs.github.io/GR00T-WholeBodyControl/), [checkpoints](https://huggingface.co/nvidia/GEAR-SONIC)
- GR00T: [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T), [backbone notes](https://deepwiki.com/NVIDIA/Isaac-GR00T/4.2-vision-language-backbone), [NVIDIA blog](https://developer.nvidia.com/blog/develop-humanoid-robot-policies-end-to-end-with-nvidia-isaac-gr00t/)
- BeyondMimic: [project page](https://beyondmimic.github.io/); mjlab: [github.com/mujocolab/mjlab](https://github.com/mujocolab/mjlab)
- Found by search, not tested: [wbc-mjlab](https://github.com/wbc-mjlab/wbc-mjlab), [GMTrack](https://github.com/OpenLegged/GMTrack), [MOSAIC](https://github.com/BAAI-Humanoid/MOSAIC)
