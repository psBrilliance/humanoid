# Layer 3 game plan: navigation + perception on a wheeled rover

Written 2026-12-12. Layer 3 is the robot finding out where it is, where things are, and how to get somewhere. The
map of all layers is `CAPABILITY_LAYERS.md`; the Jetson's hardware budget and the watchdog rules are in
`ARCHITECTURE.md`. This is a plan, not a schedule: effort is in work sessions, and every step that runs on hardware
needs the builder's go.

## Why a rover first
Layer 3 needs no legs. A small wheeled base lets the Jetson, lidar, stereo camera, mapping and voice commands all be
built and proven now, while the legs are still being finished. The rover and the biped share one **contract**, so the
work carries over:

- in: `cmd_vel` = velocity command `(vx, vy, wz)` (the biped's gamepad command is the same thing);
- out: `odom` (where it thinks it moved) plus the sensor streams;
- the gamepad stays the override and the emergency stop; "stop" is a keyword straight to the base, never through a
  language model.

## What is on hand (checked 2026-12-12)
| Item | State |
|---|---|
| Jetson Orin Nano Super 8 GB | Ubuntu 24.04, JetPack 7.2.x, CUDA 13.2, TensorRT 11.4, OpenCV 4.8. **No ROS, no Isaac ROS, no PyTorch; Docker is not usable.** Runs from the 256 GB card. Decision on record: no CAN on the Jetson, AI only |
| RPLIDAR C1 (2D) | tested on the Jetson, 10 Hz, 360 degrees (`jetson/README.md`) |
| MMlove stereo camera | both eyes in one MJPEG frame, 2560x720 at 60 fps; calibrated 2026-12-06 (`vision/README.md`, `vision/calib/`) |
| IMU (BNO085-class) | arrives Sun Dec 13, bought for the biped; the rover needs its own or has to borrow it |
| PS5 DualSense | dedicated to the biped; the same pad can drive the rover |
| Desktop PC | RTX 4060 Ti 16 GB, WSL **Ubuntu 22.04** (so ROS 2 Humble there; Jetson's 24.04 takes Jazzy) |

## Phases
Each phase has a "done when" test so it is clear when to stop. Sizes are rough work sessions.

### P0. Learn Nav2 in a simulator (PC only, no hardware; ~1-2 sessions)
ROS 2 Humble in WSL and the standard Nav2 TurtleBot3 simulation tutorial: build a map, set a goal, watch it plan and
re-plan. **Done when** the simulated robot drives to a goal clicked in RViz. Risk: Humble here, Jazzy on the Jetson;
fine for learning, a mixed-distro network between the PC and the Jetson is untested (use the Jetson alone or a matching
install for real work).

### P1. ROS 2 on the Jetson with the lidar (~1 session)
Install ROS 2 Jazzy (apt, `ros-base`) and Slamtec's ROS 2 lidar driver (build from source or apt, whichever works).
Check first: Jazzy arm64 packages on this JetPack, the driver building, and viewing the scan from the PC (RViz or
Foxglove). **Done when** a live `/scan` plots on the PC. This adds a lot of packages to the Jetson's system: the
builder's go first.

### P2. The rover base, built from scratch (~3-5 sessions including research)

> **Started 2026-12-13: `rover/`** (README, DESIGN, PROTOCOL). The builder chose option (a): a printed 2-wheel
> differential drive, with the builder's Arduino Mega 2560 driving the wheels over USB serial and the Uno as a bench jig. The
> ideas came from linorobot2, 3D-Printed-ROS-SLAM-Robot, lidarbot and andino. R0-R2 are done with no hardware: the
> protocol, the Jetson-side `DriveBase` (`set_velocity(vx, vy, wz)`, `odometry()`), and the firmware, which builds
> for both boards and whose logic is tested on the PC against simulated motors (`./check rover`). Next is bench
> bring-up (R3), then the motors and the chassis (R4). The comparison below is kept for the record.
The builder wants something that maps well and navigates easily, and is happy to research a few options. Start with a
short comparison, then pick one:

| Option | What | Good | Watch for |
|---|---|---|---|
| (a) 2-wheel differential drive | encoder gear motors, motor driver, a small microcontroller bridging `cmd_vel` and wheel odometry (micro-ROS or a serial bridge) | simplest; reliable wheel odometry; Nav2's default model | no sideways motion (the biped has `vy`) |
| (b) the same with brushless hub or gear motors and a closed-loop driver | better torque and speed control, smoother | more cost and tuning | driver choice |
| (c) 3- or 4-wheel omni / mecanum | sideways motion like the biped's `vy` | closest to the biped's command set | wheel slip ruins odometry; more tuning |

Common to all: the Jetson on a battery with a proper DC-DC (power budget is a real item: measure the Jetson under
load before choosing the battery), the lidar with a clear 360 view, the stereo camera on a rigid bracket (calibrate
the two against each other once), teleop with the PS5 pad, a hard-stop button, and a speed cap. **Done when** it
drives by pad, publishes odometry, and the stop is proven. A hacked RC car steers like a car, which Nav2 handles
poorly and which differs most from the biped; not recommended.

### P3. Map, localise, navigate with the lidar only (~2-3 sessions)
slam_toolbox to build a map, save it, localise on it, then Nav2 goal driving; label places in a waypoints file
(`kitchen`, `bench`, `charger`). **Done when** it drives to three named places repeatedly (log the success rate and
the stop distance error). Lidar-only positioning works without wheel odometry too, which is useful as a cross-check.

### P4. Stereo depth (~2-3 sessions)
Reuse the 2026-12-06 calibration. Start with depth from OpenCV (StereoSGBM, the Jetson has OpenCV 4.8) or the ROS
stereo pipeline; feed the depth to Nav2's costmap as an obstacle source for what the lidar's single slice misses
(table edges, objects above or below it). **Done when** the rover avoids an obstacle the lidar cannot see (a chair
leg's overhang, a low box).

NVIDIA's **Isaac ROS** (GPU stereo depth `isaac_ros_ess`, visual positioning cuVSLAM, mapping nvblox) is the likelier
long-term fit. Status found 2026-12-12 (third-party and NVIDIA release notes; not tried here):
- Isaac ROS **4.6.0 (2026-08-18)** added Jetson Orin + JetPack 7.2 support and stays on ROS 2 **Jazzy** (matches
  this plan); 5.0.0 (2026-09-21) moved to the next ROS release (Lyrical Luth), which is not what the Jetson would run.
- The official platform table lists "Jetson Orin" as a family, not the Orin Nano; the walkthroughs cover the AGX parts.
  It is normally run in **Docker, which is not usable on this Jetson yet** (fixing that is part of this phase).
- **Memory is the limit:** one tutorial says stereo depth + a DNN detector + visual SLAM together is not realistic on
  the Nano; Nav2 + slam_toolbox on the lidar (P3) is the lighter base, with depth added only for obstacles. cuVSLAM
  typically wants two or more cameras; nvblox works with other pose sources.
- Reference to read before starting: `stevej52/ros2_gpu_robot` (GPU nodes for an Orin Nano Super on JetPack 7.2,
  ROS 2 Jazzy, TensorRT, Isaac ROS, cuVSLAM + nvblox on a RealSense).

### P5. Live video and recognising things (~2-3 sessions)
Goal: a live camera feed with detections drawn on it, and "find the bottle" returning a position on the map.

How others build the video path on an Orin Nano (found 2026-12-12):
| Option | What | Take |
|---|---|---|
| Camera in | GStreamer with hardware JPEG decode | already measured at 60 fps for this camera (`vision/README.md`) |
| jetson-inference | NVIDIA's "Hello AI World": live detection in a few lines | fastest first test; JetPack 7 support not confirmed in what I read |
| DeepStream | GPU decode, detect, track, overlay; version 9.2 lists JetPack 7.2.1 | built for many streams and tracking; steeper; probably more than needed |
| ROS 2 node around a TensorRT model | publish detections as a topic | **the fit for this plan**; export the model to TensorRT on the Jetson itself (engines are device-specific), INT8 where it holds up |

Models:
- **Closed-set YOLO** (e.g. YOLO26n): ~4 ms/image TensorRT inference on an Orin Nano Super at 640x640; ~24 ms for a
  full pipeline with decode and drawing (Ultralytics numbers as cited by a third party).
- **Open-vocabulary** (so "hammer" needs no retraining): **YOLOE** (~61 ms median per frame, one robot build on an
  Orin Nano Super), **NanoOWL** and **NanoSAM** (NVIDIA's TensorRT versions; their READMEs say real time on the Orin
  Nano; no frame rates seen). In a paper comparing pipelines on an AGX Orin, NanoOWL was fastest but limited to noun
  phrases, YOLO-World slower but better with sentences. No YOLO-World figure for the Orin Nano.
- **Verify with a small vision-language model** only when needed (seconds, not milliseconds): see P6's bake-off.
- **Reference project:** *Rover* (NVIDIA forum, open source): open-vocabulary object search on one Orin Nano Super,
  ROS 2 Humble + SLAM, YOLOE proposes crops, CLIP scores them (~61 ms), a Qwen2.5-VL-3B INT4 model on TensorRT
  Edge-LLM verifies (~0.95 s median). Closest thing found to this plan; it ran on JetPack 6.2.1, not 7.2.x.
- **To check:** TensorRT Edge-LLM was described as officially supported on Jetson Thor (JetPack 7.1), with Orin
  "experimental"; model export needs an x86 machine (the desktop) or a Thor.

**Done when** the live feed shows detections at a steady rate and "find the bottle" returns a map position; then repeat
with an open-vocabulary object (the hammer).

### P6. Voice to action, fully local (~3-4 sessions)
The builder wants this offline: no cloud API. The Jarvius cloud backend is not used here.

`microphone -> speech-to-text -> small local language model -> one tool call -> Nav2 action`

- **Speech-to-text:** a Whisper-class model on the Jetson (~1 GB of the 8 GB budget in `ARCHITECTURE.md`).
- **The model:** constrained to answer with exactly one call from a fixed set: `go_to(place)`, `find(object)`,
  `follow_me`, `stop`, `status`, or "not a command". It never touches motors.
- **Where it runs, and which model, is an experiment, not a guess:** see "Model bake-off" below.
- **Done when** "go to the kitchen" works hands-free and offline, with accuracy and latency recorded.

#### Model bake-off (the first thing to try; found 2026-12-12, third-party figures, none measured here)
Candidates, all open weights, all take images (so one model might serve both L4a and the vision questions):

| Model | Size (4-bit) | Notes |
|---|---|---|
| **Qwen3-VL-4B** | ~3.3 GB download | the builder's prior good experience with Qwen; guides rate it the best fit for a 6 GB card; ~2 points under the 8B on MMMU |
| **Qwen3-VL-2B** | ~1.9 GB | the realistic size for the Jetson's shared 8 GB; a 2B-class model measured ~60 tokens/s (TensorRT) and 4.3 GB peak on an Orin Nano 8GB |
| **Gemma 4 E4B** (Google, announced 2026-04-02, Apache 2.0) | ~5 GB per Unsloth; other sources say more | 4.5B effective / 8B stored parameters; images, plus **native audio (30 s cap)** and video; the sources disagree on its memory, measure it |
| **Gemma 4 E2B** | ~4-5 GB loaded per the sources (a phone figure of under 1.5 GB was also claimed) | the Jetson-sized Gemma; its audio input might replace the separate speech-to-text step: unverified |
| Qwen3.5 4B / Gemma 3 4B | similar | newer small Qwen generation (every size has a vision encoder) / widest tool support |
| Skipped | Qwen3-VL-8B, Gemma 4 12B and up | too big for 4-6 GB (the 8B is borderline) |

Test set (written first, scored the same for every model):
1. ~50 commands: plain ("go to the kitchen"), odd phrasings, ambiguous ("go over there"), unsafe or unsupported
   ("jump off the bench"), "not a command" lines (chat, a TV in the background). Expected output = exactly one tool
   call from `go_to`, `find`, `follow_me`, `stop`, `status`, or `none`, as JSON.
2. ~10 image questions on frames from the stereo camera ("is there a bottle on the table?", "is the doorway clear?"),
   including things a closed-set detector doesn't know.
3. (Gemma 4 only, if kept) the same ~10 spoken commands as audio, scored against the speech-to-text path.

Scores: correct tool call %, wrong-but-confident %, `none` precision, time to first token and total latency, peak
memory (`tegrastats`).

**Where it runs (the builder's rule, 2026-12-12): on the Jetson, locally. The desktop Ollama is the fallback only.**
The robot's brain must work with no PC, so the bake-off runs on the Jetson from the start. **Still images, not
video**, the way the Jarvius app does it: grab a frame when asked ("what's on the table?") or every few seconds, send
that one picture with the question; the fast detector (P5) handles the live feed. Keep the picture small: one image
costs roughly 700-3,600 tokens depending on the model and resolution, and that is the main prefill cost.

Jetson state checked 2026-12-12: MAXN_SUPER power mode already on; 7.3 GB RAM with ~6.5 GB available and **no swap**
(a model that outgrows memory gets killed by the OS with no CUDA error); 54 GB free on the card; gcc, g++, make and git
present; **no cmake, `nvcc` not on the PATH (CUDA 13.2 is in `/usr/local/cuda`), no Ollama**.

Runtime: **llama.cpp built natively with CUDA** (`-DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87`; a build without the
architecture flag can silently fall back to the CPU, about 6x slower: the log must say it found 1 CUDA device),
run as `llama-server` and driven over its HTTP API by the test script. Vision models need their `mmproj` file next to
the model, or the server answers from the text alone and ignores the image. Ollama's Jetson build is the alternative
(it targets JetPack 6 builds per one report; JetPack 7 support not confirmed). TensorRT Edge-LLM only for a winner,
later.

What others measured on an Orin Nano 8GB (third-party; the Gemma figures are from NVIDIA's Jetson AI Lab, which lists
llama.cpp configurations for Gemma 4 E2B and E4B on this board and uses the QAT q4_0 GGUF files):
- Gemma 4 E2B: 43 tokens/s with llama.cpp + speculative decoding (MTP); a community Ollama run: 33 tokens/s.
- Gemma 4 E4B: 26 tokens/s with MTP; a community llama.cpp run without it: 11-14 tokens/s at a 2,048-token context.
  Performance falls off once model + context pass ~6.5 GB; a long context is the thing to avoid.
- Thinking mode adds a pause before the answer and crashed one Ollama build when forced on E2B: leave it off.
- No Qwen3-VL on JetPack 7 + Orin Nano report found; it is the untested one.

Order: (1) get llama.cpp running with Gemma 4 E2B (NVIDIA documents it), (2) Qwen3-VL-2B, (3) the 4B models if memory
allows, each alone first and then next to the speech-to-text and detector loads, watching the ~1 GB of free memory
the budget leaves. Add a swap file as a safety net before the 4B runs. The desktop gets the models that do not fit
(or the whole set, as a quality reference) only if the Jetson results are not enough.

### P7. Port to the biped (after the legs stand; ~3+ sessions)
Same stack on the robot's Jetson. Differences to design for:
- commands are `(vx, vy, wz)` with a ~0.45 m/s cap; the walking policy decides how to execute them;
- a walking torso sways: the lidar needs the IMU's tilt to compensate and a sensible mounting height; a walking robot
  has no wheel odometry (legs, IMU and the lidar map must do it);
- the Jetson sends velocity commands to the balance computer over the existing watchdog rules (0.5 s of silence: the
  walk stops and it stands); nothing on the Jetson can stop it standing;
- the sensor bracket is calibrated once on the robot.
**Done when** the biped follows Nav2 goals hanging in the air, then on the floor, with the gamepad override still
winning.

#### Bake-off results so far (2026-12-13, Jetson Orin Nano Super 8 GB, llama.cpp native CUDA build, text commands)
Harness `vision/bakeoff/run_bakeoff.py`, 53 draft commands `vision/bakeoff/commands.jsonl` (a first draft, not yet reviewed by
the builder), raw results in `vision/bakeoff/results/`. "Guarded" = the code-level check that an unknown place is not a
`go_to` (keep it in the real system whichever model wins). Not Qwen yet; no audio or image tests yet.

| Model | Tool right | Tool + args right (guarded) | Wrong action instead of none (guarded) | Median reply | Server memory |
|---|---|---|---|---|---|
| Gemma 4 E2B QAT q4_0 + vision/audio files, ctx 8192 | 83% raw / 89% guarded | 87% | 11% | 0.9 s, ~30 tok/s | **5.7 GB resident; ~1.4 GB left for everything else** |
| Gemma 4 E4B QAT q4_0, text only, ctx 4096 | 91% | 89% | 9% | 1.6 s, ~17 tok/s | **6.3 GB resident; ~0.5-0.8 GB left** |

Both miss the same cases: statements treated as commands ("I'm going to the kitchen..."), "bring me the hammer" (find).
The scorer counted "dog's leash" as wrong for "leash" (fixed afterwards: add about 2 points to each guarded full score).
With 53 cases one case is ~2 points, so E4B's edge over E2B is within noise. **On the Jetson E4B is not worth it** (twice
as slow, leaves almost no memory, text only); **E2B is the Gemma to carry forward**, but even it leaves too little memory
to sit beside speech-to-text, a detector and ROS: shrink it (smaller context, text-only, no audio files) or place it on
the desktop as the fallback. The audio file loaded ("audio input is in experimental stage"); audio and image tests next.

## Risks and unknowns
- Isaac ROS on this exact board (supports JetPack 7.2 and Orin as a family, Orin Nano not specifically listed); it
  wants Docker, which does not work on the Jetson yet; memory for depth + detector + SLAM together.
- TensorRT Edge-LLM on Orin is described as experimental; export needs the desktop.
- ROS 2 Jazzy apt availability on this Jetson; Humble (PC) to Jazzy (Jetson) communication.
- The IMU arrives for the biped: the rover needs one of its own (the odometry cross-check and tilt data).
- Jetson power on a mobile base; heat in an enclosed rover.
- Lidar quality on a swaying torso (P7); a 2D slice misses things above and below it (P4 covers part of that).
- A small local model's reliability on tool calls (P6): measure it, with the "stop" keyword as a separate path.
- Detector classes (P5): a hammer is not a standard class.

## Not in this plan
Arms, hands, GR00T (see `CAPABILITY_LAYERS.md`), the dog and leash work, and the walking-on-floor milestones, which
come first for the biped. Robot Lab (Phase 11 "Vision & autonomy", BOM) is **not** updated by this plan: the
builder asked for docs only. P0-P7 can be seeded as Phase 11 steps, and the rover parts as BOM items, on request.

## Sources (found by search 2026-12-12; none of these were run here)
- Models: [Best local vision language models 2026](https://tinyweights.dev/posts/best-local-vision-language-models-2026/), [Qwen3-VL-4B vs 8B](https://codersera.com/blog/qwen3-vl-4b-vs-qwen3-vl-8b-benchmarks-vram-guide/), [Gemma 4 overview (Google)](https://ai.google.dev/gemma/docs/core), [Gemma 4 technical report](https://arxiv.org/html/2607.02770v1), [Gemma 4 locally (Unsloth)](https://unsloth.ai/docs/models/gemma-4), [Gemma 4 local requirements](https://vdf.ai/blog/gemma-4-on-premises-deployment/)
- VLMs on the Orin Nano: [three runtimes, one 8 GB budget](https://hokwangchoi.com/blog/vlm-benchmarks/), [Qwen3-VL 2B on Orin Nano Super (NVIDIA forum)](https://forums.developer.nvidia.com/t/performance-inquiry-optimizing-qwen3-vl-2b-inference-for-2-qps-target-on-orin-nano-super/359639), [TensorRT Edge-LLM on Jetson](https://www.jetson-ai-lab.com/tutorials/tensorrt-edge-llm/)
- Video and detection: [jetson-inference](https://github.com/dusty-nv/jetson-inference), [DeepStream docs](https://docs.nvidia.com/jetson/jps/deepstream/deepstream.html), [detector + tracker + segmenter on Jetson Orin](https://www.forasoft.com/learn/ai-for-video-engineering/articles-ai/phase-2-capstone-jetson-orin-detector-tracker-segmenter), [NanoOWL](https://github.com/NVIDIA-AI-IOT/nanoowl), [NanoSAM](https://github.com/NVIDIA-AI-IOT/nanosam), [open-vocabulary perception on edge devices](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2025.1693988/full), [Rover (NVIDIA forum)](https://forums.developer.nvidia.com/t/rover-open-vocabulary-object-search-on-an-orin-nano-super-with-an-on-device-vlm-rl-ros-2-and-slam-now-driving-itself-in-a-real-home/391560)
- Isaac ROS and navigation: [Isaac ROS release notes](https://nvidia-isaac-ros.github.io/releases/index.html), [robotics on JetPack 7.2 / Orin Nano](https://wiki.juxitech.com/tutorials/jetson-orin-nano/robotics), [ros2_gpu_robot](https://github.com/stevej52/ros2_gpu_robot), [Nav2 Isaac Perceptor tutorial](https://docs.nav2.org/rolling/tutorials/general_tutorials/isaac_perceptor/)
- Jetson runtimes and Gemma 4 (added later the same day): [Gemma 4 on Jetson (Jetson AI Lab)](https://www.jetson-ai-lab.com/tutorials/gemma4-on-jetson/), [Gemma 4 E2B](https://www.jetson-ai-lab.com/models/gemma4-e2b/), [Gemma 4 E4B](https://www.jetson-ai-lab.com/models/gemma4-e4b/), [Ollama on an Orin Nano, Gemma 3 to 4](https://julien.cloud/blog/jetson-nano-ollama-edge-inference/), [JetPack 7.2 setup guide (NVIDIA forum)](https://forums.developer.nvidia.com/t/setting-up-the-nvidia-jetson-orin-nano-super-dev-kit-on-jetpack-7-2-a-practical-guide-june-2026/372490), [native llama.cpp on an Orin Nano Super, JetPack 7.2](https://amintechs.com/tutorials/orin-nano-super-jetpack-7-2-llamacpp-systemd?lang=en), [llama.cpp OOM on the Orin Nano Super](https://industrialmonitordirect.com/blogs/knowledgebase/resolving-llamacpp-oom-on-jetson-orin-nano-super-with-lfm2-vl)
