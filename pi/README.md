# pi/ — the bench tools (they run on the Raspberry Pi)

The programs that talk to the motors over CAN. They run on the Raspberry Pi 3B on the bench (`ssh kali`, copied to
`~/robstride` there); the PC never talks to a motor directly. Robot Lab starts every test, on the builder's go.

| File | What |
|---|---|
| `robstride_at.py` | read-only tool: scan the bus, read a motor's status and parameters, disable motors |
| `robstride_move.py` | motion tool: swings, spins, soaks, the knee/ankle/hip tests, the whole leg walking in the air. Every motion run sets the motor's CAN timeout and has hard caps on torque, speed and range |
| `robstride_can.py` | the candleLight adapter (`can0`, SocketCAN): how the tools talk to the bus, and the two sudo lines that bring it up once per boot |
| `battery.py` | the battery watchdog: reads the PZEM-017 meter on the battery lead (volts, amps, watts, Wh; Modbus over its USB-RS485 adapter) and the DS18B20 probe on the pack, and applies the rules (under 21.6 V for 0.5 s, over 17 A for 1 s, over 50 C, or the meter silent for 2 s = STOP; averaged under 23.1 V = empty; no start above 45 C). `status`, `setup` (the 50 A shunt, the 21.6 V alarm), `rate`, `monitor`, `temp`. Not wired into the motor tools yet |
| `robstride_legs.py` | both legs at once, one program per leg on its own core and bus (simulator-tested; not on the bench yet) |
| `test_robstride_move_sim.py`, `test_robstride_legs_sim.py`, `test_battery_sim.py` | the tools against a simulated motor bus and a simulated battery meter: no hardware, run on the PC |
| `analysis/foot_range.py` | what a hand-moved foot recording says about the ankle linkage |
| `logs/` | the first bench logs (2026-11-23, before Robot Lab kept them in `robot-lab/media/`) |

**Deploy:** Robot Lab's "Update" button (status bar) copies the tools (and battery.py) to the Pi and shows whether the Pi's
copies match these. Only with the builder.

**Tests:** `./check pi` (or `cd pi && python3 -m unittest test_robstride_move_sim test_robstride_legs_sim test_battery_sim`).

**Connects to:** Robot Lab (`robot-lab/motors/runner.py` builds each test's command line), the simulator (strides
from `sim/scripts/export_stride.py` are pasted into `robstride_move.py`; `sim/scripts/bench_fit.py` fits the motor
model from these logs).

**Rules:** nothing moves without the builder's go for that run, a clamped motor and a CAN timeout; the power switch is the
real e-stop.

---

# Bench guide: ROBSTRIDE 01

Status 2026-11-23: **first light.** The motor is wired, powered and talking to the Pi. It answers at **CAN ID 127 (0x7F)**, not 1, MCU id `576030020c323817`. `status --id 127`: VBUS 24.03 V, run_mode 0, mechPos −0.305 rad, limits 17 N·m / 44 rad/s / 23 A, **canTimeout 0 (off)**. Nothing has been enabled or moved yet.

**Position after power-up (confirmed 2026-11-23):** the RS01 only knows its output angle **within a 46.45° slice** (360° / 7.75 gear ratio) after power-up. Its encoder is on the motor side and doesn't count turns while unpowered. Test: reading −22.4°, power off, output turned half a turn by hand, power on → **−14.1°** (prediction for a true −180° turn: −16.6°; without wrapping it would read about −202°). Earlier, a ~quarter turn while off read as a 5° change. Readings so far fall in about −23..+23°. While powered, it tracks normally. **Consequence for the robot:** at power-up every joint must be within about **±23° of a known calibration pose** (e.g. hanging straight in its stand), or set to it with hard stops/jig, then zeroed. While powered and idle the motor brakes its windings, so it is stiff to turn by hand.

**Wiring lessons from first light:**
- The adapter's terminal labels are printed on the **underside**. Flipping the board mirrors left and right, so the motor's CAN wires first went into GND + one CAN slot. Check the labels from below before wiring.
- Measure termination on the **solder pins under the terminal block** (about 120 Ω) or from the motor plug's two small holes with paperclips. The screw heads don't make reliable probe contact.
- Ohms readings need everything unpowered, **USB unplugged too**.
- The thin wires are back on spades (2026-11-23). The GND wire (PSU V− → adapter GND) is back in. **A bad crimp on the adapter side silenced the bus** with everything else correct: if `scan` gets no reply after re-wiring, tug-test each crimp first.
- **One motor's CAN pair backwards takes down the whole bus** (2026-12-12, leg D + the new hip): only M01 answered the scan (run 212), M02's reply came back ~28 ids late, and the adapter logged ~5,300 bus-off events for 3 frames out. M03's CAN_H / CAN_L were swapped; the builder re-wired the CAN pairs onto Wago connectors and the next scan found all six (run 214). A motor that's only unpowered stays quiet without errors, so lots of bus-offs = wiring: `ip -s -d link show can0` on the Pi (error-warn / error-pass / bus-off counters).

## Parts

| Part | Notes |
|---|---|
| ROBSTRIDE 01 actuator | 17 N·m peak, 6 N·m continuous (thermal), winding limit 130 °C continuous / 180 °C peak (manual, per the builder 2026-11-29), 24–48 V, CAN 1 Mbps, default CAN ID 1 per docs, **but ours shipped as 127 (0x7F)**. Connector: XT30 (2+2): two big power pins, two small CAN pins. |
| RobStride USB-CAN adapter | A **serial** device (CH340 chip + GD32 MCU), not native Linux CAN. DIP switch 2 = 120 Ω termination. |
| candleLight USB-CAN adapter (Jhoinrch RH02, from 2026-12-09) | Native Linux CAN (gs_usb, USB id 1d50:606f, `can0`). **Terminal order CANL / GND / CANH** (GND in the middle; the old adapter's was GND / CAN_L / CAN_H, so move the wires by label, not by position). DIP switch on the side: **1 = BOOT** (firmware update only: keep off, or it won't show up as a CAN port), **2 = R120** (the 120 Ω terminator: on). TX blinks only when frames are sent. **Comes up by itself** at boot and on replug (1 Mbps; the Pi's udev rule `/etc/udev/rules.d/80-can.rules`, 2026-12-09): no sudo lines needed. |
| 24 V 600 W PSU (VAYALT) | Set to **24.0 V**. A switching PSU can't absorb energy pushed back by a backdriven motor, so only backdrive gently by hand. |
| 50 kg hook scale | Lever-arm torque check: torque (N·m) = reading (kg) × 9.81 × lever length (m). Static holding torque only. |
| Raspberry Pi 3 Model B | Bench computer. Kali Rolling, aarch64. See *Pi access*. **CPU at full speed** (1.2 GHz, the performance governor) from boot: the Pi's service `/etc/systemd/system/cpu-performance.service` (2026-12-13). Late replies (runs 245 / 249 / 250: the last motors of each tick 1-4 ms late, run 249 stopped on "yaw: no feedback for 0.1 s", run 250 with over half the roll's and yaw's replies missing) were first put down to the CPU idling at 600 MHz, but run 250 at full speed was the worst: the Pi's kernel logged **Undervoltage detected** during each of those runs (none in runs 230-240). The CAN adapter is powered from the Pi's USB, so a sagging Pi supply slows the bus too: check `dmesg -T | grep -i undervoltage` after a bad run. **Since 2026-12-13 the Pi runs off its own powered 5 V USB adapter** (it was on a workbench USB port, which sagged under load): run 251 after the change had 0 missed replies at 167 Hz. Check: `cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor` says performance. `vcgencmd get_throttled` showed 0x50000 (under-voltage and throttling at some time since boot): a weak supply slows it whatever the governor. |
| Ordered | Insulated spade connector kit (blue = 16–14 AWG, red = 22–18 AWG) and a haisstronica ratcheting crimper + stripper. The motor's XT30(2+2) lead is probably **18 AWG power / 24 AWG CAN** (same plug as the CyberGear, unconfirmed for the RS01: read the print on the insulation). So **red** spades for 18 AWG power; 24 AWG CAN is too thin for red, so fold the bare end back on itself before crimping, or put it straight into the adapter's screw terminal. |

## Wiring

```
24 V PSU  V+ ══ thick ══► motor pin 1  V+
          V− ══ thick ══► motor pin 2  V−
          V− ── thin ──────────► adapter GND (its 3-pin terminal is GND / CAN_L / CAN_H)
adapter   CAN_H ── thin ─► motor pin 4  CAN_H
(DIP 2 ON) CAN_L ── thin ─► motor pin 3  CAN_L
          USB ─────────► Raspberry Pi 3B (own micro-USB 5 V supply, never 24 V)
```

- **Pin order is from a sibling RobStride motor's manual** (EduLite 05, same XT30 2+2 connector). It is not yet confirmed for the 01. Check it against the label, the included cable or the sheet in the box before powering up.
- **Spade connectors are not polarized.** Mix genders within each pair (PSU side: V+ female, V− male; reverse on the motor cable; same for CAN_H/CAN_L) and label them. Reversed 24 V can kill the motor's driver.
- Twist the CAN pair if you extend it. Bench only: on the robot itself use latching connectors (XT30 2+2), because spades can shake loose.
- The motor's CAN transceiver is powered from its 24 V rail: **no motor power = no CAN replies.**
- **Two motors at once (the 2-joint rig, 2026-11-30):** no splitter needed. Each motor on its own XT30 lead. Its thick
  wires go on a spare V+ / V− screw of the PSU (polarity checked twice; only M02 sits behind the inline fuse until the
  Wago split), and its thin CAN_H / CAN_L go under the adapter's CAN_H / CAN_L screws together with the first motor's
  (twist the two wires before clamping). DIP 2 stays on; CAN_H↔CAN_L with power off still reads ~120 Ω (60 / 40 if the
  motors terminate too). Scan should show both ids. Single-motor tests still work with both connected (the other motor
  stays disabled).
- **Bus speed (run 146):** send every motor's command in **one write** (one write each lost 16% of replies at 100 Hz;
  one write lost none). The adapter answers one motor at a time, ~2 ms each, so plan **one USB-CAN adapter per leg**
  for the robot (12 motors on one would manage ~40 updates/s; the walking policy needs 50).
- **Four motors (runs 157 / 159, 2026-12-07):** sent one by one, whichever motor was 4th in the burst went silent (the
  adapter loses a 4th message back to back; M05 alone was fine). The whole-leg walk (`leg-walk4`) sends in **pairs**
  (hip + knee, then the ankle motors, each pair's replies collected first) at 50 Hz; the bus test now tries pairs first
  and records a silent motor instead of stopping. Switching four motors on one after another takes 4 x 50 ms, past a
  0.2 s canTimeout: `_enable_fed` keeps those already on fed with a limp command (found in the simulator).
- **Run 165 (2026-12-07, leg D complete, bus test with pairs):** 50 Hz in pairs: all four 0% missed over 150 ticks.
  The second pair answers later (~12-15 ms after the tick starts, against 2-5 ms for the first), so a four-motor tick
  takes up to ~15 ms of the 20: 67 Hz in pairs only reached 57 Hz, 100 Hz failed. All in one write lost ids 4 and 5
  (the 3rd and 4th), separate writes back to back lost id 5. The whole-leg walk's 50 Hz in pairs is the one that works.
- **Which way is straight:** on M02 in L4a and M03 in T3 the motor's **−1 straightens, +1 bends** (run 138: the hanging
  leg rested at the −1 stop; run 139: `knee-soak --dir +1` folded the stub up).

## Power-up checklist
1. PSU alone, motor disconnected: measure the output (red probe on V+), set it to **24.0 V**, then unplug.
2. Mains side: use a 3-prong cord (L, N, ⏚). Set the 110/220 V switch, if there is one, to 110. Close the terminal cover.
3. Everything wired, nothing powered: CAN_H↔CAN_L should read **~120 Ω or ~60 Ω** (open circuit = DIP switch off). V+↔V− must not read a dead short.
4. Clamp the motor to the bench.
5. Plug the adapter into the Pi, then plug in the PSU last. Power down in reverse order (PSU first).

## Pi access
- `ssh kali` (**Wi-Fi** since 2026-11-22, saved in NetworkManager, reconnects on boot; addresses in `private/NETWORK.md`, not in git; user `kali`, key `~/.ssh/id_ed25519`, installed 2026-11-20; passwordless sudo). **Wi-Fi power saving is off** (2026-11-28, `/etc/NetworkManager/conf.d/wifi-powersave-off.conf`, `wifi.powersave = 2`). With it on, the Pi dozed after a few idle minutes and the first SSH got "No route to host". Robot Lab also retries the connection 3 times. Python 3.13 + pyserial 3.5. The user is in `dialout`.
- Adapter path: `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` (→ `/dev/ttyUSB0`).
- Change the Pi's default login password (`passwd`) before it goes on any network.

## Robot Lab app (2026-11-23)
From now on, motors are tested and tracked in the **Robot Lab** web app (`robot-lab/`, port 8023): motor list keyed by chip id, new-motor intake (scan → register → set CAN id → checks), every test from the browser with live output, charts and stored logs, and a STOP button. It runs the two tools below on the Pi over SSH; their last output line is `RESULT {json}`. See `robot-lab/CLAUDE.md`. M01's 2026-11-23 runs are imported.

**CAN id change works and persists (2026-11-28):** `robstride_move.py set-id --id 127 --new-id 1` (comm type 7) on M01: the chip answered at 1 ("verified"); after a PSU power-cycle a scan found only id 1, nothing at 127. No separate save command is needed. Robot Lab runs #18 (set-id) and #19 (scan).

## Bench tool: `robstride_at.py`
Source of truth is here; a copy lives on the Pi at `~/robstride/robstride_at.py`. To redeploy: `scp pi/robstride_at.py kali:~/robstride/`.

```
ssh kali 'cd ~/robstride && python3 robstride_at.py scan'              # who's on the bus? (motor replies with its 64-bit chip id)
ssh kali 'cd ~/robstride && python3 robstride_at.py status --id 127'     # bus voltage, position, limits, CAN timeout
ssh kali 'cd ~/robstride && python3 robstride_at.py sniff --seconds 3' # print any traffic
ssh kali 'cd ~/robstride && python3 robstride_at.py disable --id 127'    # safe stop (add --clear-faults to clear faults)
```

**Read-only by design.** Its `send()` refuses enable, motion, set-zero and parameter writes. Framing is unit-tested, and a dry run on the Pi opens the port cleanly.

**Expected first light** (done 2026-11-23, the motor is ID 127): `scan` gets a reply, and `status` shows VBUS ≈ 24 V and an encoder position. If it stays silent, check (in order): motor powered, CAN_H/L swapped, termination, the adapter's CAN bitrate/mode.

**2026-11-28, intake of M02-M12:** after 10 good swaps, every scan went silent, even M10, which had answered minutes before. The cause was DIP switch 2 (termination), knocked half-way while handling the bench, plus M10's plug not fully seated. The Pi and the tool were fine. A silent bus with a known-good motor means **check the DIP switch and the plug first**.

**Intake result (2026-11-28, Robot Lab runs #21-109):** all 12 RS01s are at CAN ids 1-12 and pass Status, a bare Swing (±10°, kp 20) and a bare Spin (30 rpm, 30 s). They are very even:
- running drag 0.144-0.171 N·m (median ~0.153; M09 is highest);
- speed held 28.45-28.68 rpm;
- swing error 0.92-1.20°;
- no faults, no heating (+0.7 °C at most).

The drag sits inside the 0.10-0.20 N·m per-motor friction range that Gait4-C was trained with. Torque (hook scale) has been measured on M01 only.

## Motion tool: `robstride_move.py` (first motion 2026-11-23)
Separate from the read-only tool. Hard caps: kp ≤ 150, kd ≤ 3, moves ≤ 1 rad at ≤ 1 rad/s; the `spin` command (unloaded motor only) allows ≤ 3.2 rad/s (~31 rpm) for ≤ 60 s and aborts above 1.5 N·m. The `scale` command (hook-scale test) allows torque steps ≤ 8.5 N·m. It aborts and disables on torque > 4 N·m, tracking error > 0.4 rad, > 60 °C, any fault, or 0.1 s without feedback. It always disables on exit (Ctrl-C, SIGTERM, SIGHUP). Copy on the Pi: `~/robstride/robstride_move.py` (`scp pi/robstride_move.py kali:robstride/`).

```
ssh kali 'cd robstride && python3 robstride_move.py wiggle --id 127 --ticks 4000 --amp 0.5 --period 4 --kp 5 --kd 0.3 --save wiggle1.csv'
ssh kali 'cd robstride && python3 robstride_move.py watchdog-spin --id 127 --ticks 20000'
ssh kali 'cd robstride && python3 -u robstride_move.py spin --id 127 --rpm 30 --seconds 30 --save spin30.csv'
```

**`hip-record` (2026-12-12, the new hip moved by hand, read only):** no motor is switched on. Run from a hip motor's page
in Robot Lab it records that motor's joint (M01 yaw, M06 roll, M02 pitch; `--joint all` does the three in one run): it
says one move at a time (let it hang; then the joint to one stop and held, then to the other and held) and reads M01,
M06, M02 and M03 ~20 times a second. Directions go by the leg, not the room: OUT = the side M02 is on, FORWARD = the
way the toe points (the first wording assumed the builder stood at the leg's side; the builder faces it). Afterwards: which way
the motor turns its joint (the CAD's way or flipped: the only way to tell for the roll), the stops against the CAD's, the
range, and whether the motor turned at all (H3 not screwed to H1 / H2 leaves M06 turning nothing; ids mixed up shows as
another motor turning). While it waits for the leg to settle it says what for (run 215 waited 28 s in silence for the
toe, which stays wherever it's left, to come back to straight). The start can be anywhere between the stops: the second move counts
once it's held half the CAD's range back from the first stop (run 218 began 2 deg from the yaw's out stop and the old
rule, past the start, never came). Simulator tests: `HipRecordTest`.

**`hip-feel` (2026-12-10, for the new hip on leg D):** one hip joint at a time (`--joint yaw|roll|pitch`, its motor `--id`: M01 / M06 / M02) crawls to each stop (8.6°/s, a torque rise or a stall = the stop), backs off, crosses to the other stop; roll and pitch are weighed from the two creeps (expected 3–9.5 / 2–7 N·m held level); the range must be within 10° of the CAD's (yaw 72, roll 55, pitch 120); then it carries the leg back to where it hung and switches off. Nothing swings. Other motors stay **off** unless `--hold` lists them (pitch: `--hold 3`, the knee holds the shin straight). Which way each motor turns its joint: pitch and yaw are told from the uneven stops (yaw only if the toe starts straight ahead); the roll's −25 / +30 are too even (a few degrees of lean reads like the motor reversed: sim), so **watch which way it goes first** (the output says which way the CAD expects). CAD directions (unverified): pitch forward = motor −1, roll out = −1, yaw toe-out = +1. Sim: `HipFeelTest` (11 tests).
2026-12-12: the motors come on through `_enable_fed` (each one already on fed a limp command while the next comes on):
the pitch holding three motors (3, 6, 1: Robot Lab's default for the pitch) would otherwise leave the pitch motor silent
past its canTimeout while the others came on (the sim caught it: it switched itself off and the creep went nowhere).
The yaw's motor direction is -1 (hip-record run 221). The yaw's first search covers its whole range + 15 deg from wherever the toe starts (run 226
began 36 deg off straight, near the out stop, and the old 57 deg fell ~9 deg short of the in stop); its direction isn't
judged from the stops any more (a hand-set start is too loose: that's hip-record's job).

**`leg-walk6` (2026-12-12, leg D on the new hip, all six motors):** the 4-motor walk with the hip's roll (M06) and yaw
(M01) riding in the same loop (`LegDHip`, after the ankle motors), each following the sim's stride: roll -3.4..-0.8 deg
(leg a little in), yaw +0.6..+5.8 (toe out), from the same checkpoint as the rest (`WALK_D["hip_roll"]`, `["hip_yaw"]`).
All six in **one write** per tick on the candleLight adapter at 167 Hz (2/3 of 250): bus test run 231 had no late
reply at 200 or 250 Hz all at once, 10-64% at 333, and in pairs the 2nd and 3rd pair lost nearly everything past 100.
There is no straight stop near where the leg hangs any more, so each zero is found another way: the yaw creeps the toe
IN to its stop and comes 30 deg back out (CAD; run 228 measured 71.3 of 72); the knee as before (straight stop, shin
weighed); the pitch lifts the leg 50 deg forward and back and the thigh's hang is the walk's zero; the roll pushes the
leg 12 deg out, 24 in and back, and where it hangs sideways is its zero. A pitch motor turned the wrong way would lift
the leg back into its stop 40 deg away: that aborts. Abort: the ankle motors, roll and yaw switch off first (the hip and
knee fed between each switch-off: four disables in a row had left them silent past their 0.2 s canTimeout in the sim),
then the hip and knee carry the leg down; if the leg wasn't weighed yet (or the carry-down fails for any reason) they
lower it **on the brake** (`_brake_down`): kp 0, holding the torque they held, fading it to nothing over 8 s with damping
(the fade waits while the leg moves faster than 0.5 rad/s), so it sinks to where it hangs with no model at all.
**Powered only:** it refuses without `--from-csv` (a test is by hand or powered, never both: the builder, after run 233),
and before anything moves the leg must hang free: the hip holding over 1 N*m, or sagged 3 deg since switching on, stops
it (checked after the foot is levelled and again before the knee). **STOP is a brake, not a power off** (the builder,
2026-12-12): SIGTERM aborts the tool, and leg-walk6 (hip, knee and roll) and hip-feel (the joint and its held motors)
brake the leg down as above, then switch off; STOP pressed again while it brakes changes nothing (`STOP`; the power
switch is the hard stop), and a console that's gone (Robot Lab's ssh) doesn't stop it (`_say`). Robot Lab's button
waits for the tool to finish (up to 40 s) before its final disable sweep.
Run 233 (2026-12-12) is why: the leg was held up ~65
deg forward when the motors came on (hand calibration), the support went away 1-4 s later, the walk took that pose for
the hang, the knee's 45 deg search ran out, and the old carry-down (a pendulum guessed around the switch-on pose) crashed
on the unweighed shin and dropped the leg ~60 deg at 5.7 rad/s. In the sim now: braked down at 0.11 rad/s peak.
Two sim lessons: a joint that isn't weighed holds where it IS with the torque it carries now (not where it was sent:
the spring's stretch counted twice, the roll jumped 2 deg and took it for a stop), and once weighed it re-centres on
where it is.
Run 236 (2026-12-12, the first powered-only try): hanging check passed, the yaw, knee and shin weighing fine (shin + foot
2.12 N*m level, the sim's 1.15), then the hip's lift stopped 4.5 deg in on the stall test: stick-slip (run 230 moved the
same way there, at the same ~0.9 N*m) with the 1 N*m margin used up by the weight gained and the friction reversing.
Weighing creeps of a joint not yet weighed now allow the heaviest expected weight x |sin| of how far it has come
(`_stall_allow`); the brake set the leg down gently. **Run 238 (2026-12-12): the first full 6-motor walk in the air**,
2 strides at 8x slower: worst hip pitch 0.7 deg, knee 0.6, roll 0.3, yaw 0.4, foot 1.1; torque peaks hip 2.03, knee
2.18, roll 0.90; 162 Hz, 0.3% late. Weighed: shin + foot 2.19 N*m level, whole leg 6.00, sideways 7.37. The sim's rig
(`Leg6Rig`) now carries these weights (A_T 3.81, B_S 2.19, J_hip 0.15, J_knee 0.044): its torques at 8x match the
bench's (hip 1.95 / 2.03, knee 2.25 / 2.18; the CAD's 1.15 shin left them 15-35% low).
**`--ladder` (walk6-ladder in Robot Lab):** `--cycles` strides at each speed, a 1 s rest at the first pose between;
after each `_walk6_climb` stops climbing if a joint came near its aborts or would at the next speed (each number's
growth past the first speed x the square of the speed-up, leg-walk4's rule): hip pitch and knee as leg-walk4's, the roll
and yaw 3.5 deg off their path (abort 5) or 1.0 / 1.3 N*m beyond the model (aborts 1.5 / 2.0) or peaking within 1.5 /
0.7 of 7.5 / 2.0, the foot 3.5 deg, an ankle motor 1.1 N*m; STOP at 1.5x in the sim brakes it down at 0.2 rad/s.
**Run 240 (2026-12-12): clean through 8, 6, 4, 3, 2 x slower, then the hip tripped its 1.5 N*m check 1.9 s into 1.5x**,
at the stride's turnaround (the hip reversing as the knee whips through its turn). The hip's p99 beyond the model went
0.46 / 0.84 / ~1.45 at 3x / 2x / 1.5x: the old rule (square growth, limit 1.2) guessed 1.18. Now the limits are 2/3 of
each abort (hip, knee, roll 1.0) and the guess uses the cube (1.44): it stops after 2x (`test_ladder_stops_where_run_240_should_have`).
Run 240's log fitted against the tool's own terms: the hip needed ~0.75 of its inertia push (0.175 -> ~0.13), ~0.85 of
the knee's cross-pull, ~1.3 of its friction push; the motor's torque reading keeps up (no lag), the knee follows its
plan 12 ms late. Correcting those only takes the worst moment at 1.5x from ~2.0 to ~1.5: past 2x needs more than that.
**The ladder learns and allows (2026-12-13, the builder: "try both"):** A: after each speed whose inertia push peaks over
0.5 N*m, the hip's and knee's inertia / cross-pull / friction factors are fitted from that speed's ticks (all such speeds
so far, a little ridge toward 1, within 0.5..1.2 / 0.5..1.2 / 0.5..2.0: `_walk6_learn`) and used from the next speed on.
B: each of the hip, knee, roll and yaw torque checks also allows 30% of its speed terms (inertia + cross-pull), averaged
over the same 30 ms (`allow` in run2); the ladder judges each joint by the share of that limit it used, at most 2/3, the
next speed's guessed with the speed-up to the 2.5, and each joint's torque peak also as this speed's peak plus the
growth of its planned speed push (x speed^2: the knee's peak is mostly the shin's weight until it jumps). Run 240's log
replayed (factors fitted on 3x + 2x only): at 1.5x the hip used 62% of its limit at worst (it tripped at 100%). Sim:
learning brings the hip's extra torque at 1.5x from 0.91 to 0.68 N*m (the sim's leg is heavier to swing than the tool's
0.175; the bench's looked lighter, x0.78); it climbs to 1.5x and stops (1x would put the knee near its 4 N*m); a wall in
the stride at 2x is still caught (the allowance at that moment 0.04 N*m).
**Run 245 (2026-12-13, the first with A + B):** clean to 2x slower, then stopped itself (no abort): the roll would use
~73% of its torque check at 1.5x (shares at 2x: hip 45, knee 30, roll 45, yaw 12%). A misfit on the bench: the hip's
inertia factor sat on its 0.5 floor from 4x (run 240's log says ~0.78) and the hip followed worse at 2x (1.6 deg vs run
240's 0.9); its per-tick records also cost the Pi 3B's loop (142 Hz at 2x vs ~167). So A is off (`WALK6_LEARN`, its test
switches it on) and B's allowance is worked out once per tick. The walk's roll damping went 2.5 -> 4.0 (`HIP6_WALK_KD`; holding, weighing and the STOP brake keep 2.5) for what looked
like a ~2 Hz sideways sway. **Correction (2026-12-13, after runs 251 and 253):** there is no sway. The walk speeds up over
`WALK_RAMP` at the start and slows at the end; lining strides up by clock time put the first and last strides out of step
with the middle one, which looked like a rhythm at 3 beats per stride (1.75 Hz at 2x). Using only the full-speed part,
lined up by the walk's own clock, the part of each joint's error that doesn't repeat stride to stride stays ~0.03-0.07 deg
/ ~0.13 N*m RMS at every speed (noise + friction). What grows with speed is the part that **repeats every stride**: hip
torque 0.10 -> 0.28 N*m RMS and roll 0.09 -> 0.31 from 8x to 2x. That's what fills the torque checks and stops the
ladder after 2x (runs 251, 253: roll 43% / 57% at 2x, 1.5x guessed at 68% / 93%). Tightening H12's screws and the
roll damping changed nothing measurable. A joint held still doesn't ring either (tried in the sim, then dropped): friction
(~0.2 N*m) stops a ~1 deg swing within one bounce, and a bigger push trips the torque checks.
**Stride learning (2026-12-13, walk6-ladder v2, `StrideTable`):** since what grows with speed repeats every stride, the
ladder learns it. After each speed, per 1/50 of the stride (full-speed strides only, on the walk's own clock), the torque
the model missed (torque - sent, i.e. what the spring + damper added, plus J x the tracking error's acceleration, plus
what the learning already sent) is fitted over all speeds so far as c + d * u, u = (1 / times slower)^2 (c: the same at
every speed; d: grows with speed^2; a little ridge on d so 8x + 6x alone leave it ~0), smoothed over 3 bins and capped
(`STRIDE_CAP`: hip, roll 1.0, knee 0.8, yaw 0.6 N*m). The next speed sends c + d * u (u from the walk's speed each tick,
so the speed-up and slow-down get less) and the torque checks expect it. Not the earlier A (fitting the model's own
terms): nothing assumed about the shape. Sim, 8x..1.5x: the hip's share of its check at 2x 14% (34% without), at 1.5x
16% (44%), the hip within 0.7 deg at 1.5x (1.8); the ladder then stops at 1.5x for the knee's peak (3.9 N*m guessed at
1x). A wall in the stride is still caught, STOP still brakes (sim).
**Run 255 (v2, 2026-12-13):** clean to 2x, then stopped (roll guessed at 79% at 1.5x). Against run 253 (no learning)
the hip's / roll's share of their checks: 6x 15 / 12% (31 / 28), 4x 14 / 12% (19 / 32), 3x 17 / 19% (22 / 37), 2x 37 /
50% (43 / 57); the hip within 0.4 deg at 6x and 4x (1.2, 0.7). Lined up by the walk's clock, the repeating torque the
spring still had to add fell to ~0.05 N*m at 6x and 4x (0.08-0.10 without), but at 2x only 0.26 -> 0.22 (hip) and 0.31
-> 0.28 (roll): it grows ~5x from 3x to 2x, faster than speed^2, so 8x-3x undershoots 2x; and the ladder's guess for
1.5x assumes nothing more is learned. A version that runs a speed once more before stopping was built and sim-tested but not used: the builder called the leg in the air good at 2x (2026-12-13).
Sim: `LegWalk6Test` (18 tests; run 233 replayed both ways, run 236's sticky spot, the ladder, STOP at speed).

**Results 2026-11-23 (motor in a vice, nothing on the output):**
- **canTimeout works; 20000 = 1 s.** A gentle 0.3 rad/s spin, then total silence for 3 s: with 20000 it moved 6° (stopped about 1 s in); with 0 (off) it moved 20°. The feedback's mode bits still say "running" after a timeout, so test the timeout by motion, not by mode bits. Written with type 18 = RAM only, so set it every session (the tool does, before every enable).
- **First move:** ±28.6° asked, reached +26.9 / −26.6°, worst tracking error 2.8°, worst torque 0.49 N·m, 998 feedback frames in 10 s (100 Hz, none lost), 27.3 °C. With kp 5 it settles about 2° short: static friction about 0.2 N·m at the output.
- **Stiffer (the builder's OK, up to half power):** same ±28.6° swing, 4 s per out-and-back. Logs in `pi/logs/wiggle_*.csv`.

| kp / kd | RMS error | Worst error | Reached | Worst torque |
|---|---|---|---|---|
| 5 / 0.3 | 1.86° | 2.8° | ±26.7° | 0.49 N·m |
| 20 / 0.5 | 0.59° | 1.0° | ±28.2° | 0.58 N·m |
| 50 / 1.0 | 0.36° | 0.6° | ±28.5° | 0.59 N·m |
| 100 / 1.5 | 0.29° | 0.5° | ±28.6° | 0.52 N·m |

  No buzzing or oscillation at any stiffness: frame-to-frame torque noise stays about 0.13 N·m, the same as at kp 5. Loop gaps ≤ 11 ms at 100 Hz; 999 of 1000 feedback frames. The sim's RS01 is about kp 140 (17 N·m at 0.12 rad), so the real motor handles sim-level stiffness without fuss, at least unloaded.

### System ID 2026-11-23 (unloaded, in the vice; `sim/scripts/bench_fit.py`, logs `pi/logs/sysid_*.csv`)
Tests (all small moves, the builder's OK): `step` (0.04 rad steps, kp 50 kd 1), `breakaway` (slow torque ramp), `friction` (constant-speed sweeps over ±0.45 rad at 0.1–1.0 rad/s), `sine` (1–4 Hz wiggles). Run: `ssh kali 'cd robstride && python3 robstride_move.py <test> --id 127 --ticks 4000 --save sysid_<test>.csv'`, copy the CSVs to `pi/logs/`, then `./sim/run python scripts/bench_fit.py pi/logs`.

| | Measured | Sim (`ROBSTRIDE_01` in `spec.py`) |
|---|---|---|
| Reply round trip, Pi → motor → Pi | **3.8 ms** median (95%: 4.4, max 6.3) | — |
| Actuator dead time (step fit) | **1–2 ms** | — |
| Reflected inertia (step fit) | **≈ 0.010 kg·m²** (best fit; 0.0075 fits clearly worse, 0.0003 much worse) | armature 0.0075 |
| Static (breakaway) friction | **0.195 N·m** (0.18–0.22, 6 tries) | frictionloss 0.15 |
| Running friction | **0.17 N·m at 0.1 rad/s, falling to about 0.09 at 0.7–1.0 rad/s** (Stribeck-like; no viscous drag) | (same 0.15) |

- The motor's **torque feedback doesn't show inertial torque** (a sine fit on it gave J ≈ 0.0003, impossible against the step response). It's likely filtered: trust it for slow/steady torque, not fast transients. Inertia came from fitting a kp/kd + Coulomb model to the step responses instead.
- **30 rpm spin (3.14 rad/s asked, 30 s, kd 1; `pi/logs/spin30.csv`):** held 3.00 rad/s (28.6 rpm, 2.83–3.23), ~15 turns, no faults, 25.9 → 26.6 °C. Torque to keep turning: mean **0.15 N·m** (so friction rises again above 1 rad/s), ripple ±0.12 N·m (peak 0.72) repeating about 7.5 times per output turn, i.e. once per motor revolution (7.75:1 gearbox). Speed short of target by torque/kd, as expected for a speed-only drive.
- Step response at kp 50 / kd 1: 50% at 34 ms, 90% at 54–64 ms, no overshoot, settles within 0.1°.
- **Sim verdict:** friction and latency are close. Armature is about 30% low: when we next retrain (e.g. adding the battery mass), set armature ≈ 0.010 and randomise friction 0.1–0.2 N·m. Caveat: one motor, no load. **Done 2026-11-23:** `Humanoid-V3-RS01-Gait4-C` (spec `ROBSTRIDE_01_MEASURED`, task option `actuator_dr`) is the new best walk.

### Hook-scale torque test 2026-11-23 (`scale` command, log `pi/logs/scale_run1.csv`)
Setup: A1 lever arm on the output (6× M4), seat flange in the vice, hook scale on the **100 mm** (middle) pin hole tied to a fixed point, line at right angles to the arm, arm at 9 o'clock, pulling **clockwise** (= the motor's **+** direction, seen by the builder). No tile/anchor/stops yet.

```
ssh kali 'cd robstride && python3 -u robstride_move.py scale --id 127 --ticks 4000 --levels 1,2,3,4,5,6 --dir +1 --hold 6 --save scale_run1.csv'
```

How it pulls: creeps clockwise until the line is taut (> 1 N·m), then each step holds a stiff damped spring (kp 50, kd 1.5) aimed T/kp past the arm, so a broken line lets the arm travel at most T/kp (7° at 6 N·m) and the tool aborts after 2.9°. The spring centre follows a slowly creeping line at ≤ 1.15°/s (knots and hooks settle; the first try sagged from 1.0 to 0.55 N·m without this).

| Step | Asked | Motor's torque reading | Scale |
|---|---|---|---|
| 1–5 | 1–5 N·m | 1.02, 2.07, 3.07, 4.07, 5.06 | "about right" (the builder, from video) |
| 6 | 6 N·m | 6.05 | **~6.1 kg → 6.0 N·m** |

- **Verdict: the RS01's torque reading is honest to about 1%** at the output, up to 6 N·m (its continuous rating), so the sim's torque model and limits carry over. 25.9 → 26.6 °C over 40 s.
- The arm drifted back 2–3° during steps 2 and 5 while still pulling: something on the line side (anchor/strap) shifting. Close to the 2.9° trip; make the anchor solid (A2 on the T1 tile) before longer or harder pulls.
- **Thermal hold 2026-11-23** (`--levels 2,4,6 --hold 4 --last-hold 120`, log `pi/logs/scale_hold6.csv`): **6 N·m for 2 min, 26.6 → 33.3 °C**, still climbing about 3.5–4 °C/min at the end, no faults. Motor torque held 5.9–6.3 N·m throughout. The line side gave about 12° (2 cm at the hole) in the first 15 s, then held; the slow-follow spring absorbed it. The walk's hottest motor runs at about 55% of 6 N·m RMS, so roughly 30% of this heating rate (heat ∝ torque²).
- **8 N·m hold 2026-11-23** (the builder's call: "5 mins … 8"; `--levels 2,4,6,7,8 --search 25 --hold 4 --last-hold 300`, log `pi/logs/scale_hold8.csv`): held **8 N·m (≈ 8.2 kg on the 100 mm hole) for 4 min 6 s**, 33.9 → **57.3 °C**, then the tool's gentle 57 °C stop ended it (5-min target not reached, as predicted). Torque steady 7.7–8.3 N·m, no faults. Heating about **6.3 °C/min** once warm (vs ~4 °C/min at 6 N·m: ratio 1.6, torque² predicts 1.8). The wire settled 3° in the first 15 s, then held.
- **Surface vs reported temperature:** right after the hold the builder measured **~145 °F (63 °C) on the stainless output side** (the top; motor lies output-up), the hottest part he found, while the motor reported 57.3 °C. Its sensor isn't at the hottest spot, and IR thermometers read shiny metal low, so treat the reported temperature as **at least ~6 °C under the real surface temperature** (and the windings hotter again) when setting limits. Parts touching the output need heat margin: PETG (A1 arm) softens around 80 °C, PLA around 60 °C; motor-touching robot parts stay ABS.
- **What it means:** 8 N·m is 1.33× the continuous rating and the RS01 sustained it for 4 minutes from room temperature with a 60 °C cap (its own fault limit is higher). Walking's hottest motor (~3.3 N·m RMS in sim) heats at roughly (3.3/8)² × 6.3 ≈ 1 °C/min from cold and should level off; stairs and long leash pulls are where heat will matter.
- Not yet tested: anything above 8 N·m. (Steady temperature: see the soak below.)

### Heat soak (`soak` command, 2026-11-29; Robot Lab button "Heat soak (stop post)")
The hook scale went back, so the long heat test presses the arm on a **stop post** instead of pulling a scale line. `soak --torque 3.5 --minutes 30` (caps: 6 N·m, the continuous rating; 60 min): feels for the post both ways, then the same hold as `scale` (spring aimed T/kp past the arm, slow follow) and the same safety (gentle end at 57 °C, abort at 60 °C, abort if the arm jumps 2.9° or creeps 20°). A progress line every 30 s (minutes, °C, torque, arm), charted live on the run page. After 10 s of a hold longer than 2 min the CSV keeps 1 row in 10 (10 Hz), so an hour is ~36k rows. Result: start/end temperature and the warming rate over the last 5 min ("levelled off" below 0.1 °C/min). Checked offline against a simulated motor and post (refusals, no post, 45 min levelling, 57 °C stop) before first use.
- **Soak 2026-11-29 (M01, run #122):** 3.5 N·m asked (motor says 3.59) on a stop post for 30 min: **26.6 → 55.9 °C, still warming 0.6 °C/min** at the end (1.6 °C/min in the first 5 min, 1.0 at 10–15 min). Arm crept 0.8° into the TPU pad, no faults. Exponential fit (0.2 °C rms): **levels off near 70 °C reported** (68–71) with a ~26 min time constant; it would reach our 57 °C stop at ~32 min and 60 °C at ~39 min. Hotter than the earlier estimate (~1 °C/min, flattening in 20–30 min).
- **What it means:** heat ∝ torque², so the walk's hottest motor (~3.3 N·m RMS in sim) would level near 63 °C reported in a 27 °C room (case ~6 °C hotter), more on a hot day or inside closed brackets; a walk isn't a stall, though (rotation shares the heat across all three windings). Our 57/60 °C stops are our own caution limits, not the RS01's: the manual puts the **windings at 130 °C continuous, 180 °C peak** (the builder, 2026-11-29); the reported temperature reads below the case, so it is not the winding temperature. **The builder's robot rule: 60 °C (140 °F) reported is a warning point, not a stop.** In a hot climate, on a 95–110 °F day the same walk would sit ~70–80 °C reported, so airflow (fans) matters; next bench test is the same soak with a fan on the motor. Before long walks: find the RS01's real limit, keep the motor housings open to air in the brackets, and have the robot software watch temperatures and ease off before a limit.
- **Soak with a fan 2026-11-29 (M01, run #124):** same 3.5 N·m (motor says 3.60), 45 min, a **6-inch clip fan on low** blowing on the motor; garage 76–78 °F (24–26 °C). Started warm at 33.9 °C, **levelled off at ~41 °C by ~17 min** and stayed 40.6–41.3 for the last 25 min (0.00 °C/min at the end). Without the fan the same hold heads for ~70 °C. With the garage at ~25 °C, the rise above air drops from ~45 °C (plateau fit ~70 °C) to ~16 °C: **a gentle fan removes about two-thirds of the temperature rise.** Starting warmer doesn't change the level it settles at, only the early curve. A low-speed 6-inch fan is a gentle breeze, so a small robot fan aimed through a shroud has a fair chance of matching it.

## Protocol notes (for the next tool)
- Serial: 921600 baud, no handshake. **Do NOT send `AT+AT`** to the official adapter.
- Frame: `"AT" + uint32_be((ext_id << 3) | 0x04) + dlc + data + "\r\n"` (9 + DLC bytes).
- Extended ID: `(comm_type << 24) | (extra << 8) | device_id`. Our host ID is 0xFD.
- Command types: 0 get ID, 1 motion (MIT), 2 feedback, 3 enable, 4 disable, 6 set zero, 17 read param, 18 write param.
- Read param: data = `<HHL>(index, 0, 0)`; reply value at data[4:], little-endian.
- Parameters: run_mode 0x7005, limit_torque 0x700B, limit_spd 0x7017, limit_cur 0x7018, mechPos 0x7019, iqf 0x701A, mechVel 0x701B, VBUS 0x701C, canTimeout 0x7028, zero_sta 0x7029.
- RS01 feedback scaling: uint16 big-endian → position ±4π rad, velocity ±44 rad/s, torque ±17 N·m, temperature × 0.1 °C. Fault and mode bits are in the extra field.
- Sources: github.com/dawnmainak/Robstride_Control_Gui (protocol.py, transport.py, SOP.md; checked against the vendor's motor_zero.py) and github.com/ryo-0723/ros2_robstride_usb_can_bridge.

## Safety
- **Closing the serial port does NOT stop an enabled motor.** Disable it (type 4) or cut power.
- Before any motion tool: set `canTimeout` so the motor disables itself when commands stop. Start with low torque and speed limits, the motor clamped, and your hand near the PSU switch.

## Next steps
1. Wire it, run the checklist, power on: `scan` + `status` (read-only).
2. Then write the motion tool (separate, deliberate): enable → hold position → small moves → torque readback vs. the hook scale → hold ~5 N·m and watch temperature (validates the 6 N·m continuous rating).
3. Measure the sim-relevant numbers (friction, rotor inertia, response delay) so the simulator's actuator model can be checked against the real motor.
