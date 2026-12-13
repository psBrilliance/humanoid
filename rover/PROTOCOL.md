# Rover serial protocol (Jetson ↔ Arduino)

These are short text lines over USB serial at **115200 baud**. Each line ends with `\n`, and `\r\n` is accepted too.
They are plain text, so you can type them into any serial monitor. The firmware lives in
`firmware/rover_drive/rover_core.h`, and the Jetson side in `bridge/link.py`.

## Checksums

A line may end in `*XX`. `XX` is the XOR of every byte before the `*`, written as two hex digits (the same idea as
NMEA). For example, `V 10 -20*78`.

- **Jetson to board:** the bridge always adds a checksum, and the board checks it if it's there. A line you type by
  hand without one is accepted, so the Serial Monitor stays usable.
- **Board to Jetson:** every line has a checksum. The bridge throws away any line without one or with a wrong one
  (startup noise, the wrong baud rate).

## Units

- **Ticks:** encoder counts with x2 decoding, which means every edge of channel A.
- **Ticks/s:** wheel speed in ticks per second.
- **PWM:** -255..255.
- **Times:** milliseconds on the board's clock.

The board knows nothing about metres. Wheel size, track width and signs live only on the Jetson, in `robot.toml`.

## Jetson → board

| Line | Meaning | Reply |
|---|---|---|
| `V <left_tps> <right_tps>` | Wheel speed targets in the board's own signs. The board's speed loop follows them with a ramp. Each `V` also keeps the watchdog fed. | `E CLAMP` if a value is above `MAX_TPS` (at most 2 a second) |
| `M <left_pwm> <right_pwm>` | Open-loop motor power with no speed loop. This is for bring-up and calibration. It also feeds the watchdog. | — |
| `S` | Stop now: targets, ramp and power all go to 0. | — |
| `P` | Ping. | `R … ping` |
| `Q` | Status. | `Q …` |
| `C` | Clear a latched fault (see `E FAULT`). | `Q …` |
| `K <kp> <ki> <kff>` | Set the speed-loop gains until the next reset. To keep them, put them in `robot.toml` and reflash. | `Q …` |

## Board → Jetson

| Line | When | Fields |
|---|---|---|
| `R <fw> <board> <driver> <reason>` | At boot (`boot`) and on `P` (`ping`) | Firmware version, `mega`/`uno`/`sim`, the motor driver type |
| `T <ms> <ticks_l> <ticks_r> <tps_l> <tps_r> <pwm_l> <pwm_r>` | 20 times a second | Tick counters (cumulative since boot, int32), measured ticks/s, power applied |
| `E <code> [detail]` | When something happens | See below |
| `Q <max_tps> <max_accel_tps_s> <watchdog_ms> <kp×1000> <ki×1000> <kff×1000> <stop_pressed> <watchdog_trips> <fault>` | On `Q`, `C` or `K` | The board's limits and state |

### Event codes

| Code | Meaning |
|---|---|
| `WATCHDOG <ms>` | No `V`/`M` for `WATCHDOG_MS` (500) while moving. The wheels ramp to a stop; after an `M` they stop at once. The next `V`/`M` moves again. |
| `CLAMP <l> <r>` | A `V` asked for more than `MAX_TPS`, so it was clamped. |
| `FAULT <name>` | The board has latched a fault and stopped. It refuses `V`/`M` (with the same event, at most 2 a second) until it gets `C` or resets. Opening the port resets an Uno or Mega, so a program that reconnects starts clean; if the cause is still there, the fault trips again within a second. There are two causes: `reversed_left`/`reversed_right` is at least 50% power while the wheel turns the other way for 0.3 s, which means the encoder or motor is wired backwards; `stall_left`/`stall_right` is at least 90% power without turning for 1 s. |
| `ESTOP button` | The stop button (A0 to GND) was pressed. The board stops and refuses `V`/`M` while it's held. |
| `BADSUM` | The checksum was wrong, so the line was ignored. |
| `BADCMD <what>` | An unknown command, wrong arguments (`args`), or a line longer than 48 bytes (`long`). |

### The simulator's extra line

The firmware simulator (`firmware/host/rover_sim`) also sends `X <x_um> <y_um> <theta_urad>`, the simulated
ground-truth pose. The real board never sends it.

## Rules the bridge follows

- **Keep it fed.** While moving, it resends `V` at least every 100 ms (`RoverBase` does 20 Hz). Silence means stop:
  the bridge stops by itself after `cmd_timeout_s`, and the firmware stops 0.5 s after the bridge goes quiet.
- **Opening the port resets an Uno or Mega.** The bridge waits for `R … boot`, which comes after about 1.5 s of
  bootloader. If none comes, it sends `P`.
- **A second `R … boot` while running** means the board reset, perhaps from a brownout. Its counters restart at 0, so
  odometry takes the next reading as its new zero and the pose doesn't jump.
- **Stop is never decided by a language model.** `S`, the watchdog, the stop button and the motor-power switch are
  all plain code or wiring.

## Example

```
board : R 0.1.0 mega two_pwm boot*..
jetson: V 300 300*..                 (every 50 ms while moving)
board : T 61040 1520 1498 301 297 40 44*..
jetson: S*..
...silence while moving...
board : E WATCHDOG 512*..
```
