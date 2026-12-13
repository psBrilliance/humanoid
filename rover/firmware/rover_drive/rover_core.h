// rover_core.h: the rover firmware's logic, in plain C++ with no Arduino headers.
//
// The same file runs on the Arduino (rover_drive.ino adds the pins, interrupts and Serial) and on the PC
// (../host/rover_sim.cpp adds a simulated motor, so ./check rover tests this exact code). Protocol: rover/PROTOCOL.md.
//
// Safety, in order:
//   motors off at reset (the .ino sets the driver pins low before anything else);
//   the stop button (A0 to GND) stops and refuses motion while held;
//   a fault latch: a wheel driven hard the wrong way (encoder wired backwards) or at full power without turning
//     (stalled) stops everything until a C command;
//   the watchdog: no V/M command for WATCHDOG_MS while moving ramps the wheels to a stop (E WATCHDOG);
//   every wheel target is clamped to MAX_TPS and ramped at MAX_ACCEL_TPS_S.
// Ticks: x2 decoding (every edge of channel A), cumulative since boot, int32, wrap-safe for the reader.
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

#define ROVER_FW "0.1.0"
#define RC_LINE_MAX 48  // longest command line accepted (bytes, without the newline)
#define RC_OUT_MAX 80   // longest line sent

typedef void (*rc_emit_fn)(const char *text, uint8_t len);

enum RcFault : uint8_t { RC_OK = 0, RC_STALL_L, RC_STALL_R, RC_REVERSED_L, RC_REVERSED_R };

static inline float rc_clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static inline uint8_t rc_checksum(const char *s, uint8_t n) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

static inline int rc_hex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static inline bool rc_parse_long(const char *s, int32_t *out) {
  bool neg = false;
  if (*s == '-' || *s == '+') neg = *s++ == '-';
  if (!*s) return false;
  int32_t v = 0;
  for (; *s; s++) {
    if (*s < '0' || *s > '9' || v > 99999999L) return false;
    v = v * 10 + (*s - '0');
  }
  *out = neg ? -v : v;
  return true;
}

static inline bool rc_parse_float(const char *s, float *out) {  // [-]digits[.digits], what the bridge sends
  bool neg = false, digits = false;
  if (*s == '-' || *s == '+') neg = *s++ == '-';
  float v = 0, scale = 1;
  for (; *s >= '0' && *s <= '9'; s++, digits = true) v = v * 10 + (*s - '0');
  if (*s == '.')
    for (s++; *s >= '0' && *s <= '9'; s++, digits = true) v += (*s - '0') * (scale *= 0.1f);
  if (*s || !digits) return false;
  *out = neg ? -v : v;
  return true;
}

struct RcWheel {
  float target = 0;   // ticks/s asked for (already clamped)
  float ramped = 0;   // the target after the acceleration limit: what the loop follows
  float integ = 0;    // PI integral (ticks)
  float meas = 0;     // measured ticks/s, lightly filtered
  int32_t ticks = 0;  // cumulative since boot, after INVERT_*_ENCODER
  int32_t last_raw = 0;
  int16_t pwm = 0;      // output, -PWM_MAX..PWM_MAX
  int16_t pwm_cmd = 0;  // M (open-loop) command
  uint16_t sat_ms = 0;  // time at >= 90% power without moving the commanded way
  uint16_t rev_ms = 0;  // time at >= 50% power while moving the other way
};

class RoverCore {
 public:
  float kp = KP, ki = KI, kff = KFF;
  RcWheel w[2];  // 0 = left, 1 = right
  bool pwm_mode = false, stop_pressed = false, wd_tripped = false;
  uint8_t fault = RC_OK;
  uint16_t wd_trips = 0;

  void begin(rc_emit_fn emit, const char *board, uint32_t now_ms, int32_t raw_l, int32_t raw_r) {
    emit_ = emit;
    board_ = board;
    last_cmd_ms_ = now_ms;
    w[0].last_raw = raw_l;
    w[1].last_raw = raw_r;
    banner("boot");
  }

  // One received byte. Lines end with \n or \r; an optional *XX (XOR of the bytes before it, hex) is checked.
  void feed(char c, uint32_t now_ms) {
    if (c == '\n' || c == '\r') {
      if (overflow_) {
        overflow_ = false;
        len_ = 0;
        event("BADCMD", "long");
      } else if (len_) {
        buf_[len_] = 0;
        handle(buf_, now_ms);
        len_ = 0;
      }
      return;
    }
    if (len_ >= RC_LINE_MAX) {
      overflow_ = true;
      return;
    }
    buf_[len_++] = c;
  }

  // Call at CONTROL_HZ with the raw encoder counters; then apply pwm(0), pwm(1).
  void control(uint32_t now_ms, int32_t raw_l, int32_t raw_r, bool stop_button) {
    const float dt = 1.0f / CONTROL_HZ;
    const uint16_t step_ms = 1000 / CONTROL_HZ;
    const int32_t raw[2] = {raw_l, raw_r};
    const bool inv[2] = {INVERT_LEFT_ENCODER, INVERT_RIGHT_ENCODER};
    for (uint8_t i = 0; i < 2; i++) {
      int32_t d = (int32_t)((uint32_t)raw[i] - (uint32_t)w[i].last_raw);
      w[i].last_raw = raw[i];
      if (inv[i]) d = -d;
      w[i].ticks = (int32_t)((uint32_t)w[i].ticks + (uint32_t)d);
      w[i].meas = 0.5f * w[i].meas + 0.5f * (float)d * CONTROL_HZ;
    }

    if (stop_button && !stop_pressed) {
      stop_now();
      event("ESTOP", "button");
    }
    stop_pressed = stop_button;

    if (active() && !wd_tripped && (uint32_t)(now_ms - last_cmd_ms_) > WATCHDOG_MS) {
      wd_tripped = true;
      wd_trips++;
      char age[12];
      snprintf(age, sizeof age, "%lu", (unsigned long)(now_ms - last_cmd_ms_));
      event("WATCHDOG", age);
      if (pwm_mode) stop_now();  // open loop: stop at once
      else w[0].target = w[1].target = 0;  // speed loop: ramp down at MAX_ACCEL_TPS_S
    }

    for (uint8_t i = 0; i < 2; i++) {
      RcWheel &k = w[i];
      if (fault || stop_pressed) {
        k.pwm = 0;
        continue;
      }
      if (pwm_mode) {
        k.pwm = k.pwm_cmd;
      } else {
        const float step = (float)MAX_ACCEL_TPS_S * dt;
        k.ramped += rc_clampf(k.target - k.ramped, -step, step);
        if (k.target == 0 && k.ramped == 0) {
          k.pwm = 0;
          k.integ = 0;
        } else {
          const float err = k.ramped - k.meas;
          if (ki > 0) k.integ = rc_clampf(k.integ + err * dt, -PWM_MAX / ki, PWM_MAX / ki);
          else k.integ = 0;
          float u = kff * k.ramped + kp * err + ki * k.integ;
          if (DEADBAND_PWM > 0) u += k.ramped > 0 ? DEADBAND_PWM : -DEADBAND_PWM;
          u = rc_clampf(u, -PWM_MAX, PWM_MAX);
          k.pwm = (int16_t)(u >= 0 ? u + 0.5f : u - 0.5f);
        }
      }
      const float power = k.pwm >= 0 ? k.pwm : -k.pwm;
      const float along = k.pwm >= 0 ? k.meas : -k.meas;  // speed in the direction it is pushed
      k.rev_ms = (power >= 0.5f * PWM_MAX && along < -0.05f * MAX_TPS) ? k.rev_ms + step_ms : 0;
      k.sat_ms = (power >= 0.9f * PWM_MAX && along < 0.1f * MAX_TPS) ? k.sat_ms + step_ms : 0;
      if (k.rev_ms >= 300) trip(i ? RC_REVERSED_R : RC_REVERSED_L);
      else if (k.sat_ms >= 1000) trip(i ? RC_STALL_R : RC_STALL_L);
    }

    tel_acc_ += TELEMETRY_HZ;
    if (tel_acc_ >= CONTROL_HZ) {
      tel_acc_ -= CONTROL_HZ;
      char p[RC_OUT_MAX];
      snprintf(p, sizeof p, "T %lu %ld %ld %ld %ld %d %d", (unsigned long)now_ms, (long)w[0].ticks, (long)w[1].ticks,
               (long)lroundf(w[0].meas), (long)lroundf(w[1].meas), (int)w[0].pwm, (int)w[1].pwm);
      send(p);
    }
  }

  int16_t pwm(uint8_t side) const { return w[side].pwm; }
  bool moving() const { return w[0].pwm != 0 || w[1].pwm != 0; }

  const char *fault_name() const {
    switch (fault) {
      case RC_STALL_L: return "stall_left";
      case RC_STALL_R: return "stall_right";
      case RC_REVERSED_L: return "reversed_left";
      case RC_REVERSED_R: return "reversed_right";
      default: return "none";
    }
  }

  // Send one line: payload + *XX + \n.
  void send(const char *payload) {
    static const char hex[] = "0123456789ABCDEF";
    char out[RC_OUT_MAX];
    size_t n = strlen(payload);
    if (n > RC_OUT_MAX - 4) n = RC_OUT_MAX - 4;
    memcpy(out, payload, n);
    const uint8_t c = rc_checksum(out, (uint8_t)n);
    out[n++] = '*';
    out[n++] = hex[c >> 4];
    out[n++] = hex[c & 15];
    out[n++] = '\n';
    emit_(out, (uint8_t)n);
  }

 private:
  rc_emit_fn emit_ = nullptr;
  const char *board_ = "?";
  char buf_[RC_LINE_MAX + 1];
  uint8_t len_ = 0;
  bool overflow_ = false;
  uint32_t last_cmd_ms_ = 0, last_refuse_ms_ = 0, last_clamp_ms_ = 0;
  bool refused_once_ = false, clamped_once_ = false;
  uint16_t tel_acc_ = 0;

  bool active() const {
    for (uint8_t i = 0; i < 2; i++)
      if (pwm_mode ? w[i].pwm_cmd != 0 : (w[i].target != 0 || w[i].ramped != 0)) return true;
    return false;
  }

  void stop_now() {
    pwm_mode = false;
    for (uint8_t i = 0; i < 2; i++) {
      w[i].target = w[i].ramped = w[i].integ = 0;
      w[i].pwm = w[i].pwm_cmd = 0;
    }
  }

  void trip(uint8_t f) {
    fault = f;
    stop_now();
    event("FAULT", fault_name());
  }

  void event(const char *code, const char *detail) {
    char p[RC_OUT_MAX];
    snprintf(p, sizeof p, detail[0] ? "E %s %s" : "E %s", code, detail);
    send(p);
  }

  void banner(const char *reason) {
    char p[RC_OUT_MAX];
    snprintf(p, sizeof p, "R %s %s %s %s", ROVER_FW, board_, DRIVER_NAME, reason);
    send(p);
  }

  void status() {
    char p[RC_OUT_MAX];
    snprintf(p, sizeof p, "Q %ld %ld %u %ld %ld %ld %d %u %s", (long)MAX_TPS, (long)MAX_ACCEL_TPS_S,
             (unsigned)WATCHDOG_MS, (long)lroundf(kp * 1000), (long)lroundf(ki * 1000), (long)lroundf(kff * 1000),
             (int)stop_pressed, (unsigned)wd_trips, fault_name());
    send(p);
  }

  // Rate-limited (2 per second) so a stream of refused commands doesn't flood the link.
  bool refuse_ok(uint32_t now_ms) {
    if (refused_once_ && (uint32_t)(now_ms - last_refuse_ms_) < 500) return false;
    refused_once_ = true;
    last_refuse_ms_ = now_ms;
    return true;
  }

  void handle(char *s, uint32_t now_ms) {
    char *star = strrchr(s, '*');
    if (star) {
      const int hi = rc_hex(star[1]), lo = hi >= 0 ? rc_hex(star[2]) : -1;
      if (hi < 0 || lo < 0 || star[3] != 0 || rc_checksum(s, (uint8_t)(star - s)) != (uint8_t)(hi * 16 + lo)) {
        event("BADSUM", "");
        return;
      }
      *star = 0;
    }
    char *tok[5];
    uint8_t n = 0;
    for (char *p = strtok(s, " "); p && n < 5; p = strtok(nullptr, " ")) tok[n++] = p;
    if (n == 0) return;
    if (tok[0][1] != 0) {
      event("BADCMD", tok[0]);
      return;
    }
    switch (tok[0][0]) {
      case 'V':
      case 'M': {
        int32_t a, b;
        if (n != 3 || !rc_parse_long(tok[1], &a) || !rc_parse_long(tok[2], &b)) {
          event("BADCMD", "args");
          return;
        }
        if (fault || stop_pressed) {
          if (refuse_ok(now_ms)) event(fault ? "FAULT" : "ESTOP", fault ? fault_name() : "button");
          return;
        }
        last_cmd_ms_ = now_ms;
        wd_tripped = false;
        if (tok[0][0] == 'V') set_targets(a, b, now_ms);
        else set_pwm(a, b);
        return;
      }
      case 'S':
        stop_now();
        return;
      case 'P':
        banner("ping");
        return;
      case 'Q':
        status();
        return;
      case 'C':
        fault = RC_OK;
        for (uint8_t i = 0; i < 2; i++) w[i].sat_ms = w[i].rev_ms = 0;
        status();
        return;
      case 'K': {
        float g[3];
        for (uint8_t i = 0; i < 3; i++)
          if (n != 4 || !rc_parse_float(tok[i + 1], &g[i]) || g[i] < 0 || g[i] > 100) {
            event("BADCMD", "args");
            return;
          }
        kp = g[0];
        ki = g[1];
        kff = g[2];
        status();
        return;
      }
      default:
        event("BADCMD", tok[0]);
    }
  }

  void set_targets(int32_t l, int32_t r, uint32_t now_ms) {
    const int32_t lim = MAX_TPS;
    const bool clamped = l > lim || l < -lim || r > lim || r < -lim;
    if (clamped) {
      char d[24];
      snprintf(d, sizeof d, "%ld %ld", (long)l, (long)r);
      if (!clamped_once_ || (uint32_t)(now_ms - last_clamp_ms_) >= 500) {
        clamped_once_ = true;
        last_clamp_ms_ = now_ms;
        event("CLAMP", d);
      }
      l = l > lim ? lim : (l < -lim ? -lim : l);
      r = r > lim ? lim : (r < -lim ? -lim : r);
    }
    if (pwm_mode) {  // from open loop to the speed loop: start the ramp where the wheels are
      pwm_mode = false;
      for (uint8_t i = 0; i < 2; i++) {
        w[i].ramped = w[i].meas;
        w[i].integ = 0;
        w[i].pwm_cmd = 0;
      }
    }
    w[0].target = (float)l;
    w[1].target = (float)r;
  }

  void set_pwm(int32_t l, int32_t r) {
    const int32_t m = PWM_MAX;
    pwm_mode = true;
    w[0].pwm_cmd = (int16_t)(l > m ? m : (l < -m ? -m : l));
    w[1].pwm_cmd = (int16_t)(r > m ? m : (r < -m ? -m : r));
    for (uint8_t i = 0; i < 2; i++) w[i].target = w[i].ramped = w[i].integ = 0;
  }
};
