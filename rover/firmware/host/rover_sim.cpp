// rover_sim.cpp: the rover firmware (rover_core.h, unchanged) on the PC, driving two simulated motors in real time.
// Talks the rover protocol on stdin/stdout, so the bridge can use it through a pseudo-terminal exactly like the real
// board (rover/bridge/simport.py does that; ./check rover and `rover_cli.py --sim` use it).
//
// Also sends the simulated ground truth after every control step, a line the real board never sends:
//   X <x_um> <y_um> <theta_urad>      (base_link pose in the odom frame, micrometres and microradians)
//
// Motor model (per wheel, 1 ms steps): speed follows the PWM with a first-order lag; PWM inside the deadband does
// nothing; the encoder counts whole ticks of shaft travel.
//   --m-per-tick F --track F          geometry for the ground truth (from robot.toml)
//   --free-tps F                      ticks/s at full PWM (default 2200)
//   --tau F                           motor time constant, s (default 0.08)
//   --deadband N                      PWM below which the motor doesn't turn (default 15)
//   --right-gain F                    right motor strength relative to the left (default 0.9: it is weaker)
//   --mirror-right                    the right motor is mounted mirrored: +PWM turns its wheel backwards
//   --flip-right-encoder              the right encoder is wired backwards: +PWM counts down
//
// Build: g++ -std=c++17 -O2 -Wall -Wextra -I../rover_drive -o build/rover_sim rover_sim.cpp

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

#include <chrono>

#include "rover_core.h"

static void emit(const char *text, uint8_t len) {
  while (len) {
    const ssize_t n = write(1, text, len);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN) continue;
      exit(0);  // the other end is gone
    }
    text += n;
    len -= (uint8_t)n;
  }
}

struct Motor {
  double speed = 0;  // shaft ticks/s
  double pos = 0;    // shaft ticks
  double gain = 1;
  int dir = 1;  // +1, or -1 for a mirrored mount (wheel motion vs shaft motion)
  int enc = 1;  // +1, or -1 for an encoder wired backwards
};

int main(int argc, char **argv) {
  double m_per_tick = 0.0003094, track = 0.18, free_tps = 2200, tau = 0.08;
  int deadband = 15;
  Motor m[2];
  m[1].gain = 0.9;
  for (int i = 1; i < argc; i++) {
    const char *a = argv[i];
    const char *v = i + 1 < argc ? argv[i + 1] : "0";
    if (!strcmp(a, "--m-per-tick")) m_per_tick = atof(v), i++;
    else if (!strcmp(a, "--track")) track = atof(v), i++;
    else if (!strcmp(a, "--free-tps")) free_tps = atof(v), i++;
    else if (!strcmp(a, "--tau")) tau = atof(v), i++;
    else if (!strcmp(a, "--deadband")) deadband = atoi(v), i++;
    else if (!strcmp(a, "--right-gain")) m[1].gain = atof(v), i++;
    else if (!strcmp(a, "--mirror-right")) m[1].dir = -1;
    else if (!strcmp(a, "--flip-right-encoder")) m[1].enc = -1;
    else {
      fprintf(stderr, "rover_sim: unknown option %s\n", a);
      return 2;
    }
  }
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);

  using clk = std::chrono::steady_clock;
  const auto t0 = clk::now();
  auto now_ms = [&]() { return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(clk::now() - t0).count(); };
  const auto period = std::chrono::microseconds(1000000 / CONTROL_HZ);
  auto next = t0 + period;

  RoverCore core;
  core.begin(emit, "sim", now_ms(), 0, 0);
  double x = 0, y = 0, th = 0;
  int16_t pwm[2] = {0, 0};

  for (;;) {
    auto wait = std::chrono::duration_cast<std::chrono::microseconds>(next - clk::now()).count();
    if (wait < 0) wait = 0;
    fd_set rd;
    FD_ZERO(&rd);
    FD_SET(0, &rd);
    timeval tv = {(time_t)(wait / 1000000), (suseconds_t)(wait % 1000000)};
    if (select(1, &rd, nullptr, nullptr, &tv) > 0) {
      char buf[256];
      const ssize_t n = read(0, buf, sizeof buf);
      if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) return 0;  // the other end closed
      for (ssize_t i = 0; i < n; i++) core.feed(buf[i], now_ms());
    }
    if (clk::now() < next) continue;

    // Physics for one control period with the PWM the board was putting out (zero-order hold).
    const int steps = 1000 / CONTROL_HZ;
    const double dt = 0.001;
    for (int s = 0; s < steps; s++) {
      double wheel_mps[2];
      for (int i = 0; i < 2; i++) {
        const int p = abs(pwm[i]) <= deadband ? 0 : pwm[i];
        const double want = (double)p / PWM_MAX * free_tps * m[i].gain;
        m[i].speed += (want - m[i].speed) * dt / tau;
        m[i].pos += m[i].speed * dt;
        wheel_mps[i] = m[i].speed * m[i].dir * m_per_tick;
      }
      const double ds = (wheel_mps[0] + wheel_mps[1]) / 2 * dt, dth = (wheel_mps[1] - wheel_mps[0]) / track * dt;
      x += ds * cos(th + dth / 2);
      y += ds * sin(th + dth / 2);
      th = atan2(sin(th + dth), cos(th + dth));
    }
    const int32_t raw_l = (int32_t)floor(m[0].pos) * m[0].enc, raw_r = (int32_t)floor(m[1].pos) * m[1].enc;
    core.control(now_ms(), raw_l, raw_r, false);
    pwm[0] = core.pwm(0);
    pwm[1] = core.pwm(1);
    char p[64];
    snprintf(p, sizeof p, "X %ld %ld %ld", lround(x * 1e6), lround(y * 1e6), lround(th * 1e6));
    core.send(p);

    next += period;
    if (clk::now() - next > 5 * period) next = clk::now() + period;  // stalled (debugger, loaded PC): resync
  }
}
