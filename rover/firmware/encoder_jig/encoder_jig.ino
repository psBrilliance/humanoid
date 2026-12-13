// encoder_jig.ino: an Arduino Uno pretending to be the rover's two wheel encoders, so the rover's board (the Mega)
// can be tested on the bench with no motors. Bench steps: rover/bench/README.md.
//
// Wiring, straight across (jig pin -> rover pin): D2 -> D2 (left A), D4 -> D4 (left B), D3 -> D3 (right A),
// D5 -> D5 (right B), GND -> GND. Nothing else: no motor power anywhere near this test.
// In the jig's serial monitor (115200 baud, newline): "J <left_ticks_per_s> <right_ticks_per_s>", e.g. "J 500 -250".
// It prints "jig <left_tps> <right_tps> <left_ticks> <right_ticks>" twice a second: the rover's T lines should count
// the same ticks (x2 decoding: one tick per edge of channel A) and report the same ticks/s.
//
// One USB cable is enough: the cable goes to the rover's board, and the jig is powered from it (rover 5V -> jig 5V,
// plus the GND wire). With no J command it plays AUTO_PATTERN on its own, over and over, so the rover's telemetry
// can be checked against known speeds. The first J command switches the pattern off.

const uint8_t PIN_A[2] = {2, 3}, PIN_B[2] = {4, 5};
long tps[2] = {0, 0};
long ticks[2] = {0, 0};
uint8_t phase[2] = {0, 0};      // quadrature state 0..3: (A,B) = 00, 10, 11, 01 going forward (A leads B)
uint32_t last_step[2] = {0, 0};
char line[32];
uint8_t len = 0;

// {left_tps, right_tps, milliseconds}: forward + backward on each side, both speeds, then a pause
const long AUTO_PATTERN[][3] = {{500, -250, 4000}, {-300, 700, 4000}, {0, 0, 2000}};
const uint8_t AUTO_STEPS = sizeof AUTO_PATTERN / sizeof AUTO_PATTERN[0];
bool auto_mode = true;
uint8_t auto_step = 0;
uint32_t auto_since = 0;

void write_phase(uint8_t w) {
  digitalWrite(PIN_A[w], (phase[w] == 1 || phase[w] == 2) ? HIGH : LOW);
  digitalWrite(PIN_B[w], (phase[w] == 2 || phase[w] == 3) ? HIGH : LOW);
}

void step(uint8_t w, bool forward) {
  const uint8_t before = phase[w];
  phase[w] = (phase[w] + (forward ? 1 : 3)) & 3;
  write_phase(w);
  const bool a_before = before == 1 || before == 2, a_after = phase[w] == 1 || phase[w] == 2;
  if (a_before != a_after) ticks[w] += forward ? 1 : -1;
}

void setup() {
  for (uint8_t w = 0; w < 2; w++) {
    pinMode(PIN_A[w], OUTPUT);
    pinMode(PIN_B[w], OUTPUT);
    write_phase(w);
  }
  Serial.begin(115200);
  Serial.println(F("jig ready: J <left_tps> <right_tps> (until then: the auto pattern)"));
  tps[0] = AUTO_PATTERN[0][0];
  tps[1] = AUTO_PATTERN[0][1];
  auto_since = millis();
}

void handle() {
  line[len] = 0;
  char *p = line;
  if (*p == 'J' || *p == 'j') {
    long l = strtol(p + 1, &p, 10), r = strtol(p, &p, 10);
    tps[0] = constrain(l, -20000L, 20000L);
    tps[1] = constrain(r, -20000L, 20000L);
    auto_mode = false;
  }
  len = 0;
}

void loop() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) handle();
    } else if (len < sizeof line - 1) {
      line[len++] = c;
    }
  }
  if (auto_mode && millis() - auto_since >= (uint32_t)AUTO_PATTERN[auto_step][2]) {
    auto_since += AUTO_PATTERN[auto_step][2];
    auto_step = (auto_step + 1) % AUTO_STEPS;
    tps[0] = AUTO_PATTERN[auto_step][0];
    tps[1] = AUTO_PATTERN[auto_step][1];
  }
  const uint32_t now = micros();
  for (uint8_t w = 0; w < 2; w++) {
    if (tps[w] == 0) {
      last_step[w] = now;
      continue;
    }
    const uint32_t period = 500000UL / (uint32_t)labs(tps[w]);  // 2 quadrature steps per tick
    if (now - last_step[w] >= period) {
      last_step[w] += period;
      if (now - last_step[w] > 10 * period) last_step[w] = now;
      step(w, tps[w] > 0);
    }
  }
  static uint32_t last_print = 0;
  if (millis() - last_print >= 500) {
    last_print = millis();
    Serial.print(auto_mode ? F("jig auto ") : F("jig "));
    Serial.print(tps[0]);
    Serial.print(' ');
    Serial.print(tps[1]);
    Serial.print(' ');
    Serial.print(ticks[0]);
    Serial.print(' ');
    Serial.println(ticks[1]);
  }
}
