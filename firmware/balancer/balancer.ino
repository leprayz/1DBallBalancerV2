// Beam actuator firmware for the 1D Ball Balancer V2
// Board: MKS Gen L (ATmega2560), "Arduino Mega or Mega 2560" in the IDE. Motor in the X socket.
//
// The laptop (vision/balance.py) runs the camera and the controller and sends beam angle targets.
// This firmware only moves the beam: smooth, acceleration-limited motion to the latest target, driven
// by a 20 kHz timer interrupt, so step timing never depends on serial traffic.
//
// Serial 250000 baud, one command per line:
//   T<deg>      go to beam angle (clamped to +-LIMIT). Answer: "P <pos_usteps> <vel_usteps_per_s>"
//   E / D       driver on (holding) / off (beam free)
//   Z<deg>      the current position is this angle (zero calibration from the camera); only when stopped
//   V<deg/s>    top speed            A<deg/s^2>  acceleration
//   I<0|1>      motor direction normal / inverted
//   W<ms>       watchdog: stop when no T command arrives for this long (0 = off, default 300)
//   ?           status line "S ..."
//
// Safety: no endstop, so the position at power-up counts as 0 until Z sets it. Every target is
// clamped to +-LIMIT_DEG. If T commands stop arriving (laptop crashed, cable pulled) the beam
// decelerates to a stop and holds.

#include <avr/interrupt.h>

// ---------------- configuration ----------------
const float MOTOR_FULL_STEPS = 200.0;
const float MICROSTEPS       = 16.0;
const float GEAR_RATIO       = 3.0;
const float USTEPS_PER_DEG   = MOTOR_FULL_STEPS * MICROSTEPS * GEAR_RATIO / 360.0;   // 26.67
const float LIMIT_DEG        = 15.0;

// X socket on the MKS Gen L / RAMPS pin map: STEP 54 = PF0, DIR 55 = PF1, EN 38 = PD7
#define STEP_PORT PORTF
#define STEP_BIT  0
#define DIR_PORT  PORTF
#define DIR_BIT   1
const uint8_t PIN_STEP = 54, PIN_DIR = 55, PIN_EN = 38;
const uint8_t OTHER_EN[] = {56, 62, 24, 30};     // Y, Z, E0, E1 enable pins: keep those drivers off

const uint32_t TICK_HZ = 20000;                    // step interrupt rate = highest step rate

// ---------------- shared with the interrupt ----------------
volatile long    posSteps = 0;        // microsteps, 0 = level after Z
volatile int32_t rateQ16  = 0;        // signed microsteps per tick, 16.16 fixed point
volatile bool    invertDir = false;

// ---------------- motion state (main loop) ----------------
float vel      = 0;                   // microsteps/s, current commanded velocity
float target   = 0;                   // microsteps
float vmax     = 150.0 * USTEPS_PER_DEG;
float accel    = 2000.0 * USTEPS_PER_DEG;
bool  enabled  = false;
unsigned long lastCmdMs = 0;
unsigned long watchdogMs = 300;
bool  streaming = false;              // a T command has arrived since the last stop
const long LIMIT_STEPS = (long)(LIMIT_DEG * USTEPS_PER_DEG);

ISR(TIMER1_COMPA_vect) {
  static uint32_t phase = 0;
  static int8_t dir = 1;
  static bool high = false;
  if (high) {                          // end the step pulse from the previous tick (pulse = 50 us)
    STEP_PORT &= ~_BV(STEP_BIT);
    high = false;
  }
  int32_t r = rateQ16;
  if (r == 0) return;
  int8_t want = r > 0 ? 1 : -1;
  if (want != dir) {                   // change direction, step from the next tick on (DIR setup time)
    dir = want;
    if ((dir > 0) != invertDir) DIR_PORT |= _BV(DIR_BIT); else DIR_PORT &= ~_BV(DIR_BIT);
    return;
  }
  phase += (uint32_t)(r > 0 ? r : -r);
  if (phase >= 65536UL) {
    phase -= 65536UL;
    long p = posSteps + dir;
    if (p > LIMIT_STEPS + 40 || p < -LIMIT_STEPS - 40) return;   // last-resort hard stop
    posSteps = p;
    STEP_PORT |= _BV(STEP_BIT);
    high = true;
  }
}

long readPos() {
  noInterrupts();
  long p = posSteps;
  interrupts();
  return p;
}

void setRate(float stepsPerSec) {
  int32_t q = (int32_t)(stepsPerSec * (65536.0 / TICK_HZ));
  noInterrupts();
  rateQ16 = q;
  interrupts();
}

void setEnabled(bool on) {
  enabled = on;
  digitalWrite(PIN_EN, on ? LOW : HIGH);
  if (!on) {
    vel = 0;
    setRate(0);
    target = readPos();
    streaming = false;
  }
}

// ---------------- motion planner, 1 kHz ----------------
// Velocity that still stops exactly at the target with the given deceleration, limited to vmax;
// the velocity moves toward it by at most accel*dt per step. Close to the target the profile ends in
// a short linear approach so it settles without chattering between microsteps.
void plan(float dt) {
  if (!enabled) return;
  float err = target - (float)readPos();
  float a = fabs(err);
  float vdes = sqrt(2.0 * accel * a);
  float vlin = a * 60.0;                         // 1/s, final approach
  if (vlin < vdes) vdes = vlin;
  if (vdes > vmax) vdes = vmax;
  if (err < 0) vdes = -vdes;
  if (a < 0.5) vdes = 0;
  float dv = vdes - vel;
  float lim = accel * dt;
  if (dv > lim) dv = lim;
  if (dv < -lim) dv = -lim;
  vel += dv;
  setRate(vel);
}

// ---------------- commands ----------------
void reportPos() {
  Serial.print('P'); Serial.print(' ');
  Serial.print(readPos()); Serial.print(' ');
  Serial.println((long)vel);
}

void status() {
  Serial.print(F("S pos ")); Serial.print(readPos() / USTEPS_PER_DEG, 3);
  Serial.print(F(" target ")); Serial.print(target / USTEPS_PER_DEG, 3);
  Serial.print(F(" en ")); Serial.print(enabled);
  Serial.print(F(" vmax ")); Serial.print(vmax / USTEPS_PER_DEG, 1);
  Serial.print(F(" accel ")); Serial.print(accel / USTEPS_PER_DEG, 0);
  Serial.print(F(" inv ")); Serial.print(invertDir);
  Serial.print(F(" wd ")); Serial.print(watchdogMs);
  Serial.print(F(" usteps_per_deg ")); Serial.println(USTEPS_PER_DEG, 4);
}

void handle(char *s) {
  char c = s[0];
  float x = atof(s + 1);
  switch (c) {
    case 'T': {
      if (!enabled) setEnabled(true);
      float t = x * USTEPS_PER_DEG;
      if (t > LIMIT_STEPS) t = LIMIT_STEPS;
      if (t < -LIMIT_STEPS) t = -LIMIT_STEPS;
      target = t;
      lastCmdMs = millis();
      streaming = true;
      reportPos();
      break;
    }
    case 'E': setEnabled(true); target = readPos(); Serial.println(F("OK E")); break;
    case 'D': setEnabled(false); Serial.println(F("OK D")); break;
    case 'Z':
      if (vel != 0) { Serial.println(F("! moving")); break; }
      noInterrupts(); posSteps = lround(x * USTEPS_PER_DEG); interrupts();
      target = readPos();
      Serial.println(F("OK Z"));
      break;
    case 'V': if (x > 1 && x <= 600) vmax = x * USTEPS_PER_DEG; status(); break;
    case 'A': if (x > 10 && x <= 20000) accel = x * USTEPS_PER_DEG; status(); break;
    case 'I': if (vel == 0) invertDir = (x != 0); status(); break;
    case 'W': watchdogMs = (unsigned long)x; status(); break;
    case '?': status(); break;
    default: Serial.println(F("? T E D Z V A I W ?")); break;
  }
}

void setup() {
  for (uint8_t i = 0; i < sizeof(OTHER_EN); i++) { pinMode(OTHER_EN[i], OUTPUT); digitalWrite(OTHER_EN[i], HIGH); }
  pinMode(PIN_EN, OUTPUT); digitalWrite(PIN_EN, HIGH);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT); digitalWrite(PIN_DIR, HIGH);
  Serial.begin(250000);

  noInterrupts();                      // Timer1: CTC, no prescaler, 20 kHz
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS10);
  OCR1A = F_CPU / TICK_HZ - 1;
  TIMSK1 = _BV(OCIE1A);
  interrupts();

  Serial.println(F("balancer ready"));
  status();
}

void loop() {
  static char buf[32];
  static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (n) { buf[n] = 0; handle(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    }
  }

  // watchdog: commands stopped -> decelerate to a stop and hold
  if (streaming && watchdogMs && millis() - lastCmdMs > watchdogMs) {
    streaming = false;
    float stopDist = vel * fabs(vel) / (2.0 * accel);
    target = readPos() + stopDist;
    Serial.println(F("! watchdog stop"));
  }

  static unsigned long lastUs = micros();
  unsigned long now = micros();
  if (now - lastUs >= 1000) {
    float dt = (now - lastUs) * 1e-6;
    if (dt > 0.01) dt = 0.01;
    lastUs = now;
    plan(dt);
  }
}
