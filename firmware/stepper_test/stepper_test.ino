// Stepper movement test for the 1D Ball Balancer V2
// Board: MKS Gen L (ATmega2560), select "Arduino Mega or Mega 2560" in the IDE.
// Serial Monitor: 115200 baud, line ending "Newline" (or "Both NL & CR").
//
// There is no endstop. The position at power-up / reset counts as 0 degrees,
// so level the beam by hand before you reset the board (or level it and send "z").
// All moves are limited to +-LIMIT_DEG around that zero.
//
// Type "h" for the command list.

// ---------------- configuration ----------------

// Driver socket the motor is plugged into (MKS Gen L uses the RAMPS 1.4 pin map).
// Default: X. Can be changed at runtime with the "socket" command.
struct Socket { const char *name; uint8_t step, dir, en; };
const Socket SOCKETS[] = {
  { "X",  54, 55, 38 },
  { "Y",  60, 61, 56 },
  { "Z",  46, 48, 62 },
  { "E0", 26, 28, 24 },
  { "E1", 36, 34, 30 },
};
const uint8_t NUM_SOCKETS = sizeof(SOCKETS) / sizeof(SOCKETS[0]);

const float MOTOR_FULL_STEPS = 200.0;  // 1.8 deg motor
const float MICROSTEPS       = 16.0;   // driver microstepping (jumpers / driver default)
const float GEAR_RATIO       = 3.0;    // 20T pulley -> hub, 3:1
const float LIMIT_DEG        = 15.0;   // soft limit around zero, beam angle

const float USTEPS_PER_DEG = MOTOR_FULL_STEPS * MICROSTEPS * GEAR_RATIO / 360.0;  // 26.67
const long  LIMIT_USTEPS   = (long)(LIMIT_DEG * USTEPS_PER_DEG);

// ---------------- state ----------------

uint8_t socketIdx   = 0;
bool    enabled     = false;
bool    invertDir   = false;
long    pos         = 0;     // microsteps relative to zero
long    jogSize     = 4;     // microsteps per "+" / "-"  (4 = 0.15 deg beam)
float   speedUps    = 200;   // microsteps per second   (200 = 7.5 deg/s beam)

const Socket &S() { return SOCKETS[socketIdx]; }

// ---------------- low level ----------------

void setupPins() {
  // put every socket's enable pin high (drivers off) so nothing else holds torque
  for (uint8_t i = 0; i < NUM_SOCKETS; i++) {
    pinMode(SOCKETS[i].en, OUTPUT);
    digitalWrite(SOCKETS[i].en, HIGH);
    pinMode(SOCKETS[i].step, OUTPUT);
    digitalWrite(SOCKETS[i].step, LOW);
    pinMode(SOCKETS[i].dir, OUTPUT);
  }
}

void setEnabled(bool on) {
  enabled = on;
  digitalWrite(S().en, on ? LOW : HIGH);  // enable is active LOW
  if (on) delay(5);                       // let the driver wake up
}

float posDeg() { return pos / USTEPS_PER_DEG; }

void printPos() {
  Serial.print(F("pos "));
  Serial.print(pos);
  Serial.print(F(" usteps = "));
  Serial.print(posDeg(), 3);
  Serial.println(F(" deg"));
}

// Abort check: any key arriving on serial stops a move.
// Line endings (CR/LF left over from the command itself) are ignored.
bool abortRequested() {
  bool stop = false;
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch != '\r' && ch != '\n') stop = true;
  }
  return stop;
}

// Move to an absolute microstep position at constant speed (with a short ramp).
// Returns false if it was stopped by a key press.
bool moveTo(long target) {
  if (target >  LIMIT_USTEPS) { target =  LIMIT_USTEPS; Serial.println(F("! clamped to +limit")); }
  if (target < -LIMIT_USTEPS) { target = -LIMIT_USTEPS; Serial.println(F("! clamped to -limit")); }
  if (target == pos) return true;
  if (!enabled) setEnabled(true);

  int dirSign = (target > pos) ? 1 : -1;
  bool dirLevel = (dirSign > 0) != invertDir;
  digitalWrite(S().dir, dirLevel ? HIGH : LOW);
  delayMicroseconds(5);

  long total = labs(target - pos);
  const float startUps = 40;                        // slow start / end speed
  const long  rampLen  = 40;                        // microsteps for ramp up / down
  for (long i = 0; i < total; i++) {
    long fromEnd = min(i, total - 1 - i);
    float v = speedUps;
    if (fromEnd < rampLen && speedUps > startUps)
      v = startUps + (speedUps - startUps) * fromEnd / rampLen;
    unsigned long period = (unsigned long)(1000000.0 / v);

    digitalWrite(S().step, HIGH);
    delayMicroseconds(3);
    digitalWrite(S().step, LOW);
    pos += dirSign;

    unsigned long t0 = micros();
    while (micros() - t0 < period - 3) {
      if (abortRequested()) {
        Serial.println(F("! stopped"));
        printPos();
        return false;
      }
    }
  }
  return true;
}

// ---------------- commands ----------------

void printHelp() {
  Serial.println(F("--- stepper test ---"));
  Serial.println(F("+ / -        jog one step of the jog size"));
  Serial.println(F("j <n>        jog size in microsteps (now shown by 'p')"));
  Serial.println(F("m <n>        move n microsteps (relative, +/-)"));
  Serial.println(F("a <deg>      go to beam angle (absolute, from zero)"));
  Serial.println(F("r <deg>      move beam angle relative"));
  Serial.println(F("w <deg> [n]  wiggle +-deg around current pos, n times (default 3)"));
  Serial.println(F("v <ups>      speed in microsteps/s (10..2000)"));
  Serial.println(F("z            set current position as zero"));
  Serial.println(F("e / d        enable / disable driver (d = motor free)"));
  Serial.println(F("i            invert direction"));
  Serial.println(F("socket <X|Y|Z|E0|E1>  driver socket the motor is in"));
  Serial.println(F("p            print status"));
  Serial.println(F("any key during a move stops it"));
}

void printStatus() {
  Serial.print(F("socket ")); Serial.print(S().name);
  Serial.print(F("  driver ")); Serial.print(enabled ? F("ON") : F("off"));
  Serial.print(F("  dir ")); Serial.println(invertDir ? F("inverted") : F("normal"));
  Serial.print(F("jog ")); Serial.print(jogSize);
  Serial.print(F(" usteps = ")); Serial.print(jogSize / USTEPS_PER_DEG, 3);
  Serial.print(F(" deg   speed ")); Serial.print(speedUps, 0);
  Serial.print(F(" usteps/s = ")); Serial.print(speedUps / USTEPS_PER_DEG, 2);
  Serial.println(F(" deg/s"));
  Serial.print(F("limit +-")); Serial.print(LIMIT_DEG, 1);
  Serial.print(F(" deg   ")); Serial.print(USTEPS_PER_DEG, 3);
  Serial.println(F(" usteps/deg"));
  printPos();
}

void handle(String line) {
  line.trim();
  if (line.length() == 0) return;

  char c = line.charAt(0);
  String arg = line.substring(1);
  arg.trim();

  if (line.startsWith("socket")) {
    String name = line.substring(6); name.trim(); name.toUpperCase();
    for (uint8_t i = 0; i < NUM_SOCKETS; i++) {
      if (name == SOCKETS[i].name) {
        bool wasOn = enabled;
        setEnabled(false);
        socketIdx = i;
        if (wasOn) setEnabled(true);
        Serial.print(F("socket ")); Serial.println(S().name);
        return;
      }
    }
    Serial.println(F("? use X, Y, Z, E0 or E1"));
    return;
  }

  switch (c) {
    case '+': moveTo(pos + jogSize); printPos(); break;
    case '-':
      if (arg.length() == 0) { moveTo(pos - jogSize); printPos(); }
      else Serial.println(F("? use m -<n> for relative moves"));
      break;
    case 'j': {
      long n = arg.toInt();
      if (n < 1 || n > 400) { Serial.println(F("? jog size 1..400")); break; }
      jogSize = n; printStatus(); break;
    }
    case 'm': moveTo(pos + arg.toInt()); printPos(); break;
    case 'a': moveTo(lround(arg.toFloat() * USTEPS_PER_DEG)); printPos(); break;
    case 'r': moveTo(pos + lround(arg.toFloat() * USTEPS_PER_DEG)); printPos(); break;
    case 'w': {
      float deg = arg.toFloat();
      int sp = arg.indexOf(' ');
      int n = (sp > 0) ? arg.substring(sp + 1).toInt() : 3;
      if (deg <= 0 || deg > LIMIT_DEG) { Serial.println(F("? w <deg> [n], deg 0..15")); break; }
      if (n < 1) n = 1;
      long center = pos;
      long amp = lround(deg * USTEPS_PER_DEG);
      for (int k = 0; k < n; k++) {
        if (!moveTo(center + amp)) break;
        if (!moveTo(center - amp)) break;
      }
      moveTo(center);
      printPos();
      break;
    }
    case 'v': {
      float v = arg.toFloat();
      if (v < 10 || v > 2000) { Serial.println(F("? speed 10..2000")); break; }
      speedUps = v; printStatus(); break;
    }
    case 'z': pos = 0; Serial.println(F("zero set")); printPos(); break;
    case 'e': setEnabled(true);  Serial.println(F("driver ON (holding)")); break;
    case 'd': setEnabled(false); Serial.println(F("driver off (free)")); break;
    case 'i': invertDir = !invertDir; printStatus(); break;
    case 'p': printStatus(); break;
    case 'h': case '?': printHelp(); break;
    default: Serial.println(F("? unknown, type h")); break;
  }
}

void setup() {
  setupPins();
  Serial.begin(115200);
  delay(200);
  Serial.println();
  printHelp();
  Serial.println(F("driver is off. level the beam by hand, then send + or e"));
  printStatus();
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handle(buf);
      buf = "";
    } else if (buf.length() < 40) {
      buf += ch;
    }
  }
}
