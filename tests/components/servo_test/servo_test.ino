// tests/components/servo_test
// Component unit test for the 5 finger servos, and the tool for tuning
// SERVO_OPEN_DEG / SERVO_CLOSED_DEG in shared/src/config.h.
// Tuning (requirement R3): select a finger, press + / - until the finger is fully
// straight, note the angle; repeat for fully bent. Put each value in config.h about
// 5 degrees short of where the finger stops, so the servo never buzzes against a stop.
// Servos on the external supply, grounds tied. Serial Monitor at 115200.
//
// Nothing moves at power-on: no servo gets a signal until you first move it.
// A servo can't report where it is, so its first move starts from LAX_DEG,
// the fully lax end it is assumed to be resting at (180 = counterclockwise for
// most fingers; the index servo is mounted the other way, so its lax end is 0).
// If a guess is off, that servo jumps to LAX_DEG on its first move, which only
// loosens the finger. + / > / ] always loosen and - / < / [ always curl, whichever
// way a servo is mounted; printed angles are the real servo angles for config.h.
//
// Commands:
//   1-5   select finger (thumb..pinky)       + / -  selected finger 5 deg lax / curl
//   > / < selected finger 1 deg lax / curl    x      release selected (no signal)
//   l     all fingers to LAX_DEG (fully lax), one at a time
//   f     all fingers glide to the fully curled end (0, or 180 for the index): a
//         full fist. Pull the supply plug if a servo buzzes: that finger stops early
//   =N    selected finger glides to servo angle N (e.g. =120)
//   *N    all fingers glide to the same curl as angle N on a normal finger
//         (e.g. *150; the index goes to 180 - N)
//   ] / [ all fingers 5 deg more lax / more curled
//   #     print the current pose as finger values (0 = open .. FINGER_MAX = closed,
//         relative to config.h), the units the hand's messages use
//   o / c selected finger to config open / closed angle
//   s     sweep selected finger open -> closed -> open
//   a     sweep all 5 together (power test: watch the supply voltage)
//   r     run the full test: each finger alone, then all together, then report
//   p     print angles      h  help

#include <Servo.h>
#include <RobotHandShared.h>

// Fully lax servo angle per finger, thumb..pinky. The index servo turns the other way.
static const uint8_t LAX_DEG[NUM_FINGERS] = {180, 0, 180, 180, 180};

static Servo servos[NUM_FINGERS];
static uint8_t angle[NUM_FINGERS];
static bool attached[NUM_FINGERS];
static uint8_t selected = 0;
static const char* NAMES[NUM_FINGERS] = {"thumb", "index", "middle", "ring", "pinky"};
static const uint16_t PAUSE_MS = 800;
static const uint16_t GLIDE_MS = 10;  // ms per degree when gliding

/*
 * Moves finger i to angle a (clamped to 0..180), giving the servo its signal on the first move.
 * Inputs: i (finger), a (angle in degrees).
 * Outputs: none.
 * Side effects: attaches the servo if needed, writes the angle and saves it.
 */
static void moveTo(uint8_t i, int a) {
  if (a < 0) a = 0;
  if (a > 180) a = 180;
  angle[i] = (uint8_t)a;
  if (!attached[i]) {
    servos[i].attach(SERVO_PINS[i]);
    attached[i] = true;
  }
  servos[i].write(angle[i]);
}

/*
 * Stops the selected servo's signal so it holds no position.
 * Inputs: i (finger).
 * Outputs: none.
 * Side effects: detaches the servo.
 */
static void release(uint8_t i) {
  if (attached[i]) {
    servos[i].detach();
    attached[i] = false;
  }
}

/*
 * Moves the chosen fingers to their targets 1 degree at a time, all together, so a big change
 * is a smooth ~100 deg/s motion instead of a jump.
 * Inputs: target (angle per finger, or -1 to leave a finger alone).
 * Outputs: none.
 * Side effects: moves the servos (blocking until done).
 */
static void glideTargets(const int target[]) {
  bool moving = true;
  while (moving) {
    moving = false;
    for (uint8_t i = 0; i < NUM_FINGERS; i++) {
      if (target[i] < 0) continue;
      if (angle[i] < target[i]) { moveTo(i, angle[i] + 1); moving = true; }
      else if (angle[i] > target[i]) { moveTo(i, angle[i] - 1); moving = true; }
      else moveTo(i, angle[i]);  // already there: just make sure it has a signal
    }
    delay(GLIDE_MS);
  }
}

/*
 * Limits an angle to the servo range 0..180.
 * Inputs: a (angle).
 * Outputs: returns the clamped angle.
 * Side effects: none.
 */
static int clampDeg(int a) {
  return a < 0 ? 0 : (a > 180 ? 180 : a);
}

/*
 * Glides the fingers in which[] to target.
 * Inputs: which (fingers to move), target (angle).
 * Outputs: none.
 * Side effects: moves the servos.
 */
static void glide(const bool which[], int target) {
  int t[NUM_FINGERS];
  for (uint8_t i = 0; i < NUM_FINGERS; i++) t[i] = which[i] ? clampDeg(target) : -1;
  glideTargets(t);
}

/*
 * Glides group a to angle ta and group b to angle tb, together.
 * Inputs: a, ta (first group and its angle), b, tb (second group and its angle).
 * Outputs: none.
 * Side effects: moves the servos.
 */
static void glideBoth(const bool a[], int ta, const bool b[], int tb) {
  int t[NUM_FINGERS];
  for (uint8_t i = 0; i < NUM_FINGERS; i++) t[i] = a[i] ? clampDeg(ta) : (b[i] ? clampDeg(tb) : -1);
  glideTargets(t);
}

/*
 * Reads the number typed right after = or * (waits up to 2 s for it).
 * Inputs: none (reads Serial).
 * Outputs: returns the number, or -1 if no digits came, so a bare = or * never moves anything.
 * Side effects: consumes the typed characters.
 */
static int readNumber() {
  int value = -1;
  unsigned long start = millis();
  while (millis() - start < 2000) {
    if (!Serial.available()) continue;
    char d = Serial.peek();
    if (d < '0' || d > '9') {
      if (value >= 0) break;  // number finished
      Serial.read();          // skip spaces before the number
      if (d == '\n' || d == '\r') break;
      continue;
    }
    Serial.read();
    value = (value < 0 ? 0 : value * 10) + (d - '0');
    if (value > 180) value = 180;
  }
  return value;
}

/*
 * Gives the direction that loosens finger i: +1 if a larger angle loosens it, -1 if it curls
 * it.
 * Inputs: i (finger).
 * Outputs: returns +1 or -1.
 * Side effects: none.
 */
static int laxDir(uint8_t i) {
  return LAX_DEG[i] >= 90 ? 1 : -1;
}

/*
 * Prints each finger's angle as a finger value: 0 at its config open angle, FINGER_MAX at its
 * config closed angle (the inverse of the hand's fingerToAngle).
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints to Serial.
 */
static void printFingerValues() {
  Serial.print("finger values (thumb..pinky): {");
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    long open = SERVO_OPEN_DEG[i];
    long closed = SERVO_CLOSED_DEG[i];
    long v = (closed == open) ? 0 : ((long) angle[i] - open) * (long) FINGER_MAX / (closed - open);
    if (v < 0) v = 0;
    if (v > FINGER_MAX) v = FINGER_MAX;
    Serial.print(v);
    Serial.print(i < NUM_FINGERS - 1 ? ", " : "}\n");
  }
}

/*
 * Moves finger i by delta degrees in its own lax direction (negative = curl).
 * Inputs: i (finger), delta (degrees).
 * Outputs: none.
 * Side effects: moves the servo.
 */
static void nudge(uint8_t i, int delta) {
  moveTo(i, angle[i] + delta * laxDir(i));
}

/*
 * Moves every finger by delta degrees (positive = more lax).
 * Inputs: delta (degrees).
 * Outputs: none.
 * Side effects: moves the servos.
 */
static void nudgeAll(int delta) {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) nudge(i, delta);
}

/*
 * Moves every finger to its LAX_DEG, one at a time so the supply isn't hit all at once.
 * Inputs: none.
 * Outputs: none.
 * Side effects: moves the servos.
 */
static void allLax() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    moveTo(i, LAX_DEG[i]);
    delay(300);
  }
}

/*
 * Prints every finger's current angle, marking the selected finger and any released servo.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints to Serial.
 */
static void printAngles() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    Serial.print(i == selected ? "*" : " ");
    Serial.print(NAMES[i]);
    Serial.print("=");
    Serial.print(angle[i]);
    if (!attached[i]) Serial.print("(off)");
    Serial.print(i < NUM_FINGERS - 1 ? "  " : "\n");
  }
}

/*
 * Moves finger i to its config closed angle and back to open.
 * Inputs: i (finger).
 * Outputs: none.
 * Side effects: moves the servo (blocking).
 */
static void sweep(uint8_t i) {
  moveTo(i, SERVO_CLOSED_DEG[i]);
  delay(PAUSE_MS);
  moveTo(i, SERVO_OPEN_DEG[i]);
  delay(PAUSE_MS);
}

/*
 * Moves all five fingers to their config closed angles together, then back to open.
 * Inputs: none.
 * Outputs: none.
 * Side effects: moves the servos (blocking).
 */
static void sweepAll() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) moveTo(i, SERVO_CLOSED_DEG[i]);
  delay(PAUSE_MS);
  for (uint8_t i = 0; i < NUM_FINGERS; i++) moveTo(i, SERVO_OPEN_DEG[i]);
  delay(PAUSE_MS);
}

/*
 * Full test step: the board can't see a servo's real position, so the tester watches and
 * answers y/n.
 * Inputs: question (what to ask).
 * Outputs: returns true for y, false for n.
 * Side effects: prints the question and waits for an answer on Serial.
 */
static bool askPass(const char* question) {
  Serial.print(question);
  Serial.println(" (y/n)");
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'y' || c == 'Y') return true;
      if (c == 'n' || c == 'N') return false;
    }
  }
}

/*
 * Runs the full test: sweeps each finger alone, then all five together three times, asks the
 * tester about each step and prints a PASS/FAIL report.
 * Inputs: none.
 * Outputs: none.
 * Side effects: moves the servos and prints to Serial.
 */
static void runFullTest() {
  bool pass[NUM_FINGERS + 2];
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    Serial.print("Sweeping ");
    Serial.println(NAMES[i]);
    sweep(i);
    pass[i] = askPass("Did it move fully closed then open, smoothly, without buzzing at the ends?");
  }
  Serial.println("Sweeping all 5 together 3 times...");
  for (uint8_t k = 0; k < 3; k++) sweepAll();
  pass[NUM_FINGERS] = askPass("Did all 5 move together, with no board reset or stutter?");
  pass[NUM_FINGERS + 1] = askPass("Did the supply stay above 5.5 V on the multimeter during the sweep?");

  Serial.println("\nServo test report");
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    Serial.print("  "); Serial.print(NAMES[i]); Serial.print(" alone: ");
    Serial.println(pass[i] ? "PASS" : "FAIL");
  }
  Serial.print("  all together: "); Serial.println(pass[NUM_FINGERS] ? "PASS" : "FAIL");
  Serial.print("  supply voltage: "); Serial.println(pass[NUM_FINGERS + 1] ? "PASS" : "FAIL");
}

/*
 * Prints the list of commands.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints to Serial.
 */
static void printHelp() {
  Serial.println("\nServo test");
  Serial.println("  1-5 select finger   + / - 5 deg lax / curl   > / < 1 deg lax / curl   x release");
  Serial.println("  l all fingers fully lax   f all fingers fully curled (fist)   # print pose as finger values");
  Serial.println("  =N selected to servo angle N   *N all to the same curl (index mirrored)   ] / [ all 5 deg lax / curl");
  Serial.println("  o / c open / closed (config.h angles: only once they are tuned)");
  Serial.println("  s sweep selected   a sweep all   r full test   p print   h help\n");
}

/*
 * Starts Serial and assumes every finger is lax; no servo is attached, so nothing moves at
 * power-on.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud and prints the help and angles.
 */
void setup() {
  Serial.begin(115200);
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) {}
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    angle[i] = LAX_DEG[i];  // assumed lax; no attach here, so nothing moves at power-on
    attached[i] = false;
  }
  printHelp();
  printAngles();
}

/*
 * Runs one typed command (see the list at the top of this file).
 * Inputs: none (reads Serial).
 * Outputs: none.
 * Side effects: may move the servos and prints to Serial.
 */
void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c >= '1' && c <= '5') selected = c - '1';
  else if (c == '+') nudge(selected, 5);
  else if (c == '-') nudge(selected, -5);
  else if (c == '>') nudge(selected, 1);
  else if (c == '<') nudge(selected, -1);
  else if (c == 'x') release(selected);
  else if (c == 'l') allLax();
  else if (c == '#') printFingerValues();
  else if (c == 'f') {
    int t[NUM_FINGERS];
    for (uint8_t i = 0; i < NUM_FINGERS; i++) t[i] = 180 - LAX_DEG[i];  // the other end
    glideTargets(t);
  }
  else if (c == '=' || c == '*') {
    int target = readNumber();
    if (target < 0) {
      Serial.println("Type a number right after = or *, e.g. =120");
      return;
    }
    if (c == '=') {
      bool which[NUM_FINGERS] = {false, false, false, false, false};
      which[selected] = true;
      glide(which, target);
    } else {
      bool normal[NUM_FINGERS], reversed[NUM_FINGERS];
      for (uint8_t i = 0; i < NUM_FINGERS; i++) {
        normal[i] = laxDir(i) > 0;
        reversed[i] = !normal[i];
      }
      glideBoth(normal, target, reversed, 180 - target);
    }
  }
  else if (c == ']') nudgeAll(5);
  else if (c == '[') nudgeAll(-5);
  else if (c == 'o') moveTo(selected, SERVO_OPEN_DEG[selected]);
  else if (c == 'c') moveTo(selected, SERVO_CLOSED_DEG[selected]);
  else if (c == 's') sweep(selected);
  else if (c == 'a') sweepAll();
  else if (c == 'r') runFullTest();
  else if (c == 'h') printHelp();
  else if (c != 'p') return;   // ignore newlines and other characters
  printAngles();
}
