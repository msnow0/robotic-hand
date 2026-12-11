// hand/hand_utils.ino
// Servo helpers and the status LED.
// Servo control is specialized PWM: the Servo library sends a 50 Hz pulse whose
// width (544-2400 us) sets the angle (0-180 degrees).

Servo servos[NUM_FINGERS];

#ifdef TESTING
bool useTunedLimits = false; // false: fixed test limits for the state machine tests
#endif

/*
 * Gives a finger's straight (open) servo angle from config.h (with TESTING, a fixed untuned
 * value unless useTunedLimits is set).
 * Inputs: finger (0 = thumb .. 4 = pinky).
 * Outputs: returns the open angle in degrees.
 * Side effects: none.
 */
uint8_t openDeg(int finger) {
#ifdef TESTING
  if (!useTunedLimits) {
    return 10;
  }
#endif
  return SERVO_OPEN_DEG[finger];
}

/*
 * Gives a finger's fully bent (closed) servo angle from config.h (with TESTING, a fixed untuned
 * value unless useTunedLimits is set).
 * Inputs: finger (0 = thumb .. 4 = pinky).
 * Outputs: returns the closed angle in degrees.
 * Side effects: none.
 */
uint8_t closedDeg(int finger) {
#ifdef TESTING
  if (!useTunedLimits) {
    return 170;
  }
#endif
  return SERVO_CLOSED_DEG[finger];
}

/*
 * Gives the most a servo may move per accepted packet.
 * Inputs: none.
 * Outputs: returns MAX_STEP_DEG, in degrees.
 * Side effects: none.
 */
uint8_t maxStepDeg() {
#ifdef TESTING
  if (!useTunedLimits) {
    return 8;
  }
#endif
  return MAX_STEP_DEG;
}

/*
 * Maps a finger value from the glove to that finger's servo angle, between its open and closed
 * angles. Works whichever way the servo is mounted. Integer math only.
 * Inputs: finger (0 = thumb .. 4 = pinky), value (0 = open .. FINGER_MAX = closed; larger
 *   values are clamped).
 * Outputs: returns the servo angle in degrees.
 * Side effects: none.
 */
uint8_t fingerToAngle(int finger, uint16_t value) {
  if (value > FINGER_MAX) {
    value = FINGER_MAX;
  }
  long open = openDeg(finger);
  long closed = closedDeg(finger);
  return (uint8_t) (open + (closed - open) * (long) value / (long) FINGER_MAX);
}

/*
 * Rate limit: moves the current angle toward the target by at most maxStep, so fingers don't
 * jerk.
 * Inputs: current (angle now), target (wanted angle), maxStep (largest move allowed).
 * Outputs: returns the next angle.
 * Side effects: none.
 */
uint8_t stepToward(uint8_t current, uint8_t target, uint8_t maxStep) {
  if (target > current) {
    return (target - current > maxStep) ? current + maxStep : target;
  }
  if (target < current) {
    return (current - target > maxStep) ? current - maxStep : target;
  }
  return current;
}

#ifndef TESTING
/*
 * State machine output: powers the servos (starts their 50 Hz PWM signals).
 * Inputs: none.
 * Outputs: none.
 * Side effects: attaches each servo to its pin.
 */
void attachServos() {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].attach(SERVO_PINS[i]);
  }
}

/*
 * State machine output: moves each servo to the given angle.
 * Inputs: angles (one per finger, in degrees).
 * Outputs: none.
 * Side effects: sets each servo's PWM pulse width.
 */
void writeServos(const uint8_t angles[]) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].write(angles[i]);
  }
}

/*
 * State machine output: stops the PWM signals so the servos draw no holding current.
 * Inputs: none.
 * Outputs: none.
 * Side effects: detaches each servo.
 */
void detachServos() {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].detach();
  }
}
#endif

/* ---------- status LED ---------- */

static led_mode ledMode = LED_OFF;

#ifndef TESTING
/*
 * State machine output: chooses the status LED pattern (on, off, slow or fast blink); updateLed
 * draws it.
 * Inputs: mode (the LED pattern).
 * Outputs: none.
 * Side effects: sets the saved LED pattern.
 */
void setLed(led_mode mode) {
  ledMode = mode;
}
#endif

/*
 * Drives the status LED for the current pattern; called once per loop.
 * Inputs: mils (current time in ms, for blinking).
 * Outputs: none.
 * Side effects: writes LED_PIN.
 */
void updateLed(unsigned long mils) {
  bool on;
  switch (ledMode) {
    case LED_ON:
    on = true;
    break;
    case LED_BLINK_SLOW:
    on = (mils / 500) % 2;
    break;
    case LED_BLINK_FAST:
    on = (mils / 100) % 2;
    break;
    default:
    on = false;
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}
