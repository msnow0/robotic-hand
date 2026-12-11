// hand/hand_utils.ino
// Servo helpers and the status LED.
// Servo control is specialized PWM: the Servo library sends a 50 Hz pulse whose
// width (544-2400 us) sets the angle (0-180 degrees).

Servo servos[NUM_FINGERS];

#ifdef TESTING
bool useTunedLimits = false; // false: fixed test limits for the state machine tests
#endif

/* Input: finger 0-4. Output: its straight (open) servo angle. No side effects. */
uint8_t openDeg(int finger) {
#ifdef TESTING
  if (!useTunedLimits) {
    return 10;
  }
#endif
  return SERVO_OPEN_DEG[finger];
}

/* Input: finger 0-4. Output: its fully bent (closed) servo angle. No side effects. */
uint8_t closedDeg(int finger) {
#ifdef TESTING
  if (!useTunedLimits) {
    return 170;
  }
#endif
  return SERVO_CLOSED_DEG[finger];
}

/* Output: the most a servo may move per accepted message, in degrees. No side effects. */
uint8_t maxStepDeg() {
#ifdef TESTING
  if (!useTunedLimits) {
    return 8;
  }
#endif
  return MAX_STEP_DEG;
}

/* Maps a finger value (0..FINGER_MAX) to that finger's servo angle. Integer math only. */
uint8_t fingerToAngle(int finger, uint16_t value) {
  if (value > FINGER_MAX) {
    value = FINGER_MAX;
  }
  long open = openDeg(finger);
  long closed = closedDeg(finger);
  return (uint8_t) (open + (closed - open) * (long) value / (long) FINGER_MAX);
}

/* Moves current toward target by at most maxStep (rate limit) */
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
/* Output: power the servos (start their PWM signals) */
void attachServos() {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].attach(SERVO_PINS[i]);
  }
}

/* Output: move each servo to the given angle */
void writeServos(const uint8_t angles[]) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].write(angles[i]);
  }
}

/* Output: stop the PWM signals so the servos draw no holding current */
void detachServos() {
  for (int i = 0; i < NUM_FINGERS; i++) {
    servos[i].detach();
  }
}
#endif

/* ---------- status LED ---------- */

static led_mode ledMode = LED_OFF;

#ifndef TESTING
/* Output: choose the LED pattern */
void setLed(led_mode mode) {
  ledMode = mode;
}
#endif

/* Drives the LED for the current pattern; called every loop */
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
