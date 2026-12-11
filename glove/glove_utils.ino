// glove/glove_utils.ino
// Flex sensor helpers and the status LED.

/*
 * Maps a reading to a bend: flexMin (hand flat) gives 0 and flexMax (fist) gives FINGER_MAX,
 * clamped to that range. Works whichever of the two is larger. Integer math only.
 * Inputs: reading (ADC value), flexMin and flexMax (the calibration readings).
 * Outputs: returns the bend, 0 to FINGER_MAX.
 * Side effects: none.
 */
uint16_t normalize(uint16_t reading, uint16_t flexMin, uint16_t flexMax) {
  long span = (long) flexMax - (long) flexMin;
  if (span == 0) {
    return 0;
  }
  long v = ((long) reading - (long) flexMin) * (long) FINGER_MAX / span;
  if (v < 0) {
    v = 0;
  }
  if (v > FINGER_MAX) {
    v = FINGER_MAX;
  }
  return (uint16_t) v;
}

/*
 * Checks a calibration: every finger's fist reading must differ from its flat reading by at
 * least MIN_RANGE.
 * Inputs: flexMin (flat readings), flex (fist readings).
 * Outputs: returns true if every finger passes.
 * Side effects: none.
 */
bool calValid(const uint16_t flexMin[], const uint16_t flex[]) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    long span = (long) flex[i] - (long) flexMin[i];
    if (span < 0) {
      span = -span;
    }
    if (span < MIN_RANGE) {
      return false;
    }
  }
  return true;
}

/*
 * Detects finger movement: any finger's bend differs from its previous bend by more than
 * MOVE_THRESH.
 * Inputs: bend (current bends), prevBend (bends at the last movement).
 * Outputs: returns true if any finger moved.
 * Side effects: none.
 */
bool moved(const uint16_t bend[], const uint16_t prevBend[]) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    long d = (long) bend[i] - (long) prevBend[i];
    if (d < 0) {
      d = -d;
    }
    if (d > MOVE_THRESH) {
      return true;
    }
  }
  return false;
}

/*
 * One step of the low-pass filter: moves the previous value 1/2^SMOOTH_SHIFT of the way toward
 * the new reading.
 * Inputs: prev (previous filtered value), reading (new reading).
 * Outputs: returns the new filtered value.
 * Side effects: none.
 */
uint16_t smoothReading(uint16_t prev, uint16_t reading) {
  return (uint16_t) ((long) prev + ((long) reading - (long) prev) / (1 << SMOOTH_SHIFT));
}

/*
 * Input processing: reads each flex sensor (averaging ADC_OVERSAMPLE readings). With smooth it
 * low-pass filters each against the previous value in flex; without, it stores the reading as
 * is (used for the calibration presses).
 * Inputs: flex (previous readings), smooth (filter or not).
 * Outputs: none (the readings are written into flex).
 * Side effects: reads A0 to A4 with the ADC and overwrites flex.
 */
void readFlex(uint16_t flex[], bool smooth) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    unsigned long sum = 0;
    for (int k = 0; k < ADC_OVERSAMPLE; k++) {
      sum += analogRead(FLEX_PINS[i]);
    }
    uint16_t reading = (uint16_t) (sum / ADC_OVERSAMPLE);
    flex[i] = smooth ? smoothReading(flex[i], reading) : reading;
  }
}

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
