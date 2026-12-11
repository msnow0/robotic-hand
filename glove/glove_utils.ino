// glove/glove_utils.ino
// Flex sensor helpers and the status LED.

/*
 * normalize: maps a reading to a bend: flexMin (hand flat) -> 0, flexMax (fist)
 * -> FINGER_MAX, clamped. Works whichever of the two is larger. Integer math only.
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

/* True if every finger's reading differs from its flexMin by at least MIN_RANGE */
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

/* moved: true if any finger's bend differs from prevBend by more than MOVE_THRESH */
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

/* One step of the low-pass filter */
uint16_t smoothReading(uint16_t prev, uint16_t reading) {
  return (uint16_t) ((long) prev + ((long) reading - (long) prev) / (1 << SMOOTH_SHIFT));
}

/*
 * Input processing: reads each flex sensor (averaging ADC_OVERSAMPLE readings)
 * into flex[]. With smooth, low-pass filters it against the previous flex[];
 * without, stores the reading as is (used for the calibration presses).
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
