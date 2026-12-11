// glove/gloveTests.ino
// Unit tests for the glove state machine.
// To run: uncomment "#define TESTING" at the top of glove.h, upload, open the
// Serial Monitor (115200). setup() runs testAll() instead of the glove.
// Every transition and non-transition of the glove state machine (report Section 5.1)
// has a test; the traceability matrix (report Section 6) maps tests to requirements.

#ifdef TESTING

/* ---------- mocks: record outputs instead of touching hardware ---------- */

typedef struct {
  bool startAdvertising;
  bool disconnect;
  bool timerOn;
  bool timerOff;
  bool sent;
  uint16_t sentSeq;
  uint16_t sentBend;   // bend[0] of the sent packet
  int led;             // -1 if setLed wasn't called
} mock_outputs;

mock_outputs mockOut;

/*
 * Clears the recorded outputs before each test.
 * Inputs: none.
 * Outputs: none.
 * Side effects: resets mockOut.
 */
void resetMocks() {
  mockOut = {false, false, false, false, false, 0, 0, -1};
}

/*
 * Mock state machine outputs, used instead of the real ones when TESTING is defined. Each mock
 * below takes the same inputs as the real function and records the call (and its arguments) in
 * mockOut instead of touching hardware.
 * Inputs: the same as the real output function.
 * Outputs: none.
 * Side effects: records the call in mockOut.
 */
void startAdvertising() { mockOut.startAdvertising = true; }
void disconnect() { mockOut.disconnect = true; }
void enableTimerISR() { mockOut.timerOn = true; }
void disableTimerISR() { mockOut.timerOff = true; }
void sendPacket(uint16_t seq, const uint16_t bend[]) {
  mockOut.sent = true;
  mockOut.sentSeq = seq;
  mockOut.sentBend = bend[0];
}
void setLed(led_mode mode) { mockOut.led = mode; }

/* ---------- test case helpers ---------- */

/* Inputs; the same flex reading is used for all five fingers. btn is passed as
 * both calBtn and wakeBtn, as loop() does (they are the same button). */
typedef struct {
  bool tick;
  uint16_t flex;
  bool btn;
  bool linkUp;
  bool ack;
  unsigned long mils;
} state_inputs;

/* Prototypes for functions that use the types above */
mock_outputs mo(bool startAdv, bool disconnect, bool timerOn, bool timerOff, bool sent, uint16_t sentSeq,
                uint16_t sentBend, int led);
bool sameOutputs(mock_outputs a, mock_outputs b);
void printOutputs(const char* label, mock_outputs o);
bool testTransition(full_state start, full_state end, state_inputs inputs, mock_outputs expected,
                    bool verbos);

/*
 * Builds a full_state for a test case; flexMin, flexMax, bend and prevBend are the same for all
 * five fingers.
 * Inputs: the state and each state variable.
 * Outputs: returns the full_state.
 * Side effects: none.
 */
full_state gs(fsm_state state, uint16_t flexMin, uint16_t flexMax, bool calDone, cal_step calStep,
              uint16_t bend, uint16_t prevBend, uint16_t seq, unsigned long lastAckMs,
              unsigned long lastMotionMs) {
  full_state s = {};
  for (int i = 0; i < NUM_FINGERS; i++) {
    s.flexMin[i] = flexMin;
    s.flexMax[i] = flexMax;
    s.bend[i] = bend;
    s.prevBend[i] = prevBend;
  }
  s.calDone = calDone;
  s.calStep = calStep;
  s.seq = seq;
  s.lastAckMs = lastAckMs;
  s.lastMotionMs = lastMotionMs;
  s.state = state;
  return s;
}

/*
 * Builds the expected outputs for a test case.
 * Inputs: whether each output is expected, plus the expected packet seq and bend and LED
 *   pattern.
 * Outputs: returns the mock_outputs.
 * Side effects: none.
 */
mock_outputs mo(bool startAdv, bool disconnect, bool timerOn, bool timerOff, bool sent, uint16_t sentSeq,
                uint16_t sentBend, int led) {
  return {startAdv, disconnect, timerOn, timerOff, sent, sentSeq, sentBend, led};
}

/*
 * Gives a printable name for a state, for failure messages.
 * Inputs: s (the state).
 * Outputs: returns the name.
 * Side effects: none.
 */
const char* s2str(fsm_state s) {
  switch (s) {
    case s_CALIBRATE:
    return "(1) CALIBRATE";
    case s_CONNECT:
    return "(2) CONNECT";
    case s_STREAM:
    return "(3) STREAM";
    case s_SLEEP:
    return "(4) SLEEP";
    default:
    return "???";
  }
}

/*
 * Compares two states and every state variable.
 * Inputs: a, b (the states).
 * Outputs: returns true if they are equal.
 * Side effects: none.
 */
bool sameState(full_state a, full_state b) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    if (a.flexMin[i] != b.flexMin[i] || a.flexMax[i] != b.flexMax[i] || a.bend[i] != b.bend[i] ||
        a.prevBend[i] != b.prevBend[i]) {
      return false;
    }
  }
  return a.calDone == b.calDone && a.calStep == b.calStep && a.seq == b.seq &&
         a.lastAckMs == b.lastAckMs && a.lastMotionMs == b.lastMotionMs && a.state == b.state;
}

/*
 * Compares two sets of recorded outputs.
 * Inputs: a, b (the outputs).
 * Outputs: returns true if they are equal.
 * Side effects: none.
 */
bool sameOutputs(mock_outputs a, mock_outputs b) {
  return a.startAdvertising == b.startAdvertising && a.disconnect == b.disconnect &&
         a.timerOn == b.timerOn && a.timerOff == b.timerOff && a.sent == b.sent &&
         (!a.sent || (a.sentSeq == b.sentSeq && a.sentBend == b.sentBend)) && a.led == b.led;
}

/*
 * Prints a state and its state variables, for failure messages.
 * Inputs: label (text to print first), s (the state).
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void printState(const char* label, full_state s) {
  char buf[200];
  sprintf(buf, "%s %s | flexMin %u flexMax %u calDone %d calStep %d bend %u prevBend %u seq %u lastAck %lu lastMotion %lu",
          label, s2str(s.state), s.flexMin[0], s.flexMax[0], s.calDone, s.calStep, s.bend[0],
          s.prevBend[0], s.seq, s.lastAckMs, s.lastMotionMs);
  Serial.println(buf);
}

/*
 * Prints a set of recorded outputs, for failure messages.
 * Inputs: label (text to print first), o (the outputs).
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void printOutputs(const char* label, mock_outputs o) {
  char buf[200];
  sprintf(buf, "%s adv %d disconnect %d timerOn %d timerOff %d sent %d (seq %u bend %u) led %d",
          label, o.startAdvertising, o.disconnect, o.timerOn, o.timerOff, o.sent, o.sentSeq, o.sentBend,
          o.led);
  Serial.println(buf);
}

/*
 * Given a start state, inputs, expected end state and expected outputs, runs updateSM once and
 * checks the end state, every state variable and the outputs.
 * Inputs: start, end (start and expected end state), inputs (the test inputs), expected
 *   (expected outputs), verbos (print details if the test fails).
 * Outputs: returns true if the test passed.
 * Side effects: resets mockOut; prints details on failure.
 */
bool testTransition(full_state start, full_state end, state_inputs inputs, mock_outputs expected,
                    bool verbos) {
  uint16_t flex[NUM_FINGERS];
  for (int i = 0; i < NUM_FINGERS; i++) {
    flex[i] = inputs.flex;
  }
  resetMocks();
  full_state res = updateSM(start, inputs.tick, flex, inputs.btn, inputs.btn, inputs.linkUp, inputs.ack,
                            inputs.mils);
  bool passedTest = sameState(res, end) && sameOutputs(mockOut, expected);

  if (verbos && !passedTest) {
    char buf[200];
    sprintf(buf, "Test from %s to %s FAILED", s2str(start.state), s2str(end.state));
    Serial.println(buf);
    sprintf(buf, "Inputs: tick %d flex %u btn %d linkUp %d ack %d mils %lu", inputs.tick, inputs.flex,
            inputs.btn, inputs.linkUp, inputs.ack, inputs.mils);
    Serial.println(buf);
    printState("starting:", start);
    printState("expected:", end);
    printState("actual:  ", res);
    printOutputs("expected outputs:", expected);
    printOutputs("actual outputs:  ", mockOut);
  }
  return passedTest;
}

/* ---------- test cases ---------- */

const uint16_t FLAT = 10000;   // made-up ADC reading, straight finger
const uint16_t FIST = 5000;    // made-up ADC reading, bent finger (bending lowers the reading)
const uint16_t MID = 7500;     // half bent: bend 500
const uint16_t EDGE = 9850;    // bend 30 = MOVE_THRESH, which does not count as movement
const unsigned long T = 100000;
const unsigned long IDLE = T + IDLE_MS;

const full_state testStatesIn[] = {
  gs(s_CALIBRATE, 0, 0, false, CAL_OPEN, 0, 0, 0, 0, 0),            // 0  t 1-1a
  gs(s_CALIBRATE, FLAT, 0, false, CAL_CLOSED, 0, 0, 0, 0, 0),       // 1  t 1-1b
  gs(s_CALIBRATE, FLAT, 0, false, CAL_CLOSED, 0, 0, 0, 0, 0),       // 2  t 1-1c
  gs(s_CALIBRATE, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, 0, 0),     // 3  t 1-2
  gs(s_CALIBRATE, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, 0, 0),     // 4  t 1-2 (button ignored once calDone)
  gs(s_CALIBRATE, 0, 0, false, CAL_OPEN, 0, 0, 0, 0, 0),            // 5  1 non-transition (no button)
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T, T),       // 6  t 2-3
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T, T),       // 7  t 2-2
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T, T),       // 8  t 2-2 (button: no recalibration)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 9  t 3-2 (link down)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 10 t 3-2 (ACK timeout)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 11 3 non-transition (1 ms before ACK timeout)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 12 t 3-3c (ACK arrives at the timeout)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 13 t 3-4
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 14 t 3-3b (1 ms before idle)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 15 t 3-3a
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 16 t 3-3b
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 17 t 3-3b (change = MOVE_THRESH)
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 18 t 3-3a with an ACK
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 19 3 non-transition (button: no recalibration)
  gs(s_SLEEP, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),         // 20 t 4-2
  gs(s_SLEEP, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),         // 21 4 non-transition (no button)
};

const full_state testStatesOut[] = {
  gs(s_CALIBRATE, FLAT, 0, false, CAL_CLOSED, 0, 0, 0, 0, 0),       // 0
  gs(s_CALIBRATE, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, 0, 0),     // 1
  gs(s_CALIBRATE, FLAT, 0, false, CAL_OPEN, 0, 0, 0, 0, 0),         // 2
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, 0, 0),       // 3
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, 0, 0),       // 4
  gs(s_CALIBRATE, 0, 0, false, CAL_OPEN, 0, 0, 0, 0, 0),            // 5
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T + 30, T + 30), // 6
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T, T),       // 7
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 0, T, T),       // 8
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),       // 9
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),       // 10
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 11
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T + ACK_TIMEOUT_MS, T), // 12
  gs(s_SLEEP, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),         // 13
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 8, IDLE - 1, T), // 14
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 500, 500, 8, T, T + 20), // 15
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 8, T, T),        // 16
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 30, 0, 8, T, T),       // 17
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 500, 500, 8, T + 50, T + 50), // 18
  gs(s_STREAM, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),        // 19
  gs(s_CONNECT, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),       // 20
  gs(s_SLEEP, FLAT, FIST, true, CAL_CLOSED, 0, 0, 7, T, T),         // 21
};

const state_inputs testInputs[] = {
  // tick   flex       btn    linkUp ack    mils
  {false, FLAT, true, false, false, T},                         // 0
  {false, FIST, true, false, false, T},                         // 1
  {false, FLAT + 100, true, false, false, T},                   // 2
  {false, FIST, false, false, false, T},                        // 3
  {false, FIST, true, false, false, T},                         // 4
  {true, MID, false, false, false, T},                          // 5
  {false, FLAT, false, true, false, T + 30},                    // 6
  {false, FLAT, false, false, false, T + 30},                   // 7
  {false, FLAT, true, false, false, T + 30},                    // 8
  {false, FLAT, false, false, false, T + 10},                   // 9
  {false, FLAT, false, true, false, T + ACK_TIMEOUT_MS},        // 10
  {false, FLAT, false, true, false, T + ACK_TIMEOUT_MS - 1},    // 11
  {false, FLAT, false, true, true, T + ACK_TIMEOUT_MS},         // 12
  {false, FLAT, false, true, true, IDLE},                       // 13
  {true, FLAT, false, true, true, IDLE - 1},                    // 14
  {true, MID, false, true, false, T + 20},                      // 15
  {true, FLAT, false, true, false, T + 20},                     // 16
  {true, EDGE, false, true, false, T + 20},                     // 17
  {true, MID, false, true, true, T + 50},                       // 18
  {false, FLAT, true, true, false, T + 10},                     // 19
  {false, FLAT, true, false, false, T + 70},                    // 20
  {false, FLAT, false, false, false, T + 70},                   // 21
};

const mock_outputs testOutputs[] = {
  // adv    disc   tOn    tOff   sent   seq bend led
  mo(false, false, false, false, false, 0, 0, LED_ON),          // 0
  mo(false, false, false, false, false, 0, 0, -1),              // 1
  mo(false, false, false, false, false, 0, 0, LED_BLINK_FAST),  // 2
  mo(true, false, false, false, false, 0, 0, -1),               // 3
  mo(true, false, false, false, false, 0, 0, -1),               // 4
  mo(false, false, false, false, false, 0, 0, -1),              // 5
  mo(false, false, true, false, false, 0, 0, LED_ON),           // 6
  mo(false, false, false, false, false, 0, 0, LED_BLINK_SLOW),  // 7
  mo(false, false, false, false, false, 0, 0, LED_BLINK_SLOW),  // 8
  mo(true, true, false, true, false, 0, 0, -1),                 // 9
  mo(true, true, false, true, false, 0, 0, -1),                 // 10
  mo(false, false, false, false, false, 0, 0, -1),              // 11
  mo(false, false, false, false, false, 0, 0, -1),              // 12
  mo(false, true, false, true, false, 0, 0, LED_OFF),           // 13
  mo(false, false, false, false, true, 7, 0, -1),               // 14
  mo(false, false, false, false, true, 7, 500, -1),             // 15
  mo(false, false, false, false, true, 7, 0, -1),               // 16
  mo(false, false, false, false, true, 7, 30, -1),              // 17
  mo(false, false, false, false, true, 7, 500, -1),             // 18
  mo(false, false, false, false, false, 0, 0, -1),              // 19
  mo(true, false, false, false, false, 0, 0, -1),               // 20
  mo(false, false, false, false, false, 0, 0, -1),              // 21
};

const int numTests = sizeof(testInputs) / sizeof(testInputs[0]);

/*
 * Tests the start transition: initState returns CALIBRATE with its initial state variables and
 * turns the LED on.
 * Inputs: none.
 * Outputs: returns true if the test passed.
 * Side effects: resets mockOut and prints the result.
 */
bool testStartTransition() {
  resetMocks();
  full_state s = initState();
  bool pass = sameState(s, gs(s_CALIBRATE, 0, 0, false, CAL_OPEN, 0, 0, 0, 0, 0)) &&
              sameOutputs(mockOut, mo(false, false, false, false, false, 0, 0, LED_ON));
  Serial.println(pass ? "start-1 passed" : "start-1 FAILED");
  return pass;
}

/* ---------- property-based tests of the helpers ---------- */

/*
 * Checks one property; if it doesn't hold, prints which property and the inputs, then stops.
 * Inputs: holds (the check), property (its description), a, b (the inputs, for the message).
 * Outputs: none.
 * Side effects: on failure, prints to Serial and halts.
 */
void propertyAssert(bool holds, const char* property, long a, long b) {
  if (!holds) {
    char buf[200];
    sprintf(buf, "PROPERTY FAILED: %s (inputs %ld, %ld)", property, a, b);
    Serial.println(buf);
    while (true);
  }
}

/*
 * Property test for normalize, for both wiring directions and every reading in steps of 37: the
 * result is always in 0..FINGER_MAX; flexMin gives 0 and flexMax gives FINGER_MAX; moving the
 * reading toward flexMax never lowers the result (monotonic).
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testNormalize() {
  const uint16_t ends[2][2] = {{FLAT, FIST}, {FIST, FLAT}};
  for (int w = 0; w < 2; w++) {
    uint16_t lo = ends[w][0];
    uint16_t hi = ends[w][1];
    propertyAssert(normalize(lo, lo, hi) == 0, "flexMin reading gives 0", lo, hi);
    propertyAssert(normalize(hi, lo, hi) == FINGER_MAX, "flexMax reading gives FINGER_MAX", lo, hi);
    uint16_t prev = 0;
    for (long r = 0; r <= 16383; r += 37) {
      long reading = (hi > lo) ? r : 16383 - r; // walk from the flexMin side toward the flexMax side
      uint16_t v = normalize((uint16_t) reading, lo, hi);
      propertyAssert(v <= FINGER_MAX, "result in range", reading, w);
      propertyAssert(v >= prev, "monotonic toward flexMax", reading, w);
      prev = v;
    }
  }
  Serial.println("All normalize property tests passed!");
}

/*
 * Property test for moved and smoothReading: moved(a, a) is false and moved(a, b) equals
 * moved(b, a); smoothReading never overshoots the new reading and never moves away from it.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testMovementAndSmoothing() {
  for (long x = 0; x <= FINGER_MAX; x += 25) {
    for (long y = 0; y <= FINGER_MAX; y += 25) {
      uint16_t a[NUM_FINGERS] = {0, 0, 0, 0, 0};
      uint16_t b[NUM_FINGERS] = {0, 0, 0, 0, 0};
      a[2] = (uint16_t) x;
      b[2] = (uint16_t) y;
      propertyAssert(!moved(a, a), "no movement against itself", x, x);
      propertyAssert(moved(a, b) == moved(b, a), "movement is symmetric", x, y);
    }
  }
  for (long prev = 0; prev <= 16383; prev += 331) {
    for (long reading = 0; reading <= 16383; reading += 331) {
      long next = smoothReading((uint16_t) prev, (uint16_t) reading);
      bool between = (prev <= reading) ? (next >= prev && next <= reading) : (next <= prev && next >= reading);
      propertyAssert(between, "filter stays between old value and reading", prev, reading);
    }
  }
  Serial.println("All movement and smoothing property tests passed!");
}

#endif // TESTING

/*
 * Runs the start test, every transition test and the property tests.
 * Inputs: none.
 * Outputs: returns true if every transition test passed.
 * Side effects: prints the results to Serial.
 */
bool testAll() {
#ifndef TESTING
  Serial.println("Testing not compiled. Need to #define TESTING!");
  return false;
#else
  bool ok = testStartTransition();
  for (int i = 0; i < numTests; i++) {
    if (!testTransition(testStatesIn[i], testStatesOut[i], testInputs[i], testOutputs[i], true)) {
      Serial.print("Test ");
      Serial.print(i);
      Serial.println(" failed");
      ok = false;
    }
  }
  if (ok) {
    Serial.print("All ");
    Serial.print(numTests + 1);
    Serial.println(" transition tests passed!");
  }
  testNormalize();
  testMovementAndSmoothing();
  return ok;
#endif
}
