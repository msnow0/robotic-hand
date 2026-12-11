// hand/handTests.ino
// Unit tests for the hand state machine.
// To run: uncomment "#define TESTING" at the top of hand.h, upload, open the
// Serial Monitor (115200). setup() runs testAll() instead of the hand.
// Every transition and non-transition of the hand state machine (report Section 5.2)
// has a test; the traceability matrix (report Section 6) maps tests to requirements.

#ifdef TESTING

/* ---------- mocks: record outputs instead of touching hardware ---------- */

typedef struct {
  bool startListening;
  bool attach;
  bool wrote;
  uint8_t angle;     // finger 0 angle written
  bool detach;
  bool acked;
  uint16_t ackSeq;
  int led;           // -1 if setLed wasn't called
} mock_outputs;

mock_outputs mockOut;

/*
 * Clears the recorded outputs before each test.
 * Inputs: none.
 * Outputs: none.
 * Side effects: resets mockOut.
 */
void resetMocks() {
  mockOut = {false, false, false, 0, false, false, 0, -1};
}

/*
 * Mock state machine outputs, used instead of the real ones when TESTING is defined. Each mock
 * below takes the same inputs as the real function and records the call (and its arguments) in
 * mockOut instead of touching hardware.
 * Inputs: the same as the real output function.
 * Outputs: none.
 * Side effects: records the call in mockOut.
 */
void startListening() { mockOut.startListening = true; }
void attachServos() { mockOut.attach = true; }
void writeServos(const uint8_t angles[]) {
  mockOut.wrote = true;
  mockOut.angle = angles[0];
}
void detachServos() { mockOut.detach = true; }
void sendAck(uint16_t seq) {
  mockOut.acked = true;
  mockOut.ackSeq = seq;
}
void setLed(led_mode mode) { mockOut.led = mode; }

/* ---------- test case helpers ---------- */

/* Inputs; the packet uses the same value for all five fingers */
typedef struct {
  bool pktReady;
  bool pktOk;
  bool firstPkt;
  uint16_t seq;
  uint16_t value;
  bool linkUp;
  unsigned long mils;
} state_inputs;

/* Prototypes for functions that use the types above */
mock_outputs mo(bool startListening, bool attach, bool wrote, uint8_t angle, bool detach, bool acked,
                uint16_t ackSeq, int led);
bool sameOutputs(mock_outputs a, mock_outputs b);
void printOutputs(const char* label, mock_outputs o);
bool testTransition(full_state start, full_state end, state_inputs inputs, mock_outputs expected,
                    bool verbos);

/*
 * Builds a full_state for a test case; the pose is the same angle for all five fingers.
 * Inputs: the state and each state variable.
 * Outputs: returns the full_state.
 * Side effects: none.
 */
full_state hs(fsm_state state, unsigned long initMs, unsigned long lastPktMs, unsigned long lastAckMs,
              unsigned long lastStepMs, uint16_t lastSeq, bool attached, uint8_t pose) {
  full_state s = {};
  s.initMs = initMs;
  s.lastPktMs = lastPktMs;
  s.lastAckMs = lastAckMs;
  s.lastStepMs = lastStepMs;
  s.lastSeq = lastSeq;
  s.attached = attached;
  for (int i = 0; i < NUM_FINGERS; i++) {
    s.pose[i] = pose;
  }
  s.state = state;
  return s;
}

/*
 * Builds the expected outputs for a test case.
 * Inputs: whether each output is expected, plus the expected angle, ACK seq and LED pattern.
 * Outputs: returns the mock_outputs.
 * Side effects: none.
 */
mock_outputs mo(bool startListening, bool attach, bool wrote, uint8_t angle, bool detach, bool acked,
                uint16_t ackSeq, int led) {
  return {startListening, attach, wrote, angle, detach, acked, ackSeq, led};
}

/*
 * Gives a printable name for a state, for failure messages.
 * Inputs: s (the state).
 * Outputs: returns the name.
 * Side effects: none.
 */
const char* s2str(fsm_state s) {
  switch (s) {
    case s_INIT:
    return "(1) INIT";
    case s_WAIT_LINK:
    return "(2) WAIT_LINK";
    case s_TRACK:
    return "(3) TRACK";
    case s_FAILSAFE:
    return "(4) FAILSAFE";
    case s_SLEEP:
    return "(5) SLEEP";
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
    if (a.pose[i] != b.pose[i]) {
      return false;
    }
  }
  return a.initMs == b.initMs && a.lastPktMs == b.lastPktMs && a.lastAckMs == b.lastAckMs &&
         a.lastStepMs == b.lastStepMs && a.lastSeq == b.lastSeq && a.attached == b.attached &&
         a.state == b.state;
}

/*
 * Compares two sets of recorded outputs.
 * Inputs: a, b (the outputs).
 * Outputs: returns true if they are equal.
 * Side effects: none.
 */
bool sameOutputs(mock_outputs a, mock_outputs b) {
  return a.startListening == b.startListening && a.attach == b.attach && a.wrote == b.wrote &&
         (!a.wrote || a.angle == b.angle) && a.detach == b.detach && a.acked == b.acked &&
         (!a.acked || a.ackSeq == b.ackSeq) && a.led == b.led;
}

/*
 * Prints a state and its state variables, for failure messages.
 * Inputs: label (text to print first), s (the state).
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void printState(const char* label, full_state s) {
  char buf[200];
  sprintf(buf, "%s %s | init %lu lastPkt %lu lastAck %lu lastStep %lu lastSeq %u attached %d pose %u",
          label, s2str(s.state), s.initMs, s.lastPktMs, s.lastAckMs, s.lastStepMs, s.lastSeq,
          s.attached, s.pose[0]);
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
  sprintf(buf, "%s startListening %d attach %d wrote %d (angle %u) detach %d acked %d (seq %u) led %d",
          label, o.startListening, o.attach, o.wrote, o.angle, o.detach, o.acked, o.ackSeq, o.led);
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
  pose_msg pkt = {};
  pkt.seq = inputs.seq;
  for (int i = 0; i < NUM_FINGERS; i++) {
    pkt.finger[i] = inputs.value;
  }
  pkt.flags = FLAG_CALIBRATED;
  resetMocks();
  full_state res = updateSM(start, inputs.pktReady, inputs.pktOk, inputs.firstPkt, pkt, inputs.linkUp,
                            inputs.mils);
  bool passedTest = sameState(res, end) && sameOutputs(mockOut, expected);

  if (verbos && !passedTest) {
    char buf[200];
    sprintf(buf, "Test from %s to %s FAILED", s2str(start.state), s2str(end.state));
    Serial.println(buf);
    sprintf(buf, "Inputs: pktReady %d pktOk %d firstPkt %d seq %u value %u linkUp %d mils %lu",
            inputs.pktReady, inputs.pktOk, inputs.firstPkt, inputs.seq, inputs.value, inputs.linkUp,
            inputs.mils);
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
// Angles use the fixed test limits (open 10, closed 170, step 8; see openDeg in hand_utils.ino),
// so these tests do not depend on how config.h is tuned.

const unsigned long T = 100000;
const unsigned long T2 = T + 600;  // time of the last packet in TRACK

const full_state testStatesIn[] = {
  hs(s_INIT, T, T, T, T, 0, true, 10),                       // 0  t 1-2
  hs(s_INIT, T, T, T, T, 0, true, 10),                       // 1  1 non-transition (still settling)
  hs(s_WAIT_LINK, T, T, 0, T, 0, true, 10),                  // 2  t 2-3
  hs(s_WAIT_LINK, T, T, 0, T, 0, true, 10),                  // 3  2 non-transition (corrupted packet)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 4  t 3-3a (no ACK due)
  hs(s_TRACK, T, T2, T, T, 100, true, 18),                   // 5  t 3-3a (ACK due)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 6  t 3-3b (repeated seq)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 7  t 3-3b (corrupted)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 8  t 3-3a (first packet after reconnect)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 9  t 3-3b (no packet, 1 ms before FAILSAFE_MS)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 10 t 3-4 (no packet for FAILSAFE_MS)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 11 t 3-4 (only corrupted packets for FAILSAFE_MS)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 12 t 3-4 (only repeated seqs for FAILSAFE_MS)
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 13 t 3-3b (link down, still within FAILSAFE_MS)
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 14 t 4-3
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 15 4 non-transition (1 ms before IDLE_MS)
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 16 t 4-5
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 17 t 4-5 (a corrupted packet arrives at IDLE_MS)
  hs(s_SLEEP, T, T2, T2, T2, 100, true, 170),                // 18 t 5-5a
  hs(s_SLEEP, T, T2, T2, T2, 100, true, 170),                // 19 5 non-transition (not time to step yet)
  hs(s_SLEEP, T, T2, T2, T2, 100, true, 15),                 // 20 t 5-5b
  hs(s_SLEEP, T, T2, T2, T2, 100, false, 10),                // 21 t 5-2 (servos off)
  hs(s_SLEEP, T, T2, T2, T2, 100, true, 100),                // 22 t 5-2 (still easing)
  hs(s_SLEEP, T, T2, T2, T2, 100, false, 10),                // 23 5 non-transition (servos off, no link)
};

const full_state testStatesOut[] = {
  hs(s_WAIT_LINK, T, T, T, T, 0, true, 10),                  // 0
  hs(s_INIT, T, T, T, T, 0, true, 10),                       // 1
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 2
  hs(s_WAIT_LINK, T, T, 0, T, 0, true, 10),                  // 3
  hs(s_TRACK, T, T2 + 20, T2, T, 101, true, 26),             // 4
  hs(s_TRACK, T, T2 + 150, T2 + 150, T, 101, true, 26),      // 5
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 6
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 7
  hs(s_TRACK, T, T2 + 20, T2, T, 0, true, 10),               // 8
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 9
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 10
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 11
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 12
  hs(s_TRACK, T, T2, T2, T, 100, true, 18),                  // 13
  hs(s_TRACK, T, T2 + 300, T2 + 300, T, 101, true, 26),      // 14
  hs(s_FAILSAFE, T, T2, T2, T, 100, true, 18),               // 15
  hs(s_SLEEP, T, T2, T2, T2 + IDLE_MS, 100, true, 18),       // 16
  hs(s_SLEEP, T, T2, T2, T2 + IDLE_MS, 100, true, 18),       // 17
  hs(s_SLEEP, T, T2, T2, T2 + 20, 100, true, 162),           // 18
  hs(s_SLEEP, T, T2, T2, T2, 100, true, 170),                // 19
  hs(s_SLEEP, T, T2, T2, T2 + 20, 100, false, 10),           // 20
  hs(s_WAIT_LINK, T, T2, T2, T2, 100, true, 10),             // 21
  hs(s_WAIT_LINK, T, T2, T2, T2, 100, true, 100),            // 22
  hs(s_SLEEP, T, T2, T2, T2, 100, false, 10),                // 23
};

const state_inputs testInputs[] = {
  // ready  ok     first  seq  value       linkUp mils
  {false, false, false, 0, 0, false, T + SERVO_SETTLE_MS},        // 0
  {false, false, false, 0, 0, false, T + SERVO_SETTLE_MS - 1},    // 1
  {true, true, true, 100, FINGER_MAX, true, T2},                  // 2
  {true, false, true, 100, FINGER_MAX, true, T2},                 // 3
  {true, true, false, 101, FINGER_MAX, true, T2 + 20},            // 4
  {true, true, false, 101, FINGER_MAX, true, T2 + 150},           // 5
  {true, true, false, 100, FINGER_MAX, true, T2 + 20},            // 6
  {true, false, false, 101, FINGER_MAX, true, T2 + 20},           // 7
  {true, true, true, 0, 0, true, T2 + 20},                        // 8
  {false, false, false, 0, 0, true, T2 + FAILSAFE_MS - 1},        // 9
  {false, false, false, 0, 0, true, T2 + FAILSAFE_MS},            // 10
  {true, false, false, 101, FINGER_MAX, true, T2 + FAILSAFE_MS},  // 11
  {true, true, false, 100, FINGER_MAX, true, T2 + FAILSAFE_MS},   // 12
  {false, false, false, 0, 0, false, T2 + 1},                     // 13
  {true, true, false, 101, FINGER_MAX, true, T2 + 300},           // 14
  {false, false, false, 0, 0, false, T2 + IDLE_MS - 1},           // 15
  {false, false, false, 0, 0, false, T2 + IDLE_MS},               // 16
  {true, false, false, 101, FINGER_MAX, true, T2 + IDLE_MS},      // 17
  {false, false, false, 0, 0, false, T2 + EASE_STEP_MS},          // 18
  {false, false, false, 0, 0, false, T2 + EASE_STEP_MS - 1},      // 19
  {false, false, false, 0, 0, false, T2 + EASE_STEP_MS},          // 20
  {false, false, false, 0, 0, true, T2 + 5000},                   // 21
  {false, false, false, 0, 0, true, T2 + 5000},                   // 22
  {false, false, false, 0, 0, false, T2 + 5000},                  // 23
};

const mock_outputs testOutputs[] = {
  // listen attach wrote  angle detach acked  seq  led
  mo(true, false, false, 0, false, false, 0, LED_BLINK_SLOW),     // 0
  mo(false, false, false, 0, false, false, 0, -1),                // 1
  mo(false, false, true, 18, false, true, 100, LED_ON),           // 2
  mo(false, false, false, 0, false, false, 0, -1),                // 3
  mo(false, false, true, 26, false, false, 0, -1),                // 4
  mo(false, false, true, 26, false, true, 101, -1),               // 5
  mo(false, false, false, 0, false, false, 0, -1),                // 6
  mo(false, false, false, 0, false, false, 0, -1),                // 7
  mo(false, false, true, 10, false, false, 0, -1),                // 8
  mo(false, false, false, 0, false, false, 0, -1),                // 9
  mo(false, false, false, 0, false, false, 0, LED_BLINK_FAST),    // 10
  mo(false, false, false, 0, false, false, 0, LED_BLINK_FAST),    // 11
  mo(false, false, false, 0, false, false, 0, LED_BLINK_FAST),    // 12
  mo(false, false, false, 0, false, false, 0, -1),                // 13
  mo(false, false, true, 26, false, true, 101, LED_ON),           // 14
  mo(false, false, false, 0, false, false, 0, -1),                // 15
  mo(false, false, false, 0, false, false, 0, LED_OFF),           // 16
  mo(false, false, false, 0, false, false, 0, LED_OFF),           // 17
  mo(false, false, true, 162, false, false, 0, -1),               // 18
  mo(false, false, false, 0, false, false, 0, -1),                // 19
  mo(false, false, true, 10, true, false, 0, -1),                 // 20
  mo(false, true, false, 0, false, false, 0, LED_BLINK_SLOW),     // 21
  mo(false, false, false, 0, false, false, 0, LED_BLINK_SLOW),    // 22
  mo(false, false, false, 0, false, false, 0, -1),                // 23
};

const int numTests = sizeof(testInputs) / sizeof(testInputs[0]);

/*
 * Tests the start transition: initState returns INIT with the servos attached at the open pose,
 * and turns the LED on.
 * Inputs: none.
 * Outputs: returns true if the test passed.
 * Side effects: resets mockOut and prints the result.
 */
bool testStartTransition() {
  resetMocks();
  full_state s = initState(T);
  bool pass = s.state == s_INIT && s.attached && s.pose[0] == openDeg(0) && s.initMs == T &&
              mockOut.attach && mockOut.wrote && mockOut.angle == openDeg(0) && mockOut.led == LED_ON;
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
 * Property test for fingerToAngle, for every finger and every value: 0 gives the open angle and
 * FINGER_MAX the closed angle; the angle always lies between open and closed (never past a
 * mechanical limit); a larger value never moves the angle back toward open (monotonic).
 * Inputs: none.
 * Outputs: none.
 * Side effects: uses the tuned angles from config.h while it runs; prints a pass line, or halts
 *   in propertyAssert on a failure.
 */
void testFingerToAngle() {
  useTunedLimits = true; // check the real tuned angles from config.h
  for (int f = 0; f < NUM_FINGERS; f++) {
    long open = SERVO_OPEN_DEG[f];
    long closed = SERVO_CLOSED_DEG[f];
    propertyAssert(fingerToAngle(f, 0) == open, "0 gives open angle", f, 0);
    propertyAssert(fingerToAngle(f, FINGER_MAX) == closed, "FINGER_MAX gives closed angle", f, FINGER_MAX);
    long prev = open;
    for (long v = 0; v <= FINGER_MAX + 100; v += 7) {
      long a = fingerToAngle(f, (uint16_t) v);
      bool inRange = (open <= closed) ? (a >= open && a <= closed) : (a <= open && a >= closed);
      propertyAssert(inRange, "angle between open and closed", f, v);
      bool monotonic = (open <= closed) ? (a >= prev) : (a <= prev);
      propertyAssert(monotonic, "angle moves one way only", f, v);
      prev = a;
    }
  }
  useTunedLimits = false;
  Serial.println("All fingerToAngle property tests passed!");
}

/*
 * Property test for stepToward, for every current and target angle: it moves at most maxStep,
 * never overshoots the target or moves away from it, and reaches the target exactly when it is
 * within maxStep.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testStepToward() {
  for (long cur = 0; cur <= 180; cur++) {
    for (long target = 0; target <= 180; target++) {
      long next = stepToward((uint8_t) cur, (uint8_t) target, MAX_STEP_DEG);
      long moved = next > cur ? next - cur : cur - next;
      propertyAssert(moved <= MAX_STEP_DEG, "moves at most MAX_STEP_DEG", cur, target);
      bool between = (cur <= target) ? (next >= cur && next <= target) : (next <= cur && next >= target);
      propertyAssert(between, "never overshoots or moves away", cur, target);
      long gap = target > cur ? target - cur : cur - target;
      propertyAssert(gap > MAX_STEP_DEG || next == target, "reaches a close target", cur, target);
    }
  }
  Serial.println("All stepToward property tests passed!");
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
  testFingerToAngle();
  testStepToward();
  return ok;
#endif
}
