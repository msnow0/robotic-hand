// hand/hand.ino
// Hand board (Bluetooth central, or serial cable with WIRED_LINK). State machine: final report, Section 5.2.
// - loop() pets the watchdog, keeps the Bluetooth link up, decodes the newest
//   packet and calls updateSM once per pass (time-triggered).
// - Servos are driven with the Servo library (50 Hz PWM, 544-2400 us pulses).
// Serial Monitor (115200) prints each state change and new worst-case loop times.
#include "hand.h"

/*
 * Runs once at power-on or reset. With TESTING defined it runs the unit tests instead of the
 * hand. Otherwise it sets up the LED pin and Bluetooth, then configures and starts the
 * watchdog. The start transition itself (initState) runs on the first loop() pass.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud, sets the LED pin, starts BLE (initLink) and the
 *   watchdog.
 */
void setup() {
  Serial.begin(115200);

#ifdef TESTING
  while (!Serial);
  testAll();
  while (true);
#endif

  pinMode(LED_PIN, OUTPUT);
  initLink();

  enableWDT();
  petWDT(); // first pet starts the watchdog
}

/*
 * One pass of the time-triggered loop: pets the watchdog, keeps the link up, takes the newest
 * packet and checks it (pktOk: right length, CRC matches, finger values in range), then calls
 * updateSM once with the gathered inputs.
 * Inputs: none (reads the link and its packets).
 * Outputs: none.
 * Side effects: updates the saved state, drives the LED, and prints state changes, a once-a-
 *   second status line and each new worst-case loop time to Serial.
 */
void loop() {
  static full_state fs = initState(millis());
  static unsigned long maxLoopMs = 0;
  unsigned long loopStart = millis();

  petWDT();
  serviceLink();

  // Input processing: newest packet since the last pass, decoded and checked
  // (pktOk: right length, CRC matches, every finger value in range)
  uint8_t buf[POSE_MSG_SIZE];
  size_t len = 0;
  bool firstPkt = false;
  bool pktReady = takePacket(buf, &len, &firstPkt);
  pose_msg pkt = {};
  bool pktOk = pktReady && decodePoseMsg(buf, len, &pkt);

  fsm_state prevState = fs.state;
  unsigned long prevPktMs = fs.lastPktMs;
  fs = updateSM(fs, pktReady, pktOk, firstPkt, pkt, isLinkUp(), millis());
  updateLed(millis());

  // Instrumentation: once a second while linked, packets received / accepted and the servo angles
  static unsigned long statsStartMs = 0;
  static unsigned int received = 0, accepted = 0;
  if (pktReady) {
    received++;
  }
  if (fs.lastPktMs != prevPktMs) {
    accepted++;
  }
  if (millis() - statsStartMs >= 1000) {
    if (isLinkUp()) {
      Serial.print("Packets/s: ");
      Serial.print(received);
      Serial.print(" received, ");
      Serial.print(accepted);
      Serial.print(" accepted | angles:");
      for (int i = 0; i < NUM_FINGERS; i++) {
        Serial.print(" ");
        Serial.print(fs.pose[i]);
      }
      Serial.println();
    }
    received = 0;
    accepted = 0;
    statsStartMs = millis();
  }

  if (fs.state != prevState) {
    Serial.print("State ");
    Serial.print(prevState);
    Serial.print(" -> ");
    Serial.println(fs.state);
  }

  // Instrumentation for the watchdog timeout: report each new worst-case loop time
  unsigned long loopMs = millis() - loopStart;
  if (loopMs > maxLoopMs) {
    maxLoopMs = loopMs;
    Serial.print("Max loop time: ");
    Serial.print(maxLoopMs);
    Serial.println(" ms");
  }
}

/*
 * Start transition (start-1): powers the servos and moves them to NEUTRAL (every finger open).
 * Inputs: mils (current time in ms).
 * Outputs: returns the initial state: INIT, with the open pose, servos attached and initMs =
 *   mils.
 * Side effects: attaches and writes the servos and turns the status LED on.
 */
full_state initState(unsigned long mils) {
  full_state ret = {};
  for (int i = 0; i < NUM_FINGERS; i++) {
    ret.pose[i] = openDeg(i); // NEUTRAL
  }
  attachServos(); // t start-1
  writeServos(ret.pose);
  setLed(LED_ON);
  ret.initMs = mils;
  ret.lastPktMs = mils;
  ret.lastAckMs = mils - ACK_PERIOD_MS; // so the first accepted packet is ACKed right away
  ret.lastStepMs = mils;
  ret.lastSeq = 0;
  ret.attached = true;
  ret.state = s_INIT;
  return ret;
}

/*
 * Accepts a valid packet: steps each finger toward fingerToAngle (at most MAX_STEP_DEG), writes
 * the servos, and ACKs at most every ACK_PERIOD_MS. Used by transitions 2-3, 3-3a and 4-3.
 * Inputs: currState (state variables), pkt (the decoded packet), mils (current time in ms).
 * Outputs: returns the state variables with the new pose, lastSeq and lastPktMs (and lastAckMs
 *   if it ACKed).
 * Side effects: writes the servos (writeServos) and may send an ACK (sendAck).
 */
full_state acceptPkt(full_state currState, pose_msg pkt, unsigned long mils) {
  full_state ret = currState;
  uint8_t newPose[NUM_FINGERS];
  for (int i = 0; i < NUM_FINGERS; i++) {
    newPose[i] = stepToward(currState.pose[i], fingerToAngle(i, pkt.finger[i]), maxStepDeg());
  }
  bool ackDue = mils - currState.lastAckMs >= ACK_PERIOD_MS;

  writeServos(newPose);
  if (ackDue) {
    sendAck(pkt.seq);
  }

  for (int i = 0; i < NUM_FINGERS; i++) {
    ret.pose[i] = newPose[i];
  }
  ret.lastSeq = pkt.seq;
  ret.lastPktMs = mils;
  if (ackDue) {
    ret.lastAckMs = mils;
  }
  return ret;
}

/*
 * The hand state machine (report Section 5.2). Takes the current state and state variables plus
 * the inputs, and returns the next state and state variables. Outputs are set before state
 * variables.
 * Inputs: currState (state and state variables), pktReady (a packet arrived), pktOk (it decoded
 *   and passed its checks), firstPkt (first packet since connecting), pkt (the decoded packet),
 *   linkUp (glove connected), mils (current time in ms).
 * Outputs: returns the next state and state variables.
 * Side effects: the transition outputs: setLed, startListening, attachServos, writeServos,
 *   detachServos and sendAck.
 */
full_state updateSM(full_state currState, bool pktReady, bool pktOk, bool firstPkt, pose_msg pkt,
                    bool linkUp, unsigned long mils) {
  full_state ret = currState; // default: stay in the same state with the same variables

  // valid(pkt): a packet arrived, decoded (length, CRC, range) and is newer than the
  // last one. The first packet after a (re)connect is always accepted: the glove may
  // have reset and started its seq over.
  bool valid = pktReady && pktOk && (firstPkt || seqNewer(pkt.seq, currState.lastSeq));

  switch (currState.state) {
    case s_INIT:
    if (mils - currState.initMs >= SERVO_SETTLE_MS) { // t 1-2
      startListening();
      setLed(LED_BLINK_SLOW);
      ret.state = s_WAIT_LINK;
    }
    break; // s_INIT

    case s_WAIT_LINK:
    if (valid) { // t 2-3
      setLed(LED_ON);
      ret = acceptPkt(currState, pkt, mils);
      ret.state = s_TRACK;
    }
    break; // s_WAIT_LINK

    case s_TRACK:
    if (valid) { // t 3-3a
      ret = acceptPkt(currState, pkt, mils);
    } else if (mils - currState.lastPktMs >= FAILSAFE_MS) { // t 3-4: no valid packet for FAILSAFE_MS, hold the pose
      setLed(LED_BLINK_FAST);
      ret.state = s_FAILSAFE;
    } else { // t 3-3b: no packet, or an invalid one dropped, within FAILSAFE_MS
    }
    break; // s_TRACK

    case s_FAILSAFE:
    if (valid) { // t 4-3
      setLed(LED_ON);
      ret = acceptPkt(currState, pkt, mils);
      ret.state = s_TRACK;
    } else if (mils - currState.lastPktMs >= IDLE_MS) { // t 4-5: ease to NEUTRAL in SLEEP
      setLed(LED_OFF);
      ret.lastStepMs = mils;
      ret.state = s_SLEEP;
    }
    break; // s_FAILSAFE

    case s_SLEEP:
    if (linkUp) { // t 5-2: glove reconnected
      if (!currState.attached) {
        attachServos();
      }
      setLed(LED_BLINK_SLOW);
      ret.attached = true;
      ret.state = s_WAIT_LINK;
    } else if (currState.attached && mils - currState.lastStepMs >= EASE_STEP_MS) { // t 5-5a / 5-5b
      uint8_t newPose[NUM_FINGERS];
      bool atRest = true;
      for (int i = 0; i < NUM_FINGERS; i++) {
        newPose[i] = stepToward(currState.pose[i], openDeg(i), maxStepDeg());
        if (newPose[i] != openDeg(i)) {
          atRest = false;
        }
      }
      writeServos(newPose);
      if (atRest) { // t 5-5b: at NEUTRAL, so turn the servos off
        detachServos();
        ret.attached = false;
      }
      for (int i = 0; i < NUM_FINGERS; i++) {
        ret.pose[i] = newPose[i];
      }
      ret.lastStepMs = mils;
    }
    break; // s_SLEEP

    default:
    Serial.println("Invalid state");
  }
  return ret;
}
