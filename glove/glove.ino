// glove/glove.ino
// Glove board (Bluetooth peripheral, or serial cable with WIRED_LINK). State machine: final report, Section 5.1.
// - GPT3 interrupt every 20 ms sets tickFlag; loop() then reads the flex sensors.
// - Button interrupt sets btnFlag (calibration press / wake).
// - loop() pets the watchdog, gathers inputs and calls updateSM once per pass (time-triggered).
// Serial Monitor (115200) prints each state change and new worst-case loop times.
#include "glove.h"

/* Set by ISRs, read and cleared in loop() with interrupts off */
volatile bool tickFlag = false;
volatile bool btnFlag = false;

void setup() {
  Serial.begin(115200);

#ifdef TESTING
  while (!Serial);
  testAll();
  while (true);
#endif

  initPeripherals(); // t start-1
  enableWDT();
  petWDT(); // first pet starts the watchdog
  Serial.println("Calibration: hold your hand flat and press the button.");
}

/*
 * Start-1 output: LED, button interrupt, ADC, the 20 ms sample timer (configured
 * but not running until 2-3) and Bluetooth (not advertising until 1-2).
 */
void initPeripherals() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  analogReadResolution(ADC_BITS);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonISR, FALLING);

  // GPT3, PCLKD / 64 (TPCS = 0b011), overflow event 0x75 (ELC_EVENT_GPT3_COUNTER_OVERFLOW)
  configureGPT(R_GPT3, 0b011);
  configureMCUInterrupt(SAMPLE_INT, 0x75, &sampleISR);

  initLink();
}

void loop() {
  static full_state fs = initState();
  static uint16_t flex[NUM_FINGERS] = {0};
  static unsigned long maxLoopMs = 0;
  unsigned long loopStart = millis();

  petWDT();
  pollLink();

  // Take the interrupt flags atomically so an interrupt between reading and clearing isn't lost
  noInterrupts();
  bool tick = tickFlag;
  bool btn = btnFlag;
  tickFlag = false;
  btnFlag = false;
  interrupts();

  // Input processing: a button press records an unfiltered reading (calibration);
  // a tick records a filtered one. Otherwise flex keeps the last readings.
  if (btn) {
    readFlex(flex, false);
    Serial.print("Button press, readings:");  // instrumentation: shows each press and what calibration records
    for (int i = 0; i < NUM_FINGERS; i++) {
      Serial.print(" ");
      Serial.print(flex[i]);
    }
    Serial.println();
  } else if (tick) {
    readFlex(flex, true);
  }

  // The same button is calBtn (in CALIBRATE) and wakeBtn (in SLEEP)
  full_state prev = fs;
  fsm_state prevState = fs.state;
  fs = updateSM(fs, tick, flex, btn, btn, isLinkUp(), takeAck(), millis());
  updateLed(millis());
  if (btn && prev.state == s_CALIBRATE) {
    printCalibrationStep(prev, fs, flex);
  }

  // Instrumentation: once a second outside CALIBRATE, timer ticks, packets sent, link and ACK status
  static unsigned long statsStartMs = 0;
  static unsigned int ticks = 0;
  static uint16_t seqAtStart = 0;
  if (tick) {
    ticks++;
  }
  if (millis() - statsStartMs >= 1000) {
    if (fs.state != s_CALIBRATE) {
      Serial.print("State ");
      Serial.print(fs.state);
      Serial.print(" | ticks/s: ");
      Serial.print(ticks);
      Serial.print(" | packets/s: ");
      Serial.print((uint16_t) (fs.seq - seqAtStart));
      Serial.print(" | linkUp: ");
      Serial.print((int) isLinkUp());
      Serial.print(" | ms since ACK: ");
      Serial.print(millis() - fs.lastAckMs);
#ifndef TESTING
      Serial.print(" | timer running: ");
      Serial.print((unsigned long) R_GPT3->GTCR_b.CST);
      Serial.print(" count: ");
      Serial.print((unsigned long) R_GPT3->GTCNT);
#endif
      Serial.println();
    }
    ticks = 0;
    seqAtStart = fs.seq;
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
 * Instrumentation: after a button press in CALIBRATE, prints what the press did
 * (flat recorded, fist accepted, or fist rejected with each finger's change).
 * Inputs: state before and after updateSM, the readings used. Output: Serial only.
 */
void printCalibrationStep(full_state before, full_state after, const uint16_t flex[]) {
  if (before.calStep == CAL_OPEN && after.calStep == CAL_CLOSED) {
    Serial.println("Calibration: flat hand recorded. Now make a fist and press again.");
  } else if (after.calDone) {
    Serial.println("Calibration: fist recorded and accepted.");
  } else if (before.calStep == CAL_CLOSED && after.calStep == CAL_OPEN) {
    Serial.print("Calibration REJECTED. Change flat -> fist per finger (each needs ");
    Serial.print(MIN_RANGE);
    Serial.print("):");
    const char* names[NUM_FINGERS] = {"thumb", "index", "middle", "ring", "pinky"};
    for (int i = 0; i < NUM_FINGERS; i++) {
      long d = (long) flex[i] - (long) before.flexMin[i];
      if (d < 0) {
        d = -d;
      }
      Serial.print(" ");
      Serial.print(names[i]);
      Serial.print("=");
      Serial.print(d);
      Serial.print(d < MIN_RANGE ? "(LOW)" : "");
    }
    Serial.println();
    Serial.println("Calibration: hold your hand flat and press the button to start over.");
  }
}

/*
 * Start transition (start-1): calibration always runs after power-on or a reset.
 * The peripheral and watchdog outputs of start-1 run in setup().
 */
full_state initState() {
  full_state ret = {};
  setLed(LED_ON); // t start-1
  ret.calDone = false;
  ret.seq = 0;
  ret.calStep = CAL_OPEN;
  ret.state = s_CALIBRATE;
  return ret;
}

/*
 * Takes the current state and state variables plus the inputs, and returns the
 * next state and state variables. Outputs are set before state variables.
 */
full_state updateSM(full_state currState, bool tickFlag, const uint16_t flex[], bool calBtn, bool wakeBtn,
                    bool linkUp, bool ackFlag, unsigned long mils) {
  full_state ret = currState; // default: stay in the same state with the same variables

  // Shorthand used by the STREAM guards
  uint16_t bend[NUM_FINGERS];
  for (int i = 0; i < NUM_FINGERS; i++) {
    bend[i] = normalize(flex[i], currState.flexMin[i], currState.flexMax[i]);
  }
  bool hasMoved = moved(bend, currState.prevBend);
  bool ackOk = ackFlag || mils - currState.lastAckMs < ACK_TIMEOUT_MS;   // an ACK arriving now counts
  bool active = mils - currState.lastMotionMs < IDLE_MS;

  switch (currState.state) {
    case s_CALIBRATE:
    if (currState.calDone) { // t 1-2
      startAdvertising();
      ret.state = s_CONNECT;
    } else if (calBtn && currState.calStep == CAL_OPEN) { // t 1-1a: record the flat hand
      setLed(LED_ON);
      for (int i = 0; i < NUM_FINGERS; i++) {
        ret.flexMin[i] = flex[i];
      }
      ret.calStep = CAL_CLOSED;
    } else if (calBtn && currState.calStep == CAL_CLOSED && calValid(currState.flexMin, flex)) { // t 1-1b: record the fist
      for (int i = 0; i < NUM_FINGERS; i++) {
        ret.flexMax[i] = flex[i];
      }
      ret.calDone = true;
    } else if (calBtn && currState.calStep == CAL_CLOSED && !calValid(currState.flexMin, flex)) { // t 1-1c: range too small, start over
      setLed(LED_BLINK_FAST);
      ret.calStep = CAL_OPEN;
    }
    break; // s_CALIBRATE

    case s_CONNECT:
    if (linkUp) { // t 2-3: hand connected
      enableTimerISR();
      setLed(LED_ON);
      ret.lastAckMs = mils;
      ret.lastMotionMs = mils;
      ret.state = s_STREAM;
    } else { // t 2-2: keep advertising
      setLed(LED_BLINK_SLOW);
    }
    break; // s_CONNECT

    case s_STREAM:
    if (!linkUp || !ackOk) { // t 3-2: disconnected, or no ACK for ACK_TIMEOUT_MS
      disableTimerISR();
      disconnect(); // drop a stale connection so both sides start fresh
      startAdvertising();
      ret.state = s_CONNECT;
    } else if (!active) { // t 3-4: no movement for IDLE_MS
      disableTimerISR();
      disconnect();
      setLed(LED_OFF);
      ret.state = s_SLEEP;
    } else if (tickFlag && hasMoved) { // t 3-3a: send, and record the movement
      sendPacket(currState.seq, bend);
      for (int i = 0; i < NUM_FINGERS; i++) {
        ret.bend[i] = bend[i];
        ret.prevBend[i] = bend[i];
      }
      ret.seq = currState.seq + 1;
      ret.lastMotionMs = mils;
      if (ackFlag) {
        ret.lastAckMs = mils;
      }
    } else if (tickFlag && !hasMoved) { // t 3-3b: send
      sendPacket(currState.seq, bend);
      for (int i = 0; i < NUM_FINGERS; i++) {
        ret.bend[i] = bend[i];
      }
      ret.seq = currState.seq + 1;
      if (ackFlag) {
        ret.lastAckMs = mils;
      }
    } else if (ackFlag) { // t 3-3c: ACK between ticks
      ret.lastAckMs = mils;
    }
    break; // s_STREAM

    case s_SLEEP:
    if (wakeBtn) { // t 4-2: wake
      startAdvertising();
      ret.state = s_CONNECT;
    }
    break; // s_SLEEP

    default:
    Serial.println("Invalid state");
  }
  return ret;
}
