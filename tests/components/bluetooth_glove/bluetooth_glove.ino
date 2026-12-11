// tests/components/bluetooth_glove
// Bluetooth test, glove side (peripheral). Upload bluetooth_hand to the other board.
// Sends a numbered test message every 20 ms (same format and rate as the real
// glove), times the echo from the hand, and every 5 s prints round-trip latency.
// Serial Monitor at 115200. Send 'r' to reset the counters.
// PASS if average round trip <= RTT_AVG_MAX_MS and max <= RTT_MAX_MS (adjust).

#include <ArduinoBLE.h>
#include <RobotHandShared.h>

static const uint32_t SEND_MS = SAMPLE_PERIOD_MS;  // the glove sends one packet per sample
static const uint32_t REPORT_MS = 5000;
static const uint32_t RTT_AVG_MAX_MS = 60;
static const uint32_t RTT_MAX_MS = 150;

static BLEService handService(UUID_SERVICE_HAND);
static BLECharacteristic poseChar(UUID_CHARACTERISTIC_POSE, BLERead | BLENotify, POSE_MSG_SIZE, true);
static BLECharacteristic ackChar(UUID_CHARACTERISTIC_ACK, BLEWrite | BLEWriteWithoutResponse, ACK_MSG_SIZE, true);

static const uint8_t HISTORY = 128;          // remembers send times of the last 128 messages
static uint32_t sentAt[HISTORY];
static uint16_t sentSeq[HISTORY];
static uint16_t seq = 0;
static uint32_t lastSend = 0, lastReport = 0;
static uint32_t sent = 0, echoed = 0, rttSum = 0, rttMax = 0;

/*
 * Clears the round-trip counters.
 * Inputs: none.
 * Outputs: none.
 * Side effects: zeroes sent, echoed, rttSum and rttMax.
 */
static void resetStats() {
  sent = echoed = rttSum = rttMax = 0;
}

/*
 * Called by the BLE library when the hand echoes a sequence number: times the round trip if the
 * message is recent enough to still be in the send history.
 * Inputs: central (the hand), c (the ACK characteristic).
 * Outputs: none.
 * Side effects: updates echoed, rttSum and rttMax.
 */
static void onAck(BLEDevice central, BLECharacteristic c) {
  (void)central;
  uint16_t s;
  if (!decodeAckMsg(c.value(), c.valueLength(), &s)) return;
  uint8_t slot = s % HISTORY;
  if (sentSeq[slot] != s) return;            // too old to time
  uint32_t rtt = millis() - sentAt[slot];
  echoed++;
  rttSum += rtt;
  if (rtt > rttMax) rttMax = rtt;
}

/*
 * Starts BLE with the same service and characteristics as the real glove and advertises.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud and BLE, registers onAck and starts advertising;
 *   halts if BLE fails.
 */
void setup() {
  Serial.begin(115200);
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) {}
  if (!BLE.begin()) {
    Serial.println("BLE.begin() failed: update the radio firmware");
    while (true) {}
  }
  BLE.setTimeout(1000); // ATT operation timeout window
  BLE.setLocalName(BLE_GLOVE_NAME);
  BLE.setAdvertisedService(handService);
  handService.addCharacteristic(poseChar);
  handService.addCharacteristic(ackChar);
  BLE.addService(handService);
  ackChar.setEventHandler(BLEWritten, onAck);
  BLE.advertise();
  Serial.println("Advertising. Waiting for bluetooth_hand...");
}

/*
 * While the hand is connected, sends a numbered test message every 20 ms and every 5 s prints
 * the average and maximum round trip with PASS/FAIL. Sending 'r' resets the counters.
 * Inputs: none (reads Serial and the link).
 * Outputs: none.
 * Side effects: polls BLE, writes the POSE characteristic, updates the counters and send
 *   history, and prints to Serial.
 */
void loop() {
  BLE.poll();
  if (Serial.available() && Serial.read() == 'r') {
    resetStats();
    Serial.println("Counters reset.");
  }

  uint32_t now = millis();
  bool linked = BLE.connected() && poseChar.subscribed();

  if (linked && now - lastSend >= SEND_MS) {
    lastSend = now;
    pose_msg p = {};
    p.seq = seq;
    for (uint8_t i = 0; i < NUM_FINGERS; i++) p.finger[i] = (uint16_t)((seq * 10 + i * 200) % (FINGER_MAX + 1));
    uint8_t buf[POSE_MSG_SIZE];
    encodePoseMsg(p, buf);
    sentAt[seq % HISTORY] = now;
    sentSeq[seq % HISTORY] = seq;
    poseChar.writeValue(buf, POSE_MSG_SIZE);
    seq++;
    sent++;
  }

  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    if (!linked) {
      Serial.println("Not connected.");
      return;
    }
    uint32_t avg = echoed ? rttSum / echoed : 0;
    bool pass = echoed > 0 && avg <= RTT_AVG_MAX_MS && rttMax <= RTT_MAX_MS;
    Serial.print("sent="); Serial.print(sent);
    Serial.print(" echoed="); Serial.print(echoed);
    Serial.print(" rtt avg="); Serial.print(avg);
    Serial.print(" ms max="); Serial.print(rttMax);
    Serial.print(" ms (one-way ~ avg/2)  ");
    Serial.println(pass ? "PASS" : "FAIL");
  }
}
