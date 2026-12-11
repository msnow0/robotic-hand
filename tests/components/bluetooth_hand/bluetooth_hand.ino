// tests/components/bluetooth_hand
// Bluetooth test, hand side (central). Upload bluetooth_glove to the other board.
// Connects to the glove, checks every message (CRC, sequence), counts lost ones
// from gaps in the sequence, and echoes each seq back so the glove can time it.
// Every 5 s prints received / lost / bad counts. Serial Monitor at 115200.
// Send 'r' to reset the counters.
// PASS if loss <= LOSS_MAX_PCT and no bad messages (adjust).

#include <ArduinoBLE.h>
#include <RobotHandShared.h>

static const uint32_t REPORT_MS = 5000;
static const float LOSS_MAX_PCT = 2.0f;

static BLEDevice glove;
static BLECharacteristic poseChar, ackChar;
static bool haveSeq = false;
static uint16_t lastSeq = 0;
static uint32_t received = 0, lost = 0, bad = 0, stale = 0;
static uint32_t lastReport = 0;

/*
 * Clears the message counters.
 * Inputs: none.
 * Outputs: none.
 * Side effects: zeroes received, lost, bad and stale.
 */
static void resetStats() {
  received = lost = bad = stale = 0;
}

/*
 * Scans for bluetooth_glove, connects and subscribes to its test messages.
 * Inputs: none.
 * Outputs: returns true if connected and subscribed.
 * Side effects: scans, connects and saves the glove and its characteristics; prints progress to
 *   Serial.
 */
static bool connectToGlove() {
  BLE.scanForUuid(UUID_SERVICE_HAND);
  Serial.println("Scanning for bluetooth_glove...");
  BLEDevice dev;
  while (!(dev = BLE.available())) BLE.poll();
  BLE.stopScan();
  Serial.print("Found ");
  Serial.println(dev.address());
  if (!dev.connect() || !dev.discoverAttributes()) {
    Serial.println("Connect failed");
    dev.disconnect();
    return false;
  }
  poseChar = dev.characteristic(UUID_CHARACTERISTIC_POSE);
  ackChar = dev.characteristic(UUID_CHARACTERISTIC_ACK);
  if (!poseChar || !ackChar || !poseChar.subscribe()) {
    Serial.println("Characteristics missing or subscribe failed");
    dev.disconnect();
    return false;
  }
  glove = dev;
  haveSeq = false;
  Serial.println("Connected.");
  return true;
}

/*
 * Starts BLE; connecting happens in loop().
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud and BLE; halts if BLE fails.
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
}

/*
 * Keeps the connection up, checks every message (CRC and sequence), counts lost ones from gaps
 * in the sequence, echoes each sequence number back, and every 5 s prints the counts with
 * PASS/FAIL. Sending 'r' resets the counters.
 * Inputs: none (reads Serial and the link).
 * Outputs: none.
 * Side effects: reconnects when needed, writes the ACK characteristic, updates the counters and
 *   prints to Serial.
 */
void loop() {
  if (!glove || !glove.connected()) {
    if (glove) Serial.println("Disconnected.");
    glove = BLEDevice();
    while (!connectToGlove()) {}
  }
  BLE.poll();

  if (Serial.available() && Serial.read() == 'r') {
    resetStats();
    Serial.println("Counters reset.");
  }

  if (poseChar.valueUpdated()) {
    pose_msg p;
    if (!decodePoseMsg(poseChar.value(), poseChar.valueLength(), &p)) {
      bad++;
    } else if (haveSeq && !seqNewer(p.seq, lastSeq)) {
      stale++;
    } else {
      if (haveSeq) lost += (uint16_t)(p.seq - lastSeq) - 1;
      lastSeq = p.seq;
      haveSeq = true;
      received++;
      uint8_t buf[ACK_MSG_SIZE];
      encodeAckMsg(p.seq, buf);
      ackChar.writeValue(buf, ACK_MSG_SIZE, false);
    }
  }

  uint32_t now = millis();
  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    uint32_t total = received + lost;
    float lossPct = total ? 100.0f * lost / total : 0.0f;
    bool pass = received > 0 && lossPct <= LOSS_MAX_PCT && bad == 0;
    Serial.print("received="); Serial.print(received);
    Serial.print(" lost="); Serial.print(lost);
    Serial.print(" ("); Serial.print(lossPct, 1); Serial.print("%)");
    Serial.print(" bad="); Serial.print(bad);
    Serial.print(" stale="); Serial.print(stale);
    Serial.print("  ");
    Serial.println(pass ? "PASS" : "FAIL");
  }
}
