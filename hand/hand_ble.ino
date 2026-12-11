// hand/hand_ble.ino
// Bluetooth central for the hand.
// serviceLink() keeps a link to the glove: it scans, connects, subscribes to
// POSE, and starts over whenever the link drops. Every BLE call is bounded by
// BLE.setTimeout, and the watchdog is never pet in here (only once per loop).

// Not compiled with WIRED_LINK (hand_wired.ino replaces it).

#ifndef WIRED_LINK

static bool linkEnabled = false;
static bool scanning = false;
static bool connected = false;
static bool firstPktPending = false;  // next packet is the first on this connection
static BLEDevice glove;
static BLECharacteristic poseCharacteristic;
static BLECharacteristic ackCharacteristic;

/*
 * Starts BLE. If it fails, resets the WiFi/BLE chip and the board. Scanning starts only after
 * startListening().
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts BLE; resets the board if BLE fails.
 */
void initLink() {
  if (!BLE.begin()) {
    Serial.println("BLE failed to start. Attempting a reset...");
    delay(1000);
    static const char RESET[] = "AT+RESET\n";
    Serial2.write(RESET, sizeof(RESET) - 1);
    delay(2000);
    NVIC_SystemReset();
  }
  BLE.setTimeout(1000); // ATT operation timeout window (to avoid certain functions hanging)
}

/*
 * Connects to a glove found by the scan and subscribes to its POSE messages. One attempt per
 * call; on failure the next loop pass scans again.
 * Inputs: peripheral (the device found by the scan).
 * Outputs: returns true if connected and subscribed.
 * Side effects: connects to the glove and saves it and its POSE and ACK characteristics;
 *   disconnects on failure.
 */
bool connectToGlove(BLEDevice peripheral) {
  if (!peripheral.connect() || !peripheral.discoverAttributes()) {
    peripheral.disconnect(); // documentation recommends disconnect before trying again
    return false;
  }
  BLECharacteristic pose = peripheral.characteristic(UUID_CHARACTERISTIC_POSE);
  BLECharacteristic ack = peripheral.characteristic(UUID_CHARACTERISTIC_ACK);
  if (!pose || !ack || !pose.canSubscribe() || !pose.subscribe()) {
    peripheral.disconnect();
    return false;
  }
  glove = peripheral;
  poseCharacteristic = pose;
  ackCharacteristic = ack;
  return true;
}

/*
 * Keeps the link to the glove up; called once per loop. Does nothing until startListening().
 * Scans for the glove, connects, and scans again whenever the link drops.
 * Inputs: none.
 * Outputs: none.
 * Side effects: runs BLE.poll(), starts and stops scanning, connects, updates the link flags
 *   and prints link changes to Serial.
 */
void serviceLink() {
  BLE.poll();
  if (!linkEnabled) {
    return;
  }
  if (connected) {
    if (glove.connected()) {
      return;
    }
    connected = false; // link dropped: scan again
    Serial.println("Disconnected from glove");
  }
  if (!scanning) {
    BLE.scanForUuid(UUID_SERVICE_HAND);
    scanning = true;
  }
  BLEDevice peripheral = BLE.available();
  if (!peripheral) {
    return;
  }
  BLE.stopScan();
  scanning = false;
  if (connectToGlove(peripheral)) {
    connected = true;
    firstPktPending = true;
    Serial.print("Connected to glove ");
    Serial.println(peripheral.address());
  }
}

/*
 * State machine input (linkUp): connected to the glove.
 * Inputs: none.
 * Outputs: returns true if the link is up.
 * Side effects: none.
 */
bool isLinkUp() {
  return connected && glove.connected();
}

/*
 * State machine input (pktReady): copies the newest pose packet since the last call into buf.
 * firstPkt is true for the first packet after each (re)connect.
 * Inputs: buf (where to copy the packet), len and firstPkt (filled in).
 * Outputs: returns true if a new packet was copied.
 * Side effects: writes buf, len and firstPkt; clears the first-packet flag.
 */
bool takePacket(uint8_t buf[], size_t* len, bool* firstPkt) {
  if (!isLinkUp() || !poseCharacteristic.valueUpdated()) {
    return false;
  }
  *len = poseCharacteristic.valueLength();
  if (*len <= POSE_MSG_SIZE) {
    memcpy(buf, poseCharacteristic.value(), *len);
  } // a longer value is left uncopied; decodePoseMsg rejects its length
  *firstPkt = firstPktPending;
  firstPktPending = false;
  return true;
}

#ifndef TESTING
/*
 * State machine output: starts scanning for and connecting to the glove.
 * Inputs: none.
 * Outputs: none.
 * Side effects: sets linkEnabled, so serviceLink starts scanning.
 */
void startListening() {
  linkEnabled = true;
}

/*
 * State machine output: tells the glove which packet was accepted (BLE write without response).
 * Inputs: seq (sequence number of the accepted packet).
 * Outputs: none.
 * Side effects: encodes the ACK and writes the glove's ACK characteristic, if connected.
 */
void sendAck(uint16_t seq) {
  if (!isLinkUp()) {
    return;
  }
  uint8_t buf[ACK_MSG_SIZE];
  encodeAckMsg(seq, buf);
  ackCharacteristic.writeValue(buf, ACK_MSG_SIZE, false);
}
#endif

#endif // WIRED_LINK
