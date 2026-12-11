// glove/glove_ble.ino
// Bluetooth peripheral for the glove.
// Advertises one service: POSE (notify, glove -> hand) and ACK (write, hand -> glove).
// Not compiled with WIRED_LINK (glove_wired.ino replaces it).

#ifndef WIRED_LINK

BLEService handService(UUID_SERVICE_HAND);
BLECharacteristic poseCharacteristic(UUID_CHARACTERISTIC_POSE, BLERead | BLENotify, POSE_MSG_SIZE, true);
BLECharacteristic ackCharacteristic(UUID_CHARACTERISTIC_ACK, BLEWrite | BLEWriteWithoutResponse, ACK_MSG_SIZE, true);

/* Set by onAckWritten (runs inside BLE.poll(), not an ISR), cleared by takeAck */
static bool ackReceived = false;

/*
 * Called by the BLE library (inside BLE.poll(), not an ISR) when the hand writes the ACK
 * characteristic.
 * Inputs: central (the hand), characteristic (the ACK characteristic).
 * Outputs: none.
 * Side effects: sets ackReceived if the ACK decodes.
 */
void onAckWritten(BLEDevice central, BLECharacteristic characteristic) {
  uint16_t seq;
  if (decodeAckMsg(characteristic.value(), characteristic.valueLength(), &seq)) {
    ackReceived = true;
  }
}

/*
 * Starts BLE and sets up the service with the POSE and ACK characteristics. Does not advertise
 * yet (the state machine decides when). If BLE fails to start, resets the WiFi/BLE chip and the
 * board.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts BLE, adds the service and registers onAckWritten; resets the board if
 *   BLE fails.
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
  BLE.setLocalName(BLE_GLOVE_NAME);
  handService.addCharacteristic(poseCharacteristic);
  handService.addCharacteristic(ackCharacteristic);
  BLE.addService(handService);
  BLE.setAdvertisedService(handService);
  BLE.setAdvertisingInterval(200); // 125 ms between advertisements, to reduce congestion
  ackCharacteristic.setEventHandler(BLEWritten, onAckWritten);
}

/*
 * Processes Bluetooth events, which is where ACK writes arrive; called once per loop.
 * Inputs: none.
 * Outputs: none.
 * Side effects: runs BLE.poll(), which may call onAckWritten.
 */
void pollLink() {
  BLE.poll();
}

/*
 * State machine input (linkUp): the hand is connected and subscribed to POSE.
 * Inputs: none.
 * Outputs: returns true if the link is up.
 * Side effects: none.
 */
bool isLinkUp() {
  return BLE.connected() && poseCharacteristic.subscribed();
}

/*
 * State machine input (ackFlag): whether an ACK arrived since the last call.
 * Inputs: none.
 * Outputs: returns true if an ACK arrived.
 * Side effects: clears ackReceived.
 */
bool takeAck() {
  bool a = ackReceived;
  ackReceived = false;
  return a;
}

#ifndef TESTING
/*
 * State machine output: advertises so the hand can find and connect to the glove.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts BLE advertising.
 */
void startAdvertising() {
  BLE.advertise();
}

/*
 * State machine output: drops the connection to the hand (if connected) and stops advertising.
 * Inputs: none.
 * Outputs: none.
 * Side effects: disconnects from the hand and stops advertising.
 */
void disconnect() {
  if (BLE.connected()) {
    BLE.disconnect();
  }
  BLE.stopAdvertise();
}

/*
 * State machine output: sends one pose packet {seq, bend[0..4], crc} to the hand as a BLE
 * notification.
 * Inputs: seq (sequence number), bend (the five finger bends, 0 to FINGER_MAX).
 * Outputs: none.
 * Side effects: encodes the packet and writes the POSE characteristic.
 */
void sendPacket(uint16_t seq, const uint16_t bend[]) {
  pose_msg msg;
  msg.seq = seq;
  for (int i = 0; i < NUM_FINGERS; i++) {
    msg.finger[i] = bend[i];
  }
  msg.wrist = 0;
  msg.flags = FLAG_CALIBRATED;
  uint8_t buf[POSE_MSG_SIZE];
  encodePoseMsg(msg, buf);
  poseCharacteristic.writeValue(buf, POSE_MSG_SIZE);
}
#endif

#endif // WIRED_LINK
