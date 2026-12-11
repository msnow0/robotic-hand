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

/* Called by the BLE library when the hand writes the ACK characteristic */
void onAckWritten(BLEDevice central, BLECharacteristic characteristic) {
  uint16_t seq;
  if (decodeAckMsg(characteristic.value(), characteristic.valueLength(), &seq)) {
    ackReceived = true;
  }
}

/*
 * Starts BLE and sets up the service. Does not advertise yet (the state machine
 * decides when). If BLE fails to start, resets the WiFi/BLE chip and the board.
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

/* Processes Bluetooth events (ACK writes arrive here); call once per loop */
void pollLink() {
  BLE.poll();
}

/* Input: the hand is connected and subscribed to POSE */
bool isLinkUp() {
  return BLE.connected() && poseCharacteristic.subscribed();
}

/* Input (ackFlag): an ACK arrived since the last call */
bool takeAck() {
  bool a = ackReceived;
  ackReceived = false;
  return a;
}

#ifndef TESTING
/* Output: advertise so the hand can find and connect to the glove */
void startAdvertising() {
  BLE.advertise();
}

/* Output: drop the connection to the hand (if connected) and stop advertising */
void disconnect() {
  if (BLE.connected()) {
    BLE.disconnect();
  }
  BLE.stopAdvertise();
}

/* Output: send one pose packet {seq, bend[0..4], crc} to the hand (BLE notification) */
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
