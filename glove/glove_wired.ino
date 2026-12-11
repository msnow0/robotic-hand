// glove/glove_wired.ino
// Backup link to the hand over a 3-wire serial cable (Serial1, pins D0/D1), used
// instead of glove_ble.ino when WIRED_LINK is defined in shared config.h.
// Same messages as Bluetooth, each preceded by WIRED_SYNC1, WIRED_SYNC2 (the cable
// has no framing of its own). The state machine is unchanged: the link counts as
// up from startAdvertising() until disconnect(), and a missing hand shows up as
// the usual 500 ms ACK timeout.

#ifdef WIRED_LINK

static bool linkEnabled = false;          // between startAdvertising() and disconnect()
static bool ackReceived = false;          // set by pollLink, cleared by takeAck
static uint8_t ackBuf[ACK_MSG_SIZE];
static uint8_t ackPos = 0;
static uint8_t syncSeen = 0;              // sync bytes matched so far (0..2)

/* Starts the serial port to the hand */
void initLink() {
  Serial1.begin(WIRED_BAUD);
}

/* Reads any bytes from the hand and decodes complete ACK messages; call once per loop */
void pollLink() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t) Serial1.read();
    if (syncSeen < 2) {
      if ((syncSeen == 0 && b == WIRED_SYNC1) || (syncSeen == 1 && b == WIRED_SYNC2)) {
        syncSeen++;
      } else {
        syncSeen = (b == WIRED_SYNC1) ? 1 : 0;
      }
      continue;
    }
    ackBuf[ackPos++] = b;
    if (ackPos == ACK_MSG_SIZE) {
      uint16_t seq;
      if (decodeAckMsg(ackBuf, ACK_MSG_SIZE, &seq) && linkEnabled) {
        ackReceived = true;
      }
      ackPos = 0;
      syncSeen = 0;
    }
  }
}

/* Input: the link is enabled (the hand's presence is checked by the ACK timeout) */
bool isLinkUp() {
  return linkEnabled;
}

/* Input (ackFlag): an ACK arrived since the last call */
bool takeAck() {
  bool a = ackReceived;
  ackReceived = false;
  return a;
}

#ifndef TESTING
/* Output: enable the link (the wired equivalent of advertising) */
void startAdvertising() {
  linkEnabled = true;
}

/* Output: disable the link */
void disconnect() {
  linkEnabled = false;
}

/* Output: send one pose packet {seq, bend[0..4], crc} to the hand, framed with the sync bytes */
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
  Serial1.write(WIRED_SYNC1);
  Serial1.write(WIRED_SYNC2);
  Serial1.write(buf, POSE_MSG_SIZE);
}
#endif

#endif // WIRED_LINK
