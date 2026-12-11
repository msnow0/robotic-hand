// hand/hand_wired.ino
// Backup link to the glove over a 3-wire serial cable (Serial1, pins D0/D1), used
// instead of hand_ble.ino when WIRED_LINK is defined in shared config.h.
// Messages arrive as WIRED_SYNC1, WIRED_SYNC2, then the same 16 bytes as over
// Bluetooth. The link counts as up while messages keep arriving (within
// WIRED_LINK_TIMEOUT_MS); the first message after it comes up is flagged
// firstPkt, as after a Bluetooth reconnect.

#ifdef WIRED_LINK

static bool linkEnabled = false;          // set by startListening()
static uint8_t rxBuf[POSE_MSG_SIZE];
static uint8_t rxPos = 0;
static uint8_t syncSeen = 0;              // sync bytes matched so far (0..2)
static uint8_t pending[POSE_MSG_SIZE];    // newest complete message, not yet taken
static bool pendingReady = false;
static bool gotMessage = false;
static unsigned long lastMessageMs = 0;
static bool wasUp = false;
static bool firstPktPending = false;

/* Starts the serial port to the glove */
void initLink() {
  Serial1.begin(WIRED_BAUD);
}

/* Input: a message arrived within WIRED_LINK_TIMEOUT_MS */
bool isLinkUp() {
  return linkEnabled && gotMessage && millis() - lastMessageMs < WIRED_LINK_TIMEOUT_MS;
}

/* Reads bytes from the glove and keeps the newest complete message; call once per loop.
 * Does nothing (and discards input) until startListening(). */
void serviceLink() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t) Serial1.read();
    if (!linkEnabled) {
      continue;
    }
    if (syncSeen < 2) {
      if ((syncSeen == 0 && b == WIRED_SYNC1) || (syncSeen == 1 && b == WIRED_SYNC2)) {
        syncSeen++;
      } else {
        syncSeen = (b == WIRED_SYNC1) ? 1 : 0;
      }
      continue;
    }
    rxBuf[rxPos++] = b;
    if (rxPos == POSE_MSG_SIZE) {
      memcpy(pending, rxBuf, POSE_MSG_SIZE);
      pendingReady = true;
      gotMessage = true;
      lastMessageMs = millis();
      rxPos = 0;
      syncSeen = 0;
    }
  }
  bool up = isLinkUp();
  if (up && !wasUp) {
    firstPktPending = true;
    Serial.println("Connected to glove (wired)");
  } else if (!up && wasUp) {
    Serial.println("Disconnected from glove (wired)");
  }
  wasUp = up;
}

/*
 * Input (pktReady): copies the newest message since the last call into buf.
 * firstPkt is true for the first message after the link comes up.
 */
bool takePacket(uint8_t buf[], size_t* len, bool* firstPkt) {
  if (!pendingReady) {
    return false;
  }
  memcpy(buf, pending, POSE_MSG_SIZE);
  *len = POSE_MSG_SIZE;
  *firstPkt = firstPktPending;
  firstPktPending = false;
  pendingReady = false;
  return true;
}

#ifndef TESTING
/* Output: start accepting messages from the glove */
void startListening() {
  linkEnabled = true;
}

/* Output: tell the glove which message was accepted, framed with the sync bytes */
void sendAck(uint16_t seq) {
  if (!isLinkUp()) {
    return;
  }
  uint8_t buf[ACK_MSG_SIZE];
  encodeAckMsg(seq, buf);
  Serial1.write(WIRED_SYNC1);
  Serial1.write(WIRED_SYNC2);
  Serial1.write(buf, ACK_MSG_SIZE);
}
#endif

#endif // WIRED_LINK
