// tests/protocol_tests
// Property tests for the shared message format (shared/src/protocol.*).
// Upload to either board (no wiring) and read the results in the Serial
// Monitor (115200). Checks that sender and receiver agree on the format.
#include <RobotHandShared.h>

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
 * Builds a test pose message with a different value for each finger.
 * Inputs: seq (sequence number), value (base finger value).
 * Outputs: returns the message.
 * Side effects: none.
 */
pose_msg sampleMsg(uint16_t seq, uint16_t value) {
  pose_msg m;
  m.seq = seq;
  for (int i = 0; i < NUM_FINGERS; i++) {
    m.finger[i] = (uint16_t) ((value + 200 * i) % (FINGER_MAX + 1));
  }
  m.wrist = -42;
  m.flags = FLAG_CALIBRATED;
  return m;
}

/*
 * Compares two pose messages field by field.
 * Inputs: a, b (the messages).
 * Outputs: returns true if they are equal.
 * Side effects: none.
 */
bool sameMsg(pose_msg a, pose_msg b) {
  for (int i = 0; i < NUM_FINGERS; i++) {
    if (a.finger[i] != b.finger[i]) {
      return false;
    }
  }
  return a.seq == b.seq && a.wrist == b.wrist && a.flags == b.flags;
}

/*
 * Property test for pose messages, over many messages: decode(encode(m)) == m; flipping any
 * single bit of the encoded message makes decode reject it; a wrong length or a finger value
 * above FINGER_MAX is rejected.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testPoseMsg() {
  for (long seq = 0; seq <= 65535; seq += 4099) {
    for (long value = 0; value <= FINGER_MAX; value += 125) {
      pose_msg m = sampleMsg((uint16_t) seq, (uint16_t) value);
      uint8_t buf[POSE_MSG_SIZE];
      encodePoseMsg(m, buf);
      pose_msg out = {};
      propertyAssert(decodePoseMsg(buf, POSE_MSG_SIZE, &out) && sameMsg(m, out), "round trip", seq, value);
      for (int byteIdx = 0; byteIdx < POSE_MSG_SIZE; byteIdx++) {
        for (int bit = 0; bit < 8; bit++) {
          buf[byteIdx] ^= (uint8_t) (1 << bit);
          propertyAssert(!decodePoseMsg(buf, POSE_MSG_SIZE, &out), "single-bit error rejected", byteIdx, bit);
          buf[byteIdx] ^= (uint8_t) (1 << bit);
        }
      }
      propertyAssert(!decodePoseMsg(buf, POSE_MSG_SIZE - 1, &out), "short message rejected", seq, value);
      propertyAssert(!decodePoseMsg(buf, POSE_MSG_SIZE + 1, &out), "long message rejected", seq, value);
    }
  }
  pose_msg bad = sampleMsg(1, 0);
  bad.finger[2] = FINGER_MAX + 1;
  uint8_t buf[POSE_MSG_SIZE];
  encodePoseMsg(bad, buf);
  pose_msg out;
  propertyAssert(!decodePoseMsg(buf, POSE_MSG_SIZE, &out), "finger value above FINGER_MAX rejected", 0, 0);
  Serial.println("All pose message property tests passed!");
}

/*
 * Property test for ACK messages: decode(encode(seq)) == seq; a wrong length is rejected.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testAckMsg() {
  for (long seq = 0; seq <= 65535; seq += 257) {
    uint8_t buf[ACK_MSG_SIZE];
    encodeAckMsg((uint16_t) seq, buf);
    uint16_t out = 0;
    propertyAssert(decodeAckMsg(buf, ACK_MSG_SIZE, &out) && out == seq, "ACK round trip", seq, 0);
    propertyAssert(!decodeAckMsg(buf, 1, &out), "short ACK rejected", seq, 0);
  }
  Serial.println("All ACK message property tests passed!");
}

/*
 * Property test for seqNewer: seqNewer(a, a) is false; seqNewer(a + d, a) is true for d = 1 to
 * 32767, including when a + d wraps past 65535; seqNewer(a, b) and seqNewer(b, a) are never
 * both true.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints a pass line, or halts in propertyAssert on a failure.
 */
void testSeqNewer() {
  for (long a = 0; a <= 65535; a += 1021) {
    propertyAssert(!seqNewer((uint16_t) a, (uint16_t) a), "not newer than itself", a, a);
    for (long d = 1; d <= 32767; d += 509) {
      uint16_t b = (uint16_t) (a + d);
      propertyAssert(seqNewer(b, (uint16_t) a), "a + d is newer than a", a, d);
      propertyAssert(!(seqNewer(b, (uint16_t) a) && seqNewer((uint16_t) a, b)), "not both newer", a, d);
    }
  }
  Serial.println("All seqNewer property tests passed!");
}

/*
 * Runs all the protocol property tests once the Serial Monitor is open.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud and prints the results.
 */
void setup() {
  Serial.begin(115200);
  while (!Serial);
  testPoseMsg();
  testAckMsg();
  testSeqNewer();
  Serial.println("All protocol tests passed!");
}

/*
 * Nothing to do: the tests run once in setup().
 * Inputs: none.
 * Outputs: none.
 * Side effects: none.
 */
void loop() {}
