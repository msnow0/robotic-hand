// shared/src/protocol.cpp
// Encoding, decoding and checks for the messages in protocol.h.
// No hardware calls; tested by tests/protocol_tests.
#include "protocol.h"

/*
 * Computes the CRC-8 (polynomial 0x07) used to detect corrupted messages.
 * Inputs: data (the bytes), len (how many).
 * Outputs: returns the CRC.
 * Side effects: none.
 */
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t) ((crc << 1) ^ 0x07);
      } else {
        crc = (uint8_t) (crc << 1);
      }
    }
  }
  return crc;
}

/*
 * Writes a 16-bit value as two bytes, low byte first.
 * Inputs: p (where to write), v (the value).
 * Outputs: none.
 * Side effects: writes p[0] and p[1].
 */
static void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t) (v & 0xFF);
  p[1] = (uint8_t) (v >> 8);
}

/*
 * Reads a 16-bit value from two bytes, low byte first.
 * Inputs: p (where to read).
 * Outputs: returns the value.
 * Side effects: none.
 */
static uint16_t get16(const uint8_t* p) {
  return (uint16_t) (p[0] | ((uint16_t) p[1] << 8));
}

/*
 * Packs a pose message into its 16-byte format (layout in protocol.h), ending with its CRC.
 * Inputs: msg (the message), out (where to write it).
 * Outputs: none.
 * Side effects: writes the 16 bytes of out.
 */
void encodePoseMsg(pose_msg msg, uint8_t out[POSE_MSG_SIZE]) {
  put16(out, msg.seq);
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    put16(out + 2 + 2 * i, msg.finger[i]);
  }
  put16(out + 12, (uint16_t) msg.wrist);
  out[14] = msg.flags;
  out[15] = crc8(out, POSE_MSG_SIZE - 1);
}

/*
 * Unpacks a received pose message. Rejects it if the length is wrong, the CRC doesn't match, or
 * a finger value is above FINGER_MAX.
 * Inputs: in (the received bytes), len (how many), msg (where to put the result).
 * Outputs: returns true if the message is valid.
 * Side effects: fills in msg only when valid.
 */
bool decodePoseMsg(const uint8_t* in, size_t len, pose_msg* msg) {
  if (in == nullptr || msg == nullptr || len != POSE_MSG_SIZE) {
    return false;
  }
  if (crc8(in, POSE_MSG_SIZE - 1) != in[POSE_MSG_SIZE - 1]) {
    return false;
  }
  pose_msg m;
  m.seq = get16(in);
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    m.finger[i] = get16(in + 2 + 2 * i);
    if (m.finger[i] > FINGER_MAX) {
      return false;
    }
  }
  m.wrist = (int16_t) get16(in + 12);
  m.flags = in[14];
  *msg = m;
  return true;
}

/*
 * Packs an ACK message (the sequence number of the accepted packet) into its 2-byte format.
 * Inputs: seq (sequence number), out (where to write it).
 * Outputs: none.
 * Side effects: writes the 2 bytes of out.
 */
void encodeAckMsg(uint16_t seq, uint8_t out[ACK_MSG_SIZE]) {
  put16(out, seq);
}

/*
 * Unpacks a received ACK message. Rejects it if the length is wrong.
 * Inputs: in (the received bytes), len (how many), seq (where to put the result).
 * Outputs: returns true if the message is valid.
 * Side effects: fills in seq only when valid.
 */
bool decodeAckMsg(const uint8_t* in, size_t len, uint16_t* seq) {
  if (in == nullptr || seq == nullptr || len != ACK_MSG_SIZE) {
    return false;
  }
  *seq = get16(in);
  return true;
}

/*
 * Compares sequence numbers allowing for wraparound: seq is newer if it is 1 to 32767 ahead of
 * last.
 * Inputs: seq (the new number), last (the last accepted number).
 * Outputs: returns true if seq is newer.
 * Side effects: none.
 */
bool seqNewer(uint16_t seq, uint16_t last) {
  return (int16_t) (uint16_t) (seq - last) > 0;
}
