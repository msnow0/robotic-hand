// shared/src/protocol.cpp
// Encoding, decoding and checks for the messages in protocol.h.
// No hardware calls; tested by tests/protocol_tests.
#include "protocol.h"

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

static void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t) (v & 0xFF);
  p[1] = (uint8_t) (v >> 8);
}

static uint16_t get16(const uint8_t* p) {
  return (uint16_t) (p[0] | ((uint16_t) p[1] << 8));
}

void encodePoseMsg(pose_msg msg, uint8_t out[POSE_MSG_SIZE]) {
  put16(out, msg.seq);
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    put16(out + 2 + 2 * i, msg.finger[i]);
  }
  put16(out + 12, (uint16_t) msg.wrist);
  out[14] = msg.flags;
  out[15] = crc8(out, POSE_MSG_SIZE - 1);
}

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

void encodeAckMsg(uint16_t seq, uint8_t out[ACK_MSG_SIZE]) {
  put16(out, seq);
}

bool decodeAckMsg(const uint8_t* in, size_t len, uint16_t* seq) {
  if (in == nullptr || seq == nullptr || len != ACK_MSG_SIZE) {
    return false;
  }
  *seq = get16(in);
  return true;
}

bool seqNewer(uint16_t seq, uint16_t last) {
  return (int16_t) (uint16_t) (seq - last) > 0;
}
