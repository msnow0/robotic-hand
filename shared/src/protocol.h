// shared/src/protocol.h
// Message format between the boards: header, data and error detection
// (BLE does the start/end framing for us).
//
// Pose message, glove -> hand, 16 bytes, little-endian:
//   header  [0-1]   seq        counts up by 1 per message, wraps at 65535
//   data    [2-11]  finger[5]  0 = straight .. FINGER_MAX = fully bent
//           [12-13] wrist      reserved, 0 for now
//           [14]    flags      bit 0 = glove is calibrated
//   error   [15]    crc        CRC-8 (poly 0x07) of bytes 0-14
//
// ACK message, hand -> glove, 2 bytes: seq of the last message the hand accepted.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "config.h"

#define POSE_MSG_SIZE 16
#define ACK_MSG_SIZE 2
const uint8_t FLAG_CALIBRATED = 0x01;

static_assert(POSE_MSG_SIZE == 2 + 2 * NUM_FINGERS + 2 + 1 + 1, "message layout must match POSE_MSG_SIZE");

typedef struct {
  uint16_t seq;
  uint16_t finger[NUM_FINGERS];
  int16_t wrist;
  uint8_t flags;
} pose_msg;

uint8_t crc8(const uint8_t* data, size_t len);

void encodePoseMsg(pose_msg msg, uint8_t out[POSE_MSG_SIZE]);
// Returns false (and leaves msg unchanged) if the length is wrong, the CRC
// doesn't match, or a finger value is out of range.
bool decodePoseMsg(const uint8_t* in, size_t len, pose_msg* msg);

void encodeAckMsg(uint16_t seq, uint8_t out[ACK_MSG_SIZE]);
bool decodeAckMsg(const uint8_t* in, size_t len, uint16_t* seq);

// True if seq comes after last, allowing for wraparound (up to 32767 ahead).
bool seqNewer(uint16_t seq, uint16_t last);
