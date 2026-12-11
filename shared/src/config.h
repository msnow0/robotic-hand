// shared/src/config.h
// Values the glove and the hand must agree on, plus the wiring that the board
// programs and their component tests share. Change a value here, then
// re-upload every sketch that uses it.
#pragma once
#include <Arduino.h>

/* Fingers: order everywhere is thumb, index, middle, ring, pinky */
#define NUM_FINGERS 5
const uint16_t FINGER_MAX = 1000;       // finger value: 0 = straight, FINGER_MAX = fully bent

/* Timing (ms) */
const unsigned long SAMPLE_PERIOD_MS = 20;    // glove reads the flex sensors and sends one packet every 20 ms (GPT interrupt)
const unsigned long ACK_PERIOD_MS = 100;      // hand ACKs at most this often
const unsigned long ACK_TIMEOUT_MS = 500;     // glove: no ACK for this long -> link is down
const unsigned long FAILSAFE_MS = 200;        // hand: no valid message for this long -> FAILSAFE
const unsigned long IDLE_MS = 5UL * 60UL * 1000UL;  // 5 min without finger movement (glove) / packets (hand) -> SLEEP

/* Backup link, only for a demo where Bluetooth is unavailable; Bluetooth is the design.
 * Uncomment WIRED_LINK (this one line covers both boards, then re-upload both)
 * to use a 3-wire serial cable instead of Bluetooth:
 * glove D1 (TX) -> hand D0 (RX), hand D1 (TX) -> glove D0 (RX), glove GND -> hand GND.
 * Each message is sent as WIRED_SYNC1, WIRED_SYNC2, then the same bytes as over Bluetooth. */
// #define WIRED_LINK
const unsigned long WIRED_BAUD = 115200;
const uint8_t WIRED_SYNC1 = 0xA5;
const uint8_t WIRED_SYNC2 = 0x5A;
const unsigned long WIRED_LINK_TIMEOUT_MS = 500;  // hand: no message for this long -> link down

/* Bluetooth service and characteristic UUIDs */
#define BLE_GLOVE_NAME "RobotHandGlove"
#define UUID_SERVICE_HAND "6b1e0001-3c5a-4f9e-9a52-7d1c2f0e8a10"
#define UUID_CHARACTERISTIC_POSE "6b1e0002-3c5a-4f9e-9a52-7d1c2f0e8a10"  // glove -> hand, notify
#define UUID_CHARACTERISTIC_ACK "6b1e0003-3c5a-4f9e-9a52-7d1c2f0e8a10"   // hand -> glove, write

/* Glove wiring: each flex sensor is 5V -> sensor -> pin -> 47 kOhm -> GND */
const int FLEX_PINS[NUM_FINGERS] = {A0, A1, A2, A3, A4};

/* Hand wiring and servo angles (degrees) for a straight and a fully bent finger.
 * Tune with tests/components/servo_test once the strings are tied: move each finger
 * with +/- until it is fully straight / fully bent, then set the value about 5 degrees
 * short of that point, so the servo never stalls against the finger's end stop (R3:
 * a stalled MG996R draws ~2.5 A and strains the tendon). If a finger moves the wrong
 * way, swap its two numbers. The hand never commands an angle outside these limits. */
const int SERVO_PINS[NUM_FINGERS] = {3, 5, 6, 9, 10};
// Fully counterclockwise (180) is fully lax on our hand and lower angles curl the
// fingers, except the index, whose servo turns the other way (lax at 0).
// Tuned with tests/components/servo_test: each finger reaches a full curl at the far end
// without buzzing.
const uint8_t SERVO_OPEN_DEG[NUM_FINGERS] = {180, 0, 180, 180, 180};
const uint8_t SERVO_CLOSED_DEG[NUM_FINGERS] = {0, 180, 0, 0, 0};

/* Status LED patterns */
typedef enum {
  LED_OFF = 0,
  LED_ON = 1,
  LED_BLINK_SLOW = 2,
  LED_BLINK_FAST = 3,
} led_mode;
