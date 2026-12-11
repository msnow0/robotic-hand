// hand/hand.h
// Constants, state machine types and function prototypes for the hand board.

// #define TESTING // uncomment to run the unit tests in handTests.ino instead of the hand

#include <ArduinoBLE.h>
#include <Servo.h>
#include <RobotHandShared.h>

/* Pins (servo pins and angles are in shared config.h) */
const int LED_PIN = LED_BUILTIN;

/* Servo motion */
const uint8_t MAX_STEP_DEG = 8;               // max servo change per packet (8 deg / 20 ms = 400 deg/s)
const unsigned long SERVO_SETTLE_MS = 500;    // wait after startup before following the glove
const unsigned long EASE_STEP_MS = 20;        // SLEEP: how often to step the servos toward open

typedef enum {
  s_INIT = 1,
  s_WAIT_LINK = 2,
  s_TRACK = 3,
  s_FAILSAFE = 4,
  s_SLEEP = 5,
} fsm_state;

typedef struct {
  unsigned long initMs;
  unsigned long lastPktMs;    // time of the last accepted packet
  unsigned long lastAckMs;    // time of the last ACK sent
  unsigned long lastStepMs;   // SLEEP: time of the last easing step
  uint16_t lastSeq;           // seq of the last accepted packet
  bool attached;              // servos powered (PWM on)
  uint8_t pose[NUM_FINGERS];  // current servo angles, degrees
  fsm_state state;
} full_state;

/* State machine */
full_state initState(unsigned long mils);
full_state updateSM(full_state currState, bool pktReady, bool pktOk, bool firstPkt, pose_msg pkt,
                    bool linkUp, unsigned long mils);

/* Servo limits the state machine uses (hand_utils.ino): the tuned values from
 * config.h and MAX_STEP_DEG. NEUTRAL is the open pose, openDeg(0..4). With TESTING, the state machine tests use fixed
 * limits instead (open 10, closed 170, step 8), so their expected angles stay
 * the same however config.h is tuned; the property tests check the tuned values. */
uint8_t openDeg(int finger);
uint8_t closedDeg(int finger);
uint8_t maxStepDeg();
#ifdef TESTING
extern bool useTunedLimits;
#endif

/* Helpers (hand_utils.ino) */
uint8_t fingerToAngle(int finger, uint16_t value);
uint8_t stepToward(uint8_t current, uint8_t target, uint8_t maxStep);
void updateLed(unsigned long mils);

/* Outputs: real versions in hand_utils.ino / hand_ble.ino,
 * mock versions in handTests.ino when TESTING is defined */
void startListening();
void attachServos();
void writeServos(const uint8_t angles[]);
void detachServos();
void sendAck(uint16_t seq);
void setLed(led_mode mode);

/* Link to the glove: Bluetooth (hand_ble.ino) or, with WIRED_LINK, serial cable (hand_wired.ino) */
void initLink();
void serviceLink();
bool isLinkUp();
bool takePacket(uint8_t buf[], size_t* len, bool* firstPkt);

/* Watchdog (wdt.ino) */
void enableWDT();
void petWDT();

/* Tests (handTests.ino) */
bool testAll();
