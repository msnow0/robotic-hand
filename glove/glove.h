// glove/glove.h
// Constants, state machine types and function prototypes for the glove board.

// #define TESTING // uncomment to run the unit tests in gloveTests.ino instead of the glove

#include <ArduinoBLE.h>
#include <RobotHandShared.h>

/* Pins (flex sensor pins are in shared config.h) */
const int BUTTON_PIN = 2;     // button between D2 and GND, internal pull-up
const int LED_PIN = LED_BUILTIN;

/* CPU interrupt channel for the sample timer */
const unsigned int SAMPLE_INT = 31;

/* GPT3 clock after dividing PCLKD (48 MHz) by 64 */
const unsigned long CLOCKFREQ = 48000000 / 64;
const unsigned int SAMPLE_TICKS = CLOCKFREQ / 1000 * SAMPLE_PERIOD_MS;  // 15000 ticks = 20 ms

/* Signal processing */
const uint8_t ADC_BITS = 14;          // UNO R4: readings 0..16383
const uint8_t ADC_OVERSAMPLE = 4;     // readings averaged per sample
const uint8_t SMOOTH_SHIFT = 1;       // low-pass filter: new = old + (reading - old) / 2^SMOOTH_SHIFT
const uint16_t MOVE_THRESH = 30;      // bend change (out of FINGER_MAX) that counts as movement
const uint16_t MIN_RANGE = 500;       // calibration rejected if a finger's open and closed readings differ by less (ADC counts)
const unsigned long DEBOUNCE_MS = 250;   // presses closer together than this are contact bounce (measured up to ~160 ms on the breadboard button)

typedef enum {
  s_CALIBRATE = 1,
  s_CONNECT = 2,
  s_STREAM = 3,
  s_SLEEP = 4,
} fsm_state;

/* Which calibration reading the next button press records */
typedef enum {
  CAL_OPEN = 0,    // hand flat
  CAL_CLOSED = 1,  // fist
} cal_step;

typedef struct {
  uint16_t flexMin[NUM_FINGERS];   // reading with the hand flat (bend 0)
  uint16_t flexMax[NUM_FINGERS];   // reading with a fist (bend FINGER_MAX); either can be the larger number
  bool calDone;
  cal_step calStep;
  uint16_t bend[NUM_FINGERS];      // bend in the last packet sent, 0..FINGER_MAX
  uint16_t prevBend[NUM_FINGERS];  // bend at the last detected movement
  uint16_t seq;                    // seq of the next packet
  unsigned long lastAckMs;
  unsigned long lastMotionMs;
  fsm_state state;
} full_state;

/* State machine */
full_state initState();
full_state updateSM(full_state currState, bool tickFlag, const uint16_t flex[], bool calBtn, bool wakeBtn,
                    bool linkUp, bool ackFlag, unsigned long mils);

/* Helpers (glove_utils.ino) */
uint16_t normalize(uint16_t reading, uint16_t flexMin, uint16_t flexMax);
bool calValid(const uint16_t flexMin[], const uint16_t flex[]);
bool moved(const uint16_t bend[], const uint16_t prevBend[]);
uint16_t smoothReading(uint16_t prev, uint16_t reading);
void readFlex(uint16_t flex[], bool smooth);
void updateLed(unsigned long mils);

/* Outputs: real versions in glove_utils.ino / glove_ble.ino / gpt.ino,
 * mock versions in gloveTests.ino when TESTING is defined */
void startAdvertising();
void disconnect();
void enableTimerISR();
void disableTimerISR();
void sendPacket(uint16_t seq, const uint16_t bend[]);
void setLed(led_mode mode);

/* Start-1 outputs, run once in setup() */
void initPeripherals();
void printCalibrationStep(full_state before, full_state after, const uint16_t flex[]);

/* Link to the hand: Bluetooth (glove_ble.ino) or, with WIRED_LINK, serial cable (glove_wired.ino) */
void initLink();
void pollLink();
bool isLinkUp();
bool takeAck();

/* Interrupts and GPT (gpt.ino) */
void configureMCUInterrupt(unsigned int cpu_int_id, unsigned int IELS_bits, void(* isr)());
inline void clearIRQ(unsigned int cpu_int_id) {
  R_ICU->IELSR_b[cpu_int_id].IR = 0;
  NVIC_ClearPendingIRQ((IRQn_Type) cpu_int_id);
}
void configureGPT(R_GPT0_Type* r_gpt, unsigned int TPCS_bits);
void startGPTcount(R_GPT0_Type* r_gpt, unsigned int ticks);
void sampleISR();
void buttonISR();

/* Watchdog (wdt.ino) */
void enableWDT();
void petWDT();

/* Tests (gloveTests.ino) */
bool testAll();
