// tests/components/flex_sensor_test
// Component unit test for the 5 flex sensors.
// Each sensor is wired as a voltage divider: one leg to 5V, the other leg to its
// analog pin AND through a fixed resistor to GND.
//
// Two ways to use it (Serial Monitor at 115200 baud, line ending "No line ending"):
//   1. Live view: readings stream continuously. Open Tools > Serial Plotter to
//      watch all 5 fingers as lines while you bend them.
//   2. Recorded trials: hold every finger flat and send 'f', or bend every
//      finger to ~90 degrees and send 'b'. Repeat for TRIALS of each, then send
//      'r' for a per-sensor report (mean, range, separation, repeatability).
//
// Commands:  s = toggle live stream   f = record flat trial   b = record bent trial
//            r = report               c = clear trials        h = help

const uint8_t NUM_SENSORS = 5;
const uint8_t PINS[NUM_SENSORS]   = {A0, A1, A2, A3, A4};   // same as FLEX_PINS in shared/src/config.h
const char*   NAMES[NUM_SENSORS]  = {"thumb", "index", "middle", "ring", "pinky"};

const uint8_t ADC_BITS        = 14;    // UNO R4 supports up to 14-bit reads
const int     SAMPLES_PER_TRIAL = 50;  // readings averaged into one trial value
const int     TRIALS          = 10;    // trials per position
const float   REPEAT_TOL_PCT  = 5.0;   // pass threshold for repeatability; adjust
const float   MIN_SEPARATION  = 500;   // the glove rejects a calibration if flat vs fist differ by less (MIN_RANGE in glove/glove.h)
const unsigned long STREAM_MS = 50;    // live-view print interval

void handleCommand(char c);
void recordTrial(float vals[][TRIALS], int &count, const char* label);
void printLive();
void printReport();
void printHelp();

float flatVals[NUM_SENSORS][TRIALS];
float bentVals[NUM_SENSORS][TRIALS];
int   flatCount = 0;
int   bentCount = 0;
bool  streaming = true;
unsigned long lastPrint = 0;

/*
 * Sets the ADC resolution and prints the commands.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud and prints to Serial.
 */
void setup() {
  Serial.begin(115200);
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) {}   // wait briefly for Serial Monitor
  analogReadResolution(ADC_BITS);
  printHelp();
}

/*
 * Handles any typed command and, while streaming, prints live readings every STREAM_MS.
 * Inputs: none (reads Serial and the sensors).
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void loop() {
  if (Serial.available()) {
    handleCommand(Serial.read());
  }
  if (streaming && millis() - lastPrint >= STREAM_MS) {
    lastPrint = millis();
    printLive();
  }
}

// ---------- commands ----------

/*
 * Runs one typed command: s toggles the live stream, f and b record a flat or bent trial, r
 * prints the report, c clears the trials and h prints help.
 * Inputs: c (the typed character).
 * Outputs: none.
 * Side effects: may record or clear trials and prints to Serial.
 */
void handleCommand(char c) {
  switch (c) {
    case 's':
      streaming = !streaming;
      Serial.println(streaming ? "Live stream ON" : "Live stream OFF");
      break;
    case 'f':
      recordTrial(flatVals, flatCount, "FLAT");
      break;
    case 'b':
      recordTrial(bentVals, bentCount, "BENT");
      break;
    case 'r':
      printReport();
      break;
    case 'c':
      flatCount = 0;
      bentCount = 0;
      Serial.println("Cleared all trials.");
      break;
    case 'h':
      printHelp();
      break;
    default:
      break;   // ignore newlines and other characters
  }
}

// ---------- measurement ----------

/*
 * Averages SAMPLES_PER_TRIAL readings for every sensor and stores them as one trial.
 * Inputs: vals (the trial table for flat or bent), count (trials recorded so far), label (name
 *   to print).
 * Outputs: none.
 * Side effects: reads the sensors, writes vals, increments count and prints the trial.
 */
void recordTrial(float vals[][TRIALS], int &count, const char* label) {
  if (count >= TRIALS) {
    Serial.print(label);
    Serial.println(": already have all trials (send 'c' to clear).");
    return;
  }
  bool wasStreaming = streaming;
  streaming = false;   // keep the output readable while recording

  float sums[NUM_SENSORS] = {0};
  for (int s = 0; s < SAMPLES_PER_TRIAL; s++) {
    for (int i = 0; i < NUM_SENSORS; i++) {
      sums[i] += analogRead(PINS[i]);
    }
    delay(2);
  }

  Serial.print(label);
  Serial.print(" trial ");
  Serial.print(count + 1);
  Serial.print("/");
  Serial.print(TRIALS);
  Serial.print(": ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    vals[i][count] = sums[i] / SAMPLES_PER_TRIAL;
    Serial.print(NAMES[i]);
    Serial.print("=");
    Serial.print(vals[i][count], 0);
    Serial.print(i < NUM_SENSORS - 1 ? "  " : "\n");
  }
  count++;
  streaming = wasStreaming;
}

// ---------- output ----------

/*
 * Prints one reading per sensor as "name:value" pairs, which the Serial Plotter draws as named
 * lines.
 * Inputs: none.
 * Outputs: none.
 * Side effects: reads the sensors and prints to Serial.
 */
void printLive() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(NAMES[i]);
    Serial.print(":");
    Serial.print(analogRead(PINS[i]));
    Serial.print(i < NUM_SENSORS - 1 ? "\t" : "\n");
  }
}

/*
 * Computes the mean, minimum and maximum of a set of trials.
 * Inputs: v (the trial values), n (how many).
 * Outputs: none (results returned in mean, lo and hi).
 * Side effects: writes mean, lo and hi.
 */
void stats(const float* v, int n, float &mean, float &lo, float &hi) {
  mean = 0;
  lo = v[0];
  hi = v[0];
  for (int k = 0; k < n; k++) {
    mean += v[k];
    if (v[k] < lo) lo = v[k];
    if (v[k] > hi) hi = v[k];
  }
  mean /= n;
}

/*
 * Per sensor: flat and bent mean and range, the separation between them, and repeatability (the
 * largest trial-to-trial range as a % of the separation). PASS if flat and bent differ by at
 * least MIN_SEPARATION and repeatability is within tolerance.
 * Inputs: none (uses the recorded trials).
 * Outputs: none.
 * Side effects: prints the report to Serial.
 */
void printReport() {
  if (flatCount == 0 || bentCount == 0) {
    Serial.println("Need at least one flat ('f') and one bent ('b') trial.");
    return;
  }
  Serial.println();
  Serial.print("Report: ");
  Serial.print(flatCount);
  Serial.print(" flat, ");
  Serial.print(bentCount);
  Serial.print(" bent trials. ADC max = ");
  Serial.println((1 << ADC_BITS) - 1);
  Serial.println("sensor   flat mean (range)   bent mean (range)   separation   repeat%   result");

  for (int i = 0; i < NUM_SENSORS; i++) {
    float fMean, fLo, fHi, bMean, bLo, bHi;
    stats(flatVals[i], flatCount, fMean, fLo, fHi);
    stats(bentVals[i], bentCount, bMean, bLo, bHi);

    float separation = fabs(bMean - fMean);
    float worstRange = max(fHi - fLo, bHi - bLo);
    float repeatPct  = separation > 0 ? 100.0 * worstRange / separation : 100.0;
    bool  farEnough  = separation >= MIN_SEPARATION;
    bool  pass       = farEnough && repeatPct <= REPEAT_TOL_PCT;

    Serial.print(NAMES[i]);
    Serial.print("\t ");
    Serial.print(fMean, 0); Serial.print(" ("); Serial.print(fHi - fLo, 0); Serial.print(")\t\t");
    Serial.print(bMean, 0); Serial.print(" ("); Serial.print(bHi - bLo, 0); Serial.print(")\t\t");
    Serial.print(separation, 0); Serial.print("\t\t");
    Serial.print(repeatPct, 1); Serial.print("\t   ");
    Serial.println(pass ? "PASS" : (farEnough ? "FAIL (not repeatable)" : "FAIL (separation under 500: glove calibration will reject this)"));
  }
  Serial.println();
}

/*
 * Prints the list of commands.
 * Inputs: none.
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void printHelp() {
  Serial.println();
  Serial.println("Flex sensor test");
  Serial.println("  s = toggle live stream (use Tools > Serial Plotter to graph)");
  Serial.println("  f = record FLAT trial (all fingers straight)");
  Serial.println("  b = record BENT trial (all fingers ~90 degrees)");
  Serial.println("  r = report    c = clear trials    h = help");
  Serial.println();
}
