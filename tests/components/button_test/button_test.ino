// tests/components/button_test
// Component test for the glove's calibrate / wake button: one leg to D2, the
// diagonally opposite leg to GND (internal pull-up, no resistor).
// Serial Monitor at 115200. Prints the pin level whenever it changes, and the
// number of presses the interrupt has seen (the glove uses the same interrupt).
// PASS: each press prints "pin LOW (pressed)" and the interrupt count goes up.

const int BUTTON_PIN = 2;
volatile unsigned long isrCount = 0;

/*
 * ISR for the button: counts falling edges (presses).
 * Inputs: none.
 * Outputs: none.
 * Side effects: increments isrCount.
 */
void buttonISR() {
  isrCount++;
}

/*
 * Sets up the button pin with its pull-up and the interrupt, then prints instructions.
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts Serial at 115200 baud, sets the pin mode, attaches buttonISR and prints
 *   to Serial.
 */
void setup() {
  Serial.begin(115200);
  while (!Serial);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonISR, FALLING);
  Serial.println("Button test: press the button.");
  Serial.println("Expect 'pin LOW (pressed)', then 'pin HIGH (released)', and the interrupt count to go up.");
}

/*
 * Prints the pin level whenever it changes, and the interrupt count whenever it goes up.
 * Inputs: none (reads the button pin and isrCount).
 * Outputs: none.
 * Side effects: prints to Serial.
 */
void loop() {
  static int lastLevel = -1;
  static unsigned long lastCount = 0;

  int level = digitalRead(BUTTON_PIN);
  if (level != lastLevel) {
    Serial.println(level == LOW ? "pin LOW (pressed)" : "pin HIGH (released)");
    lastLevel = level;
  }

  noInterrupts();
  unsigned long count = isrCount;
  interrupts();
  if (count != lastCount) {
    Serial.print("interrupt count: ");
    Serial.println(count);
    lastCount = count;
  }
}
