// glove/gpt.ino
// GPT timer and ICU interrupt helpers, used for the 20 ms sample timer,
// plus the two glove ISRs. ISRs only set flags; loop() does the work.

#define GPT_OFF(r_gpt) ((r_gpt)->GTCR_b.CST = 0)
#define GPT_START(r_gpt) ((r_gpt)->GTCR_b.CST = 1)

/*
 * Tells the ICU to connect the given MCU event (determined by the IELS bits) to the given CPU
 * interrupt channel and ISR.
 * Inputs: cpu_int_id (interrupt channel 0-31), IELS_bits (event number), isr (the ISR
 *   function).
 * Outputs: none.
 * Side effects: writes the ICU event link register and sets the NVIC vector, priority (14) and
 *   enable bit.
 */
//                         value 0-31               event number            ISR function
void configureMCUInterrupt(unsigned int cpu_int_id, unsigned int IELS_bits, void(* isr)()) {
  R_ICU->IELSR[cpu_int_id] = IELS_bits << R_ICU_IELSR_IELS_Pos;
  NVIC_SetVector((IRQn_Type) cpu_int_id, (uint32_t) isr); // set vector entry to our handler
  NVIC_SetPriority((IRQn_Type) cpu_int_id, 14); // Priority lower than Serial (12)
  NVIC_EnableIRQ((IRQn_Type) cpu_int_id);
}

/*
 * Configures the given GPT timer with the given clock divisor (determined by the TPCS bits).
 * Does NOT start the count yet.
 * Inputs: r_gpt (R_GPT2 or R_GPT3), TPCS_bits (3-bit divisor).
 * Outputs: none.
 * Side effects: powers on the GPT modules, stops the timer, makes it start and stop only from
 *   software, and sets its divisor.
 */
//                R_GPT2 or R_GPT3    3-bit value
void configureGPT(R_GPT0_Type* r_gpt, unsigned int TPCS_bits) {
  // Power the GPT modules first: after reset they are stopped and ignore register writes.
  // MSTPCRD bit 5 = GPT320-321 (GPT0-1), bit 6 = GPT162-167 (GPT2-7)
  R_MSTP->MSTPCRD &= ~((1UL << 5) | (1UL << 6));
  GPT_OFF(r_gpt);
  // Make sure nobody else can start the count (see 22.2.5 and 22.2.6)
  r_gpt->GTSSR = (1 << R_GPT0_GTSSR_CSTRT_Pos); // only started w/ software
  r_gpt->GTPSR = (1 << R_GPT0_GTPSR_CSTOP_Pos); // only stopped w/ software
  // TPCS is bits 26:24 of GTCR. Use the bit number from the datasheet, not the
  // header's _Pos macro (see https://github.com/arduino/ArduinoCore-renesas/issues/354)
  r_gpt->GTCR = TPCS_bits << 24;
}

/*
 * Starts the given GPT timer counting from 0 up to the given number of ticks; it interrupts on
 * every overflow until stopped.
 * Inputs: r_gpt (the timer), ticks (period in timer ticks).
 * Outputs: none.
 * Side effects: resets the count, sets the period and starts the timer.
 */
void startGPTcount(R_GPT0_Type* r_gpt, unsigned int ticks) {
  GPT_OFF(r_gpt);
  r_gpt->GTCNT = 0;
  r_gpt->GTPR = ticks;
  GPT_START(r_gpt);
}

#ifndef TESTING
/*
 * State machine output: starts sampling the flex sensors every SAMPLE_PERIOD_MS (starts GPT3,
 * whose overflow runs sampleISR).
 * Inputs: none.
 * Outputs: none.
 * Side effects: starts GPT3 counting.
 */
void enableTimerISR() {
  startGPTcount(R_GPT3, SAMPLE_TICKS);
}

/*
 * State machine output: stops sampling (stops GPT3).
 * Inputs: none.
 * Outputs: none.
 * Side effects: stops GPT3, so no more ticks arrive.
 */
void disableTimerISR() {
  GPT_OFF(R_GPT3);
}
#endif

/*
 * ISR for the GPT3 overflow, every SAMPLE_PERIOD_MS. Only sets a flag; loop() does the work.
 * Inputs: none.
 * Outputs: none.
 * Side effects: sets tickFlag, keeps GPT3 running and clears the interrupt.
 */
void sampleISR() {
  tickFlag = true;
  GPT_START(R_GPT3);
  clearIRQ(SAMPLE_INT);
}

/*
 * ISR for the button (falling edge on BUTTON_PIN). Only sets a flag; presses within DEBOUNCE_MS
 * of the last one are ignored as contact bounce.
 * Inputs: none.
 * Outputs: none.
 * Side effects: sets btnFlag and records the press time.
 */
void buttonISR() {
  static unsigned long lastPressMs = 0;
  unsigned long now = millis();
  if (now - lastPressMs >= DEBOUNCE_MS) {
    btnFlag = true;
    lastPressMs = now;
  }
}
