// glove/gpt.ino
// GPT timer and ICU interrupt helpers, used for the 20 ms sample timer,
// plus the two glove ISRs. ISRs only set flags; loop() does the work.

#define GPT_OFF(r_gpt) ((r_gpt)->GTCR_b.CST = 0)
#define GPT_START(r_gpt) ((r_gpt)->GTCR_b.CST = 1)

/*
 * Tells ICU to connect given MCU event (determined by IELS bits) to given CPU interrupt channel
 * and provided ISR
 */
//                         value 0-31               event number            ISR function
void configureMCUInterrupt(unsigned int cpu_int_id, unsigned int IELS_bits, void(* isr)()) {
  R_ICU->IELSR[cpu_int_id] = IELS_bits << R_ICU_IELSR_IELS_Pos;
  NVIC_SetVector((IRQn_Type) cpu_int_id, (uint32_t) isr); // set vector entry to our handler
  NVIC_SetPriority((IRQn_Type) cpu_int_id, 14); // Priority lower than Serial (12)
  NVIC_EnableIRQ((IRQn_Type) cpu_int_id);
}

/*
 * Configures given GPT peripheral with given divisor (determined by TPCS bits)
 * Does NOT start the GPT count yet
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
 * Starts given GPT peripheral counting up to given number of ticks, from 0;
 * it interrupts on every overflow until stopped
 */
void startGPTcount(R_GPT0_Type* r_gpt, unsigned int ticks) {
  GPT_OFF(r_gpt);
  r_gpt->GTCNT = 0;
  r_gpt->GTPR = ticks;
  GPT_START(r_gpt);
}

/* Output: start sampling the flex sensors every SAMPLE_PERIOD_MS */
#ifndef TESTING
void enableTimerISR() {
  startGPTcount(R_GPT3, SAMPLE_TICKS);
}

/* Output: stop sampling */
void disableTimerISR() {
  GPT_OFF(R_GPT3);
}
#endif

/* ISR for GPT3 overflow: fires every SAMPLE_PERIOD_MS */
void sampleISR() {
  tickFlag = true;
  GPT_START(R_GPT3);
  clearIRQ(SAMPLE_INT);
}

/* ISR for the button (falling edge on BUTTON_PIN), with debounce */
void buttonISR() {
  static unsigned long lastPressMs = 0;
  unsigned long now = millis();
  if (now - lastPressMs >= DEBOUNCE_MS) {
    btnFlag = true;
    lastPressMs = now;
  }
}
