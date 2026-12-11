// glove/wdt.ino
// Watchdog set to reset the board after about 5.6 s without a pet.
// Petted once per loop() and nowhere else, so it only bites if a loop pass hangs.
// The worst-case loop pass must stay well under the timeout: see the loop timing
// test (I-4) in the final report.

/* Configure the WDT peripheral; the first petWDT() starts it */
void enableWDT() {
  // Timeout = 16384 cycles (TOPS = 0b11) of PCLKB (24 MHz) / 8192 (CKS = 0b1000) = 5.59 s
  // RPES = 0b11 and RPSS = 0b11: 100% window, so the watchdog can be pet at any time
  R_WDT->WDTCR = (0b11 << R_WDT_WDTCR_TOPS_Pos) | (0b1000 << R_WDT_WDTCR_CKS_Pos) |
                 (0b11 << R_WDT_WDTCR_RPES_Pos) | (0b11 << R_WDT_WDTCR_RPSS_Pos);

  // Enable WDT when debugger is connected
  R_DEBUG->DBGSTOPCR_b.DBGSTOP_WDT = 0;
  R_WDT->WDTSR = 0; // clear watchdog status

  // Reset the board when the watchdog bites (instead of an interrupt)
  R_WDT->WDTRCR = (1 << R_WDT_WDTRCR_RSTIRQS_Pos);
}

/* pet the watchdog */
void petWDT() {
  R_WDT->WDTRR = 0x00;
  R_WDT->WDTRR = 0xFF;
}
