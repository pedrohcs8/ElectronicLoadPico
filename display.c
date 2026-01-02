#include "pico/stdlib.h"
#include <stdio.h>
#include "pico/time.h"

#include "drivers/i2c_lcd_lib.h"

static struct repeating_timer displayTimer;

volatile bool updateDisplay = false;

// Main Menu Vars
volatile int menuState = 0;
volatile int selectedMainMenu = 0;

// Normal Menu Vars
volatile int decimal_place = 0;
volatile int decimalPlaceArr[3] = {0, 0, 0};
volatile bool loadState = false;

void refreshDisplayCallback(float voltage_reading, int current_reading) {
  clear_display();

  writeHex(right_pointer);
  writeHex(display_no_char);

  writeInt(decimalPlaceArr[0]);
  writeInt(decimalPlaceArr[1]);
  writeInt(decimalPlaceArr[2]);
  writeInt(0);

  writeText("mA", 2);

  writeHex(display_no_char);

  if (loadState) {
    writeText("START", 5);
  } else {
    writeText("STOP", 4);
  }

  moveCursorLine(2);
  display4Int((int)current_reading);
  writeText("AMPS", 4);

  writeHex(display_no_char);

  char display_volts[6];
  snprintf(display_volts, 6, "%f", voltage_reading);

  if (voltage_reading > 10) {
    writeInt(display_volts[0] - '0');
    writeInt(display_volts[1] - '0');
    writeText(".", 1);
    writeInt(display_volts[3] - '0');
    writeInt(display_volts[4] - '0');
  } else {
    writeInt(display_volts[0] - '0');
    writeText(".", 1);
    writeInt(display_volts[2] - '0');
    writeInt(display_volts[3] - '0');
  }

  writeText("V", 1);

  moveCursor(decimal_place + 2);
}

/* void bttTesterRefresh() { */
/*   clear_display(); */
/*   writeHex(right_pointer); */
/*   writeHex(display_no_char); */
/*  */
/*   writeInt(0); */
/*   writeText("AMPS", 4); */
/*  */
/*   writeHex(display_no_char); */
/*  */
/*   datetime_t elapsedTime; */
/*   rtc_get_datetime(&elapsedTime); */
/*  */
/*   int minutes = elapsedTime.min; */
/*  */
/*   display2Int(minutes); */
/*   writeText("MIN", 3); */
/*  */
/*   moveCursorLine(2); */
/*  */
/*   int mah = amps_reading * minutes / 60; */
/*  */
/*   display4Int(mah); */
/*   writeText("MAH", 3); */
/*  */
/*   writeHex(display_no_char); */
/*  */
/*   char display_volts[4]; */
/*   snprintf(display_volts, 4, "%f", volts_reading / 0.81); */
/*  */
/*   if (volts_reading > 10) { */
/*     writeInt(display_volts[0] - '0'); */
/*     writeInt(display_volts[1] - '0'); */
/*     writeText(".", 1); */
/*     writeInt(display_volts[3] - '0'); */
/*   } else { */
/*     writeInt(display_volts[0] - '0'); */
/*     writeText(".", 1); */
/*     writeInt(display_volts[2] - '0'); */
/*   } */
/*  */
/*   writeText("V", 1); */
/* } */

void mainMenuRefresh() {
  clear_display();

  if (selectedMainMenu == 0) {
    writeHex(right_pointer);
  }

  writeText(" Normal", 7);
  moveCursorLine(2);

  if (selectedMainMenu == 1) {
    writeHex(right_pointer);
  }

  writeText(" Battery", 8);
}

void refreshDisplay(float volts_reading, int amps_reading) {
  if (!updateDisplay) {
    return;
  }

  if (menuState == 0) {
    mainMenuRefresh();
  }

  if (menuState == 1) {
    refreshDisplayCallback(volts_reading, amps_reading);
  }

  updateDisplay = false;
}

bool setUpdateDisplay(__unused repeating_timer_t *t) {
  updateDisplay = true;
  return true;
}

void initDisplay() {
  initLCD(0x27, 0, 1);
  add_repeating_timer_ms(350, setUpdateDisplay, NULL, &displayTimer);
}
