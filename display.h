#include <stdbool.h>

extern volatile int selectedMainMenu;
extern volatile int menuState;

extern volatile int decimal_place;
extern volatile int decimalPlaceArr[3];
extern volatile bool loadState;

void initDisplay();
void refreshDisplay(float volts_reading, int amps_reading);
