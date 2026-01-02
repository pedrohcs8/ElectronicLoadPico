#include "pico/stdlib.h"
#include "stdio.h"

#include "display.h"

int ENC_A = 2;
int ENC_B = 3;
int ENC_SW = 4;
int firstBtn = 5;

void encoder_callback(uint gpio, uint32_t events) {
	uint32_t gpio_state = 0;

	gpio_state = (gpio_get_all() >> 2) & 0b0111;

	static bool ccw_fall = 0;  //bool used when falling edge is triggered
	static bool cw_fall = 0;

	uint8_t enc_value = 0;
	enc_value = (gpio_state & 0x03);

  //FW
	if (gpio == ENC_A) {
		if ((!cw_fall) && (enc_value == 0b10)) // cw_fall is set to TRUE when phase A interrupt is triggered
			cw_fall = 1;

		if ((ccw_fall) && (enc_value == 0b00)) {
			cw_fall = 0;
			ccw_fall = 0;

			if (menuState == 0) {
        selectedMainMenu++;

        if (selectedMainMenu > 1) {
         selectedMainMenu = 0;
        }
      }

      if (menuState == 1) {
        if (decimalPlaceArr[decimal_place] == 9) {
          decimalPlaceArr[decimal_place] = 0;
        } else {
          decimalPlaceArr[decimal_place]++;
        }
      }
		}
	}

  //BACK
	if (gpio == ENC_B) {
		if ((!ccw_fall) && (enc_value == 0b01)) //ccw leading edge is true
			ccw_fall = 1;

		if ((cw_fall) && (enc_value == 0b00)) //cw trigger
		{
			cw_fall = 0;
			ccw_fall = 0;

      if (menuState == 0) {
        selectedMainMenu--;

        if (selectedMainMenu < 0) {
           selectedMainMenu = 1;
        }
      }

      if (menuState == 1) {
        decimalPlaceArr[decimal_place]--;

        if (decimalPlaceArr[decimal_place] < 0) {
          decimalPlaceArr[decimal_place] = 9;
        }
      }
		}
	}

  // SW
  if (gpio == ENC_SW) {
    if (menuState == 0) {
      if (selectedMainMenu == 0) {
        menuState = 1;
      } else if (selectedMainMenu == 1) {
        menuState = 2;
      }
    }

    if (menuState == 1) {
      decimal_place++;

      if (decimal_place > 2) {
        decimal_place = 0;
      }
    }
	}

  if (gpio == firstBtn) {
    if (menuState == 1) {
      loadState = !loadState;
    }
  }
}

void initEncoder() {
  gpio_init(ENC_A);
  gpio_init(ENC_B);
  gpio_init(ENC_SW);

  gpio_init(firstBtn);

  gpio_set_dir(ENC_A, GPIO_IN);
  gpio_set_dir(ENC_B, GPIO_IN);
  gpio_set_dir(ENC_SW, GPIO_IN);

  gpio_set_dir(firstBtn, GPIO_IN);

  gpio_pull_up(ENC_A);
  gpio_pull_up(ENC_B);
  gpio_pull_up(ENC_SW);

  gpio_pull_up(firstBtn);

  // Encoder
  gpio_set_irq_enabled_with_callback(ENC_SW, GPIO_IRQ_EDGE_FALL, true, &encoder_callback);
    gpio_set_irq_enabled(ENC_A, GPIO_IRQ_EDGE_FALL, true);
	gpio_set_irq_enabled(ENC_B, GPIO_IRQ_EDGE_FALL, true);

  // Button
  gpio_set_irq_enabled(firstBtn, GPIO_IRQ_EDGE_FALL, true);
}
