#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/rtc.h"
#include "hardware/clocks.h"

// Include drivers
#include "display.h"
#include "encoder.h"
#include "drivers/ads1015_lib.h"
#include "drivers/mcp4725_lib.h"

volatile bool bttMenuMode = 0;

int amps_reading = 0;
float volts_reading = 0;
float divider_ratio = 1000.0f / (22000 + 1000);

int dac_set = 0;
int current_set = 0;

int error, totalError, changeError, lastError;

// RTC
datetime_t setTime = {
  .year = 2008,
    .month = 10,
    .day = 13,
    .dotw = 1,
    .hour = 00,
    .min = 00,
    .sec = 00,
};

long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int main() {
  stdio_init_all();

  // gpio_set_function(0, GPIO_FUNC_PWM);
  //
  // float pwm_divider = (float)(clock_get_hz(clk_sys)) / (25000 * 255);     // Calculate the desired PWM divisor
  // pwm_config config = pwm_get_default_config();
  // pwm_config_set_clkdiv(&config, pwm_divider);
  // pwm_config_set_wrap(&config, 255 - 1);      // Set the PWM to wrap at 254. This allows a PWM value of 255 to equal 100% duty cycle
  //
  // pwm_init(0, &config, false);
  // pwm_set_enabled(0, true);

  initEncoder();
  initDisplay();
  initADS(0x48, 0, 1);
  initMCP(0x60, 0, 1);

  rtc_init();
  rtc_set_datetime(&setTime);

  while (true) {
    if (current_set > 2500) {
      setCompareMode(comparate0_1, gain05v);
    } else {
      setCompareMode(comparate0_1, gain0256v);
    }

    while(!conversionReady());
    amps_reading = (computeVolts(readConversionReg()) / 0.102) * 1000;

    setCompareMode(comparate2_GND, gain6v);
    while(!conversionReady());
    volts_reading = (computeVolts(readConversionReg()) / divider_ratio);

    current_set = (decimalPlaceArr[0] * 1000) + (decimalPlaceArr[1] * 100) + (decimalPlaceArr[2] * 10);

    if (loadState) {
      changeError = error - lastError;
      error = current_set - amps_reading;
      totalError += error;

      int pid_return = (0.05 * error) + (0.04 * totalError) + (0.05 * changeError);

      if (pid_return < 0) {
        pid_return = 0;
      }

      writeDec(pid_return);
    } else {
      changeError = 0;
      error = 0;
      totalError = 0;

      writeDec(0);
    }

    refreshDisplay(volts_reading, amps_reading);
  };
}
