// Adafruit STM32G071GBU6 seesaw breakout with all supported bridge features.
// Select STM32duino's generic STM32G071GBUx target (not the UxN pinout).
#define PRODUCT_CODE 6589
#define CONFIG_I2C_PERIPH_ADDR 0x49
#define CONFIG_ADC 1
#define CONFIG_DAC 1 // True 12-bit analog outputs on PA4 and PA5.
#define CONFIG_PWM 1
#define CONFIG_NEOPIXEL 1
#define CONFIG_ENCODER 1
#define CONFIG_NUM_ENCODERS 1
#define CONFIG_ENCODER0_A_PIN 2 // PA2
#define CONFIG_ENCODER0_B_PIN 3 // PA3
#define CONFIG_INTERRUPT_PIN 30 // PC14, active-low open-drain output.
#define CONFIG_ADDR_0_PIN 24    // PB8 / AD0: ground for address +1.
#define CONFIG_ADDR_1_PIN 22    // PC6 / AD1: ground for address +2.
#define CONFIG_UART 1 // PA0/TX and PA1/RX, USART4, 3.3 V logic.
#define CONFIG_UART_BUF_MAX 32
#define CONFIG_SPI 1
#define CONFIG_SPI_CS_PIN 4 // PA4, active-low CS, 3.3 V logic.
#define CONFIG_SPI_SCK_PIN 5 // PA5
#define CONFIG_SPI_MISO_PIN 6 // PA6
#define CONFIG_SPI_MOSI_PIN 7 // PA7
#define CONFIG_EEPROM 1

// Reserve the final 2 KiB flash page: application maximum 129024 bytes.
// EEPROM byte 255 holds the persistent I2C address; erased bytes are 0xFF.
// C031/C051 header numbering: PC15 LED is D31. Open AD0/AD1 for 0x49.
// I2C is PB7/SDA and PB6/SCL. ADC inputs are D0..7 and D16/17.
// PA12, PC14 and PC15 have no PWM. Shared groups: D0/5/15, D6/20, D7/21.
// UART pins are reserved at startup; SPI pins are reserved when configured.
#include "Adafruit_seesawPeripheral.h"

void setup() {
  if (!Adafruit_seesawPeripheral_begin()) {
    while (true) {
      delay(10);
    }
  }
}

void loop() { Adafruit_seesawPeripheral_run(); }
