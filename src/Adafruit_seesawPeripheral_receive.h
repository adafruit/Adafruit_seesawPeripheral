/**
 * @brief Read a 16-bit command value, most significant byte first.
 * @param data Pointer to two bytes in the command buffer.
 * @return Decoded value.
 */
__attribute__((always_inline)) inline uint16_t
Adafruit_seesawPeripheral_read16(const volatile uint8_t *data) {
  return ((uint16_t)data[0] << 8) | data[1];
}

/**
 * @brief Read a 32-bit command value, most significant byte first.
 * @param data Pointer to four bytes in the command buffer.
 * @return Decoded value.
 */
__attribute__((always_inline)) inline uint32_t
Adafruit_seesawPeripheral_read32(const volatile uint8_t *data) {
  uint32_t value = data[0];
  value = (value << 8) | data[1];
  value = (value << 8) | data[2];
  return (value << 8) | data[3];
}

/**
 * @brief Decode a command already loaded by a transport.
 * @param packet Command buffer, including module and register.
 * @param howMany Number of received bytes.
 */
void Adafruit_seesawPeripheral_processCommand(const volatile uint8_t *packet,
                                              int howMany) {
  if (howMany < 2) {
    return;
  }
  uint8_t base_cmd = packet[0];
  uint8_t module_cmd = packet[1];

#if CONFIG_SPI
  if (base_cmd == SeesawSTM32::spiBase) {
    SeesawSTM32::spiProcess(module_cmd, &packet[2], howMany - 2);
    uint32_t savedMask = __get_PRIMASK();
    noInterrupts();
    if (SeesawSTM32::spiPending) {
      SeesawSTM32::spiPending--;
    }
    __set_PRIMASK(savedMask);
    return;
  }
#endif

  if (base_cmd == SEESAW_STATUS_BASE) {
    if (module_cmd == SEESAW_STATUS_SWRST && howMany == 3 &&
        packet[2] == 0xFF) {
      Adafruit_seesawPeripheral_reset();
      SEESAW_DEBUGLN(F("Resetting"));
    }
#if defined(ARDUINO_ARCH_STM32) && CONFIG_ADC
    else if (module_cmd == SEESAW_STATUS_TEMP && howMany == 2) {
      SeesawSTM32::readTemperature();
    }
#endif
#if CONFIG_BOOTLOADER
    else if (module_cmd == SEESAW_STATUS_BOOTLOADER && howMany == 6 &&
             Adafruit_seesawPeripheral_read32(&packet[2]) ==
                 SEESAW_BOOTLOADER_KEY) {
      SeesawSTM32::requestBootloader();
    }
#endif
  } else if (base_cmd == SEESAW_GPIO_BASE) {
    if (module_cmd == SEESAW_GPIO_BULK && howMany == 2) {
      // Snapshot the pins before the master's following read.
      g_bufferedBulkGPIORead = Adafruit_seesawPeripheral_readBulk(VALID_GPIO);
      return;
    }
    // GPIO writes require the module/register prefix plus a 32-bit value.
    if (howMany != 6) {
      return;
    }
    uint32_t temp = Adafruit_seesawPeripheral_read32(&packet[2]);

    switch (module_cmd) {
      case SEESAW_GPIO_BULK:
        Adafruit_seesawPeripheral_gpioBulk(temp);
        break;
      case SEESAW_GPIO_DIRSET_BULK:
        Adafruit_seesawPeripheral_gpioDirection(temp, true);
        break;
      case SEESAW_GPIO_DIRCLR_BULK:
        Adafruit_seesawPeripheral_gpioDirection(temp, false);
        break;
      case SEESAW_GPIO_BULK_SET:
        Adafruit_seesawPeripheral_gpioWrite(temp, HIGH);
        break;
      case SEESAW_GPIO_BULK_CLR:
        Adafruit_seesawPeripheral_gpioWrite(temp, LOW);
        break;
      case SEESAW_GPIO_PULLENSET:
        Adafruit_seesawPeripheral_gpioPull(temp, true);
        break;
      case SEESAW_GPIO_PULLENCLR:
        Adafruit_seesawPeripheral_gpioPull(temp, false);
        break;
#if defined(ARDUINO_ARCH_STM32)
      case SEESAW_GPIO_BULK_TOGGLE:
        Adafruit_seesawPeripheral_gpioToggle(temp);
        break;
#endif
      case SEESAW_GPIO_INTENSET:
      case SEESAW_GPIO_INTENCLR: {
        // Keep one call site to limit code growth on 8 KB targets.
        bool enabled = module_cmd == SEESAW_GPIO_INTENSET;
        Adafruit_seesawPeripheral_gpioInterrupt(temp, enabled);
        break;
      }
    }
  }

#if CONFIG_ADC
  else if (base_cmd == SEESAW_ADC_BASE) {
    // ADC reads contain only the module/register prefix.
    if (howMany != 2) {
      return;
    }
    if (module_cmd >= SEESAW_ADC_CHANNEL_OFFSET) {
      uint8_t adcpin = module_cmd - SEESAW_ADC_CHANNEL_OFFSET;
      if (adcpin >= 32 || !(VALID_ADC & AVAILABLE_GPIO & (1UL << adcpin))) {
        g_bufferedADCRead = 0;
        g_adcStatus = 0x1; // error, invalid pin!
      } else {
        // its valid!
        SEESAW_DEBUG(F("ADC read "));
        SEESAW_DEBUG(adcpin);
        SEESAW_DEBUG(F(": "));
        int32_t value = Adafruit_seesawPeripheral_readADC(adcpin);
        if (value < 0) {
          g_bufferedADCRead = 0;
          g_adcStatus = 0x1; // Hardware initialization or conversion failed.
          return;
        }
        g_bufferedADCRead = value;
        SEESAW_DEBUGLN(g_bufferedADCRead);
        g_adcStatus = 0x0;
      }
    }
  }
#endif

#if CONFIG_DAC
  else if (base_cmd == SEESAW_DAC_BASE && module_cmd == SEESAW_DAC_WRITE) {
    using namespace SeesawSTM32;
    dacStatus = 1;
    if (howMany != 5) {
      return;
    }
    uint8_t pin = packet[2];
    uint16_t value = Adafruit_seesawPeripheral_read16(&packet[3]);
    if ((pin != dacPin1 && pin != dacPin2) ||
        !(AVAILABLE_GPIO & (1UL << pin)) || value > 4095) {
      return;
    }
    writeDAC(pin, value);
    dacStatus = 0;
  }
#endif
#if (CONFIG_PWM | CONFIG_PWM_16BIT)
  else if (base_cmd == SEESAW_TIMER_BASE) {
    // Status reads and unknown registers do not contain a PWM payload.
    if (module_cmd != SEESAW_TIMER_PWM && module_cmd != SEESAW_TIMER_FREQ) {
      return;
    }
    // PWM writes contain the prefix, pin, and a 16-bit value.
    if (howMany != 5) {
      g_pwmStatus = 0x1;
      return;
    }
    uint8_t pin = packet[2];
    uint16_t value = Adafruit_seesawPeripheral_read16(&packet[3]);
    if (pin >= 32 || !(VALID_PWM & AVAILABLE_GPIO & (1UL << pin))) {
      g_pwmStatus = 0x1; // error, invalid pin!
#if CONFIG_FHT && defined(ARDUINO_ARCH_STM32)
    } else if (!SeesawSTM32::spectrumAllowsPWM(pin)) {
      g_pwmStatus = 0x1; // TIM3 is the spectrum sample clock.
#endif
    } else if (module_cmd == SEESAW_TIMER_PWM) {
      // its valid!
      SEESAW_DEBUG(F("PWM "));
      SEESAW_DEBUG(pin);
      SEESAW_DEBUG(F(": "));
      SEESAW_DEBUGLN(value);

      Adafruit_seesawPeripheral_setPWM(pin, value);
      g_pwmStatus = 0x0;
    } else if (module_cmd == SEESAW_TIMER_FREQ) {
#if defined(ARDUINO_ARCH_STM32) || (CONFIG_PWM_16BIT && !CONFIG_PWM)
      // The 16-bit timer period calculation divides by the frequency.
      if (value == 0) {
        g_pwmStatus = 0x1;
        return;
      }
#endif
      SEESAW_DEBUG(F("Freq "));
      SEESAW_DEBUG(pin);
      SEESAW_DEBUG(F(": "));
      SEESAW_DEBUGLN(value);
      Adafruit_seesawPeripheral_setPWMFrequency(pin, value);
      g_pwmStatus = 0x0;
    }
  }
#endif

#if CONFIG_NEOPIXEL
  else if (base_cmd == SEESAW_NEOPIXEL_BASE) {
    if (module_cmd == SEESAW_NEOPIXEL_SPEED) {
      // we only support 800khz anyways
    } else if (module_cmd == SEESAW_NEOPIXEL_BUF_LENGTH && howMany == 4) {
      uint16_t value = Adafruit_seesawPeripheral_read16(&packet[2]);
      // dont let it be larger than the internal buffer, of course
      g_neopixel_bufsize = min((uint16_t)CONFIG_NEOPIXEL_BUF_MAX, value);
      SEESAW_DEBUG(F("Neolen "));
      SEESAW_DEBUGLN(g_neopixel_bufsize);
    }
    if (module_cmd == SEESAW_NEOPIXEL_PIN && howMany == 3) {
      uint8_t pin = packet[2];
      if (pin >= 32 || !(AVAILABLE_GPIO & (1UL << pin))) {
        return;
      }
      g_neopixel_pin = pin;
      SEESAW_DEBUG(F("Neopin "));
      SEESAW_DEBUGLN(g_neopixel_pin);
    }
    if (module_cmd == SEESAW_NEOPIXEL_BUF && howMany >= 4) {
      uint16_t offset = Adafruit_seesawPeripheral_read16(&packet[2]);
      volatile uint8_t *buffer = Adafruit_seesawPeripheral_pixelBuffer();
      if (!buffer) {
        return;
      }

      for (uint8_t i = 0; i < howMany - 4; i++) {
        // Widen before adding: a large offset must not wrap into the buffer.
        // Keep accepting the portion of a write that fits the allocated buffer.
        if ((uint32_t)offset + i < CONFIG_NEOPIXEL_BUF_MAX) {
          buffer[offset + i] = packet[4 + i];
        }
      }
    }
    if (module_cmd == SEESAW_NEOPIXEL_SHOW && howMany == 2) {
      Adafruit_seesawPeripheral_showPixels();
    }
  }
#endif

#if CONFIG_ENCODER
  else if (base_cmd == SEESAW_ENCODER_BASE) {
    uint8_t encoder_num = module_cmd & 0x0F;
    uint8_t command = module_cmd & 0xF0;
    if (encoder_num >= CONFIG_NUM_ENCODERS) {
      return;
    }

    if (command == SEESAW_ENCODER_INTENSET && howMany == 3) {
      Adafruit_seesawPeripheral_setEncoderInterrupt(encoder_num, true);
    } else if (command == SEESAW_ENCODER_INTENCLR && howMany == 3) {
      Adafruit_seesawPeripheral_setEncoderInterrupt(encoder_num, false);
    } else if (command == SEESAW_ENCODER_POSITION && howMany == 6) {
      uint32_t value = Adafruit_seesawPeripheral_read32(&packet[2]);
      g_enc_value[encoder_num] = value;
    }
  }
#endif

#if CONFIG_EEPROM
  else if (base_cmd == SEESAW_EEPROM_BASE && howMany > 2) {
#if defined(ARDUINO_ARCH_STM32)
    // Stage the complete command so flash is erased at most once per packet.
    Adafruit_seesawPeripheral_beginEEPROMWrite();
#endif
    // special case for 1 byte at -1 (i2c addr)
    if ((module_cmd == 0xFF) && (howMany == 3)) {
      Adafruit_seesawPeripheral_writeEEPROM(EEPROM_I2C_ADDR, packet[2]);
    } else {
      // write the data
      for (uint8_t i = 0; i < howMany - 2; i++) {
        if ((module_cmd + i) < Adafruit_seesawPeripheral_eepromLength()) {
          Adafruit_seesawPeripheral_writeEEPROM(module_cmd + i, packet[2 + i]);
          SEESAW_DEBUG(F("EEP $"));
          SEESAW_DEBUG(module_cmd + i, HEX);
          SEESAW_DEBUG(F(" <- 0x"));
          SEESAW_DEBUGLN(packet[2 + i], HEX);
        }
      }
    }
#if defined(ARDUINO_ARCH_STM32)
    if (!Adafruit_seesawPeripheral_commitEEPROMWrite()) {
      SEESAW_DEBUGLN(F("EEPROM flash write failed"));
    }
#endif
  }
#endif

#if CONFIG_UART
  else if (base_cmd == SEESAW_SERCOM0_BASE) {
    if (module_cmd == SEESAW_SERCOM_STATUS) {
      Adafruit_seesawPeripheral_updateUARTStatus();
    } else if ((module_cmd == SEESAW_SERCOM_INTEN) && (howMany == 3)) {
      // writing 0 to this register has no effect
      if (packet[2] & 0x01) {
        g_uart_inten = 1;
      }
    } else if ((module_cmd == SEESAW_SERCOM_INTENCLR) && (howMany == 3)) {
      // writing 0 to this register has no effect
      if (packet[2] & 0x01) {
        g_uart_inten = 0;
      }
    } else if ((module_cmd == SEESAW_SERCOM_BAUD) && (howMany == 6)) {
      uint32_t newBaud = Adafruit_seesawPeripheral_read32(&packet[2]);
      Adafruit_seesawPeripheral_setUARTBaud(newBaud);
    } else if (module_cmd == SEESAW_SERCOM_DATA) {
      Adafruit_seesawPeripheral_queueUARTData(&packet[2], howMany - 2);
    }
  }
#endif

#if CONFIG_FHT && (defined(MEGATINYCORE) || defined(ARDUINO_ARCH_STM32))
  else if (base_cmd == SEESAW_SPECTRUM_BASE) {
    if ((module_cmd == SEESAW_SPECTRUM_RATE) && (howMany == 3)) {
      Adafruit_seesawPeripheral_setSpectrumRate(packet[2]);
    } else if ((module_cmd == SEESAW_SPECTRUM_CHANNEL) && (howMany == 3)) {
      Adafruit_seesawPeripheral_setSpectrumChannel(packet[2]);
    }
  }
#endif
}
