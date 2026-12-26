#ifndef MT6816_H
#define MT6816_H

#include <Arduino.h>
#include <SPI.h>
#include "driver/gpio.h"  // For fast CS toggling

class MT6816 {
public:
  MT6816(uint8_t csPin, SPIClass& spiBus) {
    _csPin = csPin;
    _spi = &spiBus;
  }

  void begin() {
    // Set up the CS pin using fast ESP-IDF commands
    gpio_set_direction((gpio_num_t)_csPin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)_csPin, 1);
  }

  uint16_t readRawAngle() {
    _spi->beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE3));
    gpio_set_level((gpio_num_t)_csPin, 0);

    _spi->transfer(0x83);
    uint8_t highByte = _spi->transfer(0x84);
    uint8_t lowByte = _spi->transfer(0x00);

    gpio_set_level((gpio_num_t)_csPin, 1);
    _spi->endTransaction();

    if (lowByte & 0x02) return 0xFFFF;  // no magnet
    return (highByte << 6) | (lowByte >> 2);
  }

  float readAngleDegrees() {
    uint16_t raw = readRawAngle();
    if (raw == 0xFFFF) {
      return _lastValidAngle; // No magnet or parity error
    }
    
    float angle = (raw * 360.0f) / 16384.0f;
    
    // EMI SPIKE REJECTION: At 4 kHz, a pendulum physically can't move
    // more than ~0.25 deg/tick. Any jump > 2 deg is a SPI bit-flip error.
    if (_hasLastAngle) {
      float delta = angle - _lastValidAngle;
      if (delta > 180.0f) delta -= 360.0f;
      if (delta < -180.0f) delta += 360.0f;
      
      if (fabsf(delta) > 2.0f) {
        return _lastValidAngle;  // Corrupted reading, reject it
      }
    }
    
    _lastValidAngle = angle;
    _hasLastAngle = true;
    return angle;
  }

private:
  uint8_t _csPin;
  SPIClass* _spi;
  float _lastValidAngle = 0.0f;
  bool _hasLastAngle = false;
  static const uint32_t SPI_FREQ = 8000000;  // Bumped to 8 MHz!
};

#endif