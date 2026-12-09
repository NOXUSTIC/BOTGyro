/*
 * BOTGyroSPI.cpp  -  4-wire SPI transport (mode 3).
 * All sensor logic lives in BOTGyroCore.cpp; this file only moves bytes.
 */

#include "BOTGyroSPI.h"

namespace {
  const uint8_t REG_CTRL4_C  = 0x13;   // I2C_disable (bit 2)
  const uint8_t SPI_READ_BIT = 0x80;   // bit 7 = 1 -> read, 0 -> write
}

BOTGyroSPI::BOTGyroSPI(uint8_t csPin, SPIClass &spi, uint32_t spiClockHz)
  : _spi(&spi), _cs(csPin), _spiClock(spiClockHz) {}

// --- low-level SPI ----------------------------------------------------------
bool BOTGyroSPI::writeReg(uint8_t reg, uint8_t value) {
  _spi->beginTransaction(SPISettings(_spiClock, MSBFIRST, SPI_MODE3));
  digitalWrite(_cs, LOW);
  _spi->transfer(reg & (uint8_t)~SPI_READ_BIT);
  _spi->transfer(value);
  digitalWrite(_cs, HIGH);
  _spi->endTransaction();
  return true;                           // SPI has no ACK; WHO_AM_I proves presence
}

bool BOTGyroSPI::readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  _spi->beginTransaction(SPISettings(_spiClock, MSBFIRST, SPI_MODE3));
  digitalWrite(_cs, LOW);
  _spi->transfer(reg | SPI_READ_BIT);
  for (uint8_t i = 0; i < len; ++i) buf[i] = _spi->transfer(0x00);   // IF_INC auto-increments
  digitalWrite(_cs, HIGH);
  _spi->endTransaction();
  return true;
}

void BOTGyroSPI::afterReset() {
  writeReg(REG_CTRL4_C, 0x04);          // I2C_disable (b2) - SPI only (reset clears it)
}

// --- bring-up ---------------------------------------------------------------
bool BOTGyroSPI::begin() {
#if defined(ARDUINO_ARCH_ESP32)
  if (_customPins) _spi->begin(_sck, _miso, _mosi, -1);   // CS is driven manually
  else             _spi->begin();
#else
  _spi->begin();
#endif
  pinMode(_cs, OUTPUT);
  digitalWrite(_cs, HIGH);               // deselect
  delay(10);                             // power-up / boot time
  return startup();
}

#if defined(ARDUINO_ARCH_ESP32)
bool BOTGyroSPI::begin(int8_t sck, int8_t miso, int8_t mosi) {
  _customPins = true;
  _sck = sck; _miso = miso; _mosi = mosi;
  return begin();
}
#endif
