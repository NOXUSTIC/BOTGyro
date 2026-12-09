/*
 * BOTGyro.cpp  -  I2C transport.
 * All sensor logic lives in BOTGyroCore.cpp; this file only moves bytes.
 */

#include "BOTGyro.h"

BOTGyro::BOTGyro(TwoWire &wire, uint8_t i2cAddress)
  : _wire(&wire), _address(i2cAddress) {}

bool BOTGyro::begin() {
  _wire->begin();
  _wire->setClock(_i2cClock);
  return startup();
}

bool BOTGyro::writeReg(uint8_t reg, uint8_t value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  return _wire->endTransmission() == 0;
}

bool BOTGyro::readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  if (_wire->endTransmission(false) != 0) return false;  // repeated start
  if (_wire->requestFrom((int)_address, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = _wire->read();
  return true;                                           // IF_INC auto-increments
}
