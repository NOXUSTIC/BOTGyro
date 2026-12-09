/*
 * BOTGyroCore.cpp  -  shared implementation for BOTGyro (I2C) and BOTGyroSPI.
 * See BOTGyroCore.h for the public interface and usage notes.
 */

#include "BOTGyroCore.h"
#include <math.h>

namespace {
  // ---- IMU register map ----
  const uint8_t REG_WHO_AM_I  = 0x0F;   // -> 0x6B
  const uint8_t REG_CTRL1_XL  = 0x10;   // accelerometer: ODR | FS
  const uint8_t REG_CTRL2_G   = 0x11;   // gyroscope:     ODR | FS
  const uint8_t REG_CTRL3_C   = 0x12;   // BDU / IF_INC / SW_RESET
  const uint8_t REG_STATUS    = 0x1E;   // XLDA(b0) GDA(b1) TDA(b2)
  const uint8_t REG_OUT_TEMP  = 0x20;   // temp(2) + gyro(6) + accel(6) = 14 bytes
  const uint8_t WHOAMI_VALUE  = 0x6B;

  const float RAD2DEG = 57.29577951f;
  const float DEG2RAD = 0.01745329252f;

  uint8_t odrToBits(float hz) {
    if (hz >= 6660) return 0x0A;
    if (hz >= 3330) return 0x09;
    if (hz >= 1660) return 0x08;
    if (hz >= 833)  return 0x07;
    if (hz >= 416)  return 0x06;
    if (hz >= 208)  return 0x05;
    if (hz >= 104)  return 0x04;
    if (hz >= 52)   return 0x03;
    if (hz >= 26)   return 0x02;
    if (hz >= 12)   return 0x01;
    return 0x04;                         // default 104 Hz
  }

  inline int16_t le16(const uint8_t* p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
  inline float   clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}


// ===========================================================================
//  BOTGyroKalman
// ===========================================================================
void BOTGyroKalman::configure(float r, float qMin, float qMax,
                              float deadzone, float ramp) {
  _r = r; _qMin = qMin; _qMax = qMax; _deadzone = deadzone; _ramp = ramp;
}

void BOTGyroKalman::reset(float value) {
  _x = value;
  _p = 1.0f;
}

float BOTGyroKalman::update(float z) {
  const float innovation = z - _x;
  const float magnitude  = fabs(innovation);

  float frac = 0.0f;                              // 0 = still, 1 = full motion
  if (magnitude > _deadzone) {
    frac = (magnitude - _deadzone) / _ramp;
    if (frac > 1.0f) frac = 1.0f;
  }
  const float q = _qMin + (_qMax - _qMin) * frac; // adaptive process noise

  _p += q;                                        // predict
  _k  = _p / (_p + _r);                           // gain
  _x += _k * innovation;                          // correct
  _p  = (1.0f - _k) * _p;                         // covariance update
  return _x;
}


// ===========================================================================
//  Sensor bring-up
// ===========================================================================
uint8_t BOTGyroCore::readReg(uint8_t reg) {
  uint8_t v = 0;
  if (!readRegs(reg, &v, 1)) return 0;
  return v;
}

bool BOTGyroCore::startup() {
  if (!reinitSensor()) return false;
  enterState(State::Running);     // stream immediately; calibration is optional
  return true;
}

bool BOTGyroCore::reinitSensor() {
  if (readReg(REG_WHO_AM_I) != WHOAMI_VALUE) return false;
  return configureSensor();
}

bool BOTGyroCore::configureSensor() {
  writeReg(REG_CTRL3_C, 0x01);          // SW_RESET
  delay(20);
  writeReg(REG_CTRL3_C, 0x44);          // BDU(b6) + IF_INC(b2)
  afterReset();                         // e.g. SPI: disable the I2C block

  // gyro full scale -> CTRL2_G bits [3:1], plus sensitivity (mdps/LSB)
  uint8_t gFs;
  switch (_fs) {
    case 125:  gFs = 0x02; _gyroSens = 4.375f; break;   // FS_125 bit
    case 250:  gFs = 0x00; _gyroSens = 8.75f;  break;
    case 1000: gFs = 0x08; _gyroSens = 35.0f;  break;
    case 2000: gFs = 0x0C; _gyroSens = 70.0f;  break;
    case 500:
    default:   gFs = 0x04; _gyroSens = 17.50f; break;
  }
  const uint8_t odr = odrToBits(_odr);
  if (!writeReg(REG_CTRL2_G, (uint8_t)((odr << 4) | gFs))) return false;

  // accel full scale -> CTRL1_XL bits [3:2], plus sensitivity (mg/LSB)
  uint8_t aFs;
  switch (_accelFs) {
    case 4:  aFs = 0x08; _accelSens = 0.122f; break;
    case 8:  aFs = 0x0C; _accelSens = 0.244f; break;
    case 16: aFs = 0x04; _accelSens = 0.488f; break;
    case 2:
    default: aFs = 0x00; _accelSens = 0.061f; break;
  }
  if (!writeReg(REG_CTRL1_XL, (uint8_t)((odr << 4) | aFs))) return false;

  delay(100);                           // let the gyro settle
  return true;
}

bool BOTGyroCore::gyroDataReady() {
  return (readReg(REG_STATUS) & 0x02) != 0;   // GDA
}

// Temperature, gyro and accel in ONE burst (14 bytes from OUT_TEMP_L).
bool BOTGyroCore::readSample(int16_t g[3], int16_t a[3], int16_t &t) {
  uint8_t b[14];
  if (!readRegs(REG_OUT_TEMP, b, 14)) return false;
  t = le16(b);
  for (uint8_t i = 0; i < 3; ++i) {
    g[i] = le16(b + 2 + 2 * i);
    a[i] = le16(b + 8 + 2 * i);
  }
  return true;
}


// ===========================================================================
//  State machine
// ===========================================================================
void BOTGyroCore::startCalibration() {
  _calAttempt = 1;
  enterState(State::Calibrating);
}

bool BOTGyroCore::calibrate(uint32_t timeoutMs) {
  startCalibration();
  const uint32_t start = millis();
  while (_state == State::Calibrating) {
    update();
    if (millis() - start > timeoutMs) {
      _calibrated = false;
      enterState(State::Running);   // give up waiting; keep streaming
      return false;
    }
  }
  return _calibrated;
}

bool BOTGyroCore::update() {
  switch (_state) {
    case State::Calibrating: serviceCalibrating(); return false;
    case State::Running:     return serviceRunning();
    case State::Fault:       serviceFault();        return false;
    case State::Idle:
    default:                 return false;
  }
}

void BOTGyroCore::enterState(State s) {
  _state = s;
  const uint32_t now = millis();

  switch (s) {
    case State::Calibrating:
      _calCount = 0;
      _calTempSum = 0.0f;
      for (uint8_t i = 0; i < 3; ++i) {
        _calSum[i] = 0; _calSumSq[i] = 0; _calPeak[i] = 0.0f;
      }
      _lastSampleMs = now;
      break;

    case State::Running:
      _kx.reset(); _ky.reset(); _kz.reset();
      _lastSampleMs = now;
      _rateCounter  = 0;
      _rateWindowMs = now;
      _sampleRateHz = 0;
      _attInit      = false;
      _still        = false;
      _stillSinceMs = now;
      _lastUs       = 0;
      break;

    case State::Fault:
      _lastFaultMs = now;
      break;

    case State::Idle:
      break;
  }
}

void BOTGyroCore::serviceCalibrating() {
  if (millis() - _lastSampleMs > _drdyTimeoutMs) {  // sensor stopped
    enterState(State::Fault);
    return;
  }
  if (!gyroDataReady()) return;

  int16_t g[3], a[3], t;
  if (!readSample(g, a, t)) {
    enterState(State::Fault);
    return;
  }
  _lastSampleMs = millis();

  const float toDps = _gyroSens * 0.001f;
  for (uint8_t i = 0; i < 3; ++i) {
    _calSum[i]   += g[i];
    _calSumSq[i] += (int64_t)g[i] * g[i];
    const float mag = fabs(g[i] * toDps);
    if (mag > _calPeak[i]) _calPeak[i] = mag;
  }
  _calTempSum += 25.0f + t / 256.0f;
  if (++_calCount < _calSamples) return;

  // ---- finalise ----
  const float n = (float)_calSamples;
  float biasOut[3], noiseOut[3], peakMax = 0.0f;
  bool ok = true;

  for (uint8_t i = 0; i < 3; ++i) {
    const double mean = (double)_calSum[i] / n;
    double var = (double)_calSumSq[i] / n - mean * mean;
    if (var < 0) var = 0;
    biasOut[i]  = (float)(mean * toDps);             // dps
    noiseOut[i] = (float)(sqrt(var) * toDps);        // dps
    if (noiseOut[i] > _calMaxNoise) ok = false;
    if (_calPeak[i] > peakMax) peakMax = _calPeak[i];
  }
  if (peakMax > _calMaxRate) ok = false;

  if (!ok) {                                       // disturbed -> retry or give up
    if (++_calAttempt > _calMaxAttempts) {
      _calibrated = false;
      enterState(State::Running);   // keep streaming uncalibrated data
    } else {
      enterState(State::Calibrating);
    }
    return;
  }

  for (uint8_t i = 0; i < 3; ++i) _b0[i] = biasOut[i];
  _refTemp = _calTempSum / n;                      // bias model is anchored here
  _temp    = _refTemp;
  _tempInit = true;
  _noise   = { noiseOut[0], noiseOut[1], noiseOut[2] };

  _kx.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.x, _kfRamp);
  _ky.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.y, _kfRamp);
  _kz.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.z, _kfRamp);

  _calibrated = true;
  enterState(State::Running);
}

bool BOTGyroCore::serviceRunning() {
  if (millis() - _lastSampleMs > _drdyTimeoutMs) {  // sensor stopped
    enterState(State::Fault);
    return false;
  }
  if (!gyroDataReady()) return false;

  int16_t g[3], a[3], t;
  if (!readSample(g, a, t)) {
    enterState(State::Fault);
    return false;
  }
  const uint32_t now = millis();
  _lastSampleMs = now;

  // measured sample rate (samples in the last ~second)
  _rateCounter++;
  if (now - _rateWindowMs >= 1000) {
    _sampleRateHz = _rateCounter;
    _rateCounter  = 0;
    _rateWindowMs = now;
  }

  const uint32_t nowUs = micros();
  float dt = _lastUs ? (nowUs - _lastUs) * 1e-6f : 0.0f;
  _lastUs = nowUs;
  if (dt < 0.0f || dt > 0.2f) dt = 0.0f;

  // temperature (256 LSB/degC, 0 = 25 degC), lightly smoothed
  const float tempNow = 25.0f + t / 256.0f;
  if (!_tempInit) { _temp = tempNow; _tempInit = true; }
  else            _temp += 0.02f * (tempNow - _temp);

  // sensor frame: gyro minus temperature-compensated bias, calibrated accel
  const float toDps = _gyroSens * 0.001f, toG = _accelSens * 0.001f;
  float w[3], ac[3];
  for (uint8_t i = 0; i < 3; ++i) {
    w[i]  = g[i] * toDps - currentBias(i);
    ac[i] = (a[i] * toG - _aOff[i]) * _aScale[i];
  }

  updateStill(w, ac, now, dt);
  if (_trackEnabled && _still && _calibrated) trackBias(w, dt);

  // device frame (mounting correction)
  if (_mountOn) {
    const float* R = _R;
    _raw   = { R[0]*w[0]  + R[1]*w[1]  + R[2]*w[2],
               R[3]*w[0]  + R[4]*w[1]  + R[5]*w[2],
               R[6]*w[0]  + R[7]*w[1]  + R[8]*w[2] };
    _accel = { R[0]*ac[0] + R[1]*ac[1] + R[2]*ac[2],
               R[3]*ac[0] + R[4]*ac[1] + R[5]*ac[2],
               R[6]*ac[0] + R[7]*ac[1] + R[8]*ac[2] };
  } else {
    _raw   = { w[0],  w[1],  w[2]  };
    _accel = { ac[0], ac[1], ac[2] };
  }

  if (_filterEnabled) {
    _filt = { _kx.update(_raw.x),
              _ky.update(_raw.y),
              _kz.update(_raw.z) };
  } else {
    _filt = _raw;
  }

  if (_attitudeEnabled) updateAttitude();

  return true;
}

void BOTGyroCore::serviceFault() {
  if (millis() - _lastFaultMs < _faultRetryMs) return;
  _lastFaultMs = millis();

  if (reinitSensor()) {
    enterState(State::Running);     // resume streaming; calibration is kept
  }
}

const char* BOTGyroCore::stateString() const {
  switch (_state) {
    case State::Idle:        return "IDLE";
    case State::Calibrating: return "CALIBRATING";
    case State::Running:     return "RUNNING";
    case State::Fault:       return "FAULT";
  }
  return "?";
}


// ===========================================================================
//  Attitude (complementary filter)
// ===========================================================================
void BOTGyroCore::updateAttitude() {
  const float ax = _accel.x, ay = _accel.y, az = _accel.z;
  const float accPitch = atan2(ay, az) * RAD2DEG;                       // about X
  const float accRoll  = atan2(-ax, sqrt(ay * ay + az * az)) * RAD2DEG; // about Y

  if (!_attInit) {                       // seed from gravity so we don't start at 0
    _pitch     = accPitch;
    _roll      = accRoll;
    _attLastUs = micros();
    _attInit   = true;
    return;
  }

  const uint32_t now = micros();
  float dt = (now - _attLastUs) * 1e-6f;
  _attLastUs = now;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.0f;   // guard against timing glitches

  _pitch = _attAlpha * (_pitch + _raw.x * dt) + (1.0f - _attAlpha) * accPitch;
  _roll  = _attAlpha * (_roll  + _raw.y * dt) + (1.0f - _attAlpha) * accRoll;
}


// ===========================================================================
//  Stillness + bias tracking (with temperature compensation)
// ===========================================================================
// "Still" = smoothed rate below _stillDps on every axis, and the accelerometer
// steady at ~1 g, for at least _stillMs. The rate is smoothed (~0.5 s) so the
// threshold can sit far below single-sample noise and reject slow rotations.
void BOTGyroCore::updateStill(const float w[3], const float a[3], uint32_t nowMs, float dt) {
  float k = dt / 0.5f;
  if (k > 1.0f || k <= 0.0f) k = (k > 1.0f) ? 1.0f : 0.01f;
  float wMax = 0.0f, aDev = 0.0f, aNorm2 = 0.0f;
  for (uint8_t i = 0; i < 3; ++i) {
    _wLp[i] += k * (w[i] - _wLp[i]);
    if (fabs(_wLp[i]) > wMax) wMax = fabs(_wLp[i]);
    _accLp[i] += 0.05f * (a[i] - _accLp[i]);
    const float d = fabs(a[i] - _accLp[i]);
    if (d > aDev) aDev = d;
    aNorm2 += a[i] * a[i];
  }
  const bool calm = wMax < _stillDps && aDev < 0.03f && fabs(sqrt(aNorm2) - 1.0f) < 0.1f;
  if (!calm) {
    _stillSinceMs = nowMs;
    _still = false;
  } else {
    _still = (nowMs - _stillSinceMs) >= _stillMs;
  }
}

// Model: bias(T) = b0 + tc * (T - refTemp).
//  - Offset: b0 follows the residual with time constant _trackTau.
//  - Slope:  exponentially weighted regression of measured bias against
//            temperature over ~10 min of still time; used once the still
//            samples span enough temperature (variance > 1 degC^2).
void BOTGyroCore::trackBias(const float w[3], float dt) {
  if (dt <= 0.0f || _trackTau <= 0.0f) return;

  // regression statistics (numerically stable EW mean / covariance)
  float a = dt / 600.0f;
  if (a > 0.01f) a = 0.01f;
  if (!_statInit) {
    _mT = _temp; _cTT = 0.0f;
    // seed from the (averaged) model, not one noisy sample: the seed carries
    // ~10 min of weight, so a single-sample seed would skew the slope
    for (uint8_t i = 0; i < 3; ++i) { _mB[i] = currentBias(i); _cTB[i] = 0.0f; }
    _statInit = true;
  }
  const float dT = _temp - _mT;
  _mT  += a * dT;
  _cTT  = (1.0f - a) * (_cTT + a * dT * dT);
  for (uint8_t i = 0; i < 3; ++i) {
    const float db = (currentBias(i) + w[i]) - _mB[i];   // measured bias now
    _mB[i]  += a * db;
    _cTB[i]  = (1.0f - a) * (_cTB[i] + a * dT * db);
  }

  float mu = dt / _trackTau;
  if (mu > 0.05f) mu = 0.05f;
  for (uint8_t i = 0; i < 3; ++i) {
    _b0[i] += mu * w[i];                               // offset at the current temperature
    if (_cTT > 1.0f) {
      const float tc = clampf(_cTB[i] / _cTT, -0.05f, 0.05f);
      _b0[i] -= (tc - _tc[i]) * (_temp - _refTemp);     // keep today's prediction continuous
      _tc[i]  = tc;
    }
  }
}

void BOTGyroCore::setTempCoefficients(float kx, float ky, float kz) {
  _tc[0] = clampf(kx, -0.05f, 0.05f);
  _tc[1] = clampf(ky, -0.05f, 0.05f);
  _tc[2] = clampf(kz, -0.05f, 0.05f);
}


// ===========================================================================
//  Blocking averaging helper (pose / level capture)
// ===========================================================================
// Averages `samples` accelerometer readings in the SENSOR frame. Fails if the
// accelerometer moved more than 0.05 g on any axis or the gyro saw > 3 dps of
// rotation (relative to its average). `calibrated` applies the accel calibration.
bool BOTGyroCore::averageStill(uint16_t samples, float accOut[3], bool calibrated) {
  if (_state != State::Running || samples == 0) return false;
  const float toG = _accelSens * 0.001f, toDps = _gyroSens * 0.001f;
  float sum[3] = {0, 0, 0}, aMin[3], aMax[3], gMin[3], gMax[3];
  for (uint8_t i = 0; i < 3; ++i) { aMin[i] = gMin[i] = 1e9f; aMax[i] = gMax[i] = -1e9f; }

  const uint32_t timeoutMs = 500 + (uint32_t)(3000.0f * samples / (_odr > 1 ? _odr : 1));
  const uint32_t start = millis();
  uint16_t got = 0;
  while (got < samples) {
    if (millis() - start > timeoutMs) return false;
    if (!gyroDataReady()) continue;
    int16_t g[3], a[3], t;
    if (!readSample(g, a, t)) return false;
    _lastSampleMs = millis();
    for (uint8_t i = 0; i < 3; ++i) {
      float av = a[i] * toG;
      if (calibrated) av = (av - _aOff[i]) * _aScale[i];
      const float gv = g[i] * toDps;
      sum[i] += av;
      if (av < aMin[i]) aMin[i] = av;
      if (av > aMax[i]) aMax[i] = av;
      if (gv < gMin[i]) gMin[i] = gv;
      if (gv > gMax[i]) gMax[i] = gv;
    }
    ++got;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    if (aMax[i] - aMin[i] > 0.05f) return false;     // accel moved
    if (gMax[i] - gMin[i] > 6.0f)  return false;     // rotated (+/-3 dps)
    accOut[i] = sum[i] / samples;
  }
  return true;
}


// ===========================================================================
//  Accelerometer 6-pose calibration
// ===========================================================================
int8_t BOTGyroCore::captureAccelPose(uint16_t samples) {
  float m[3];
  if (!averageStill(samples, m, false)) return -1;

  // which face is up? one axis near +/-1 g, the other two small
  int8_t axis = -1;
  for (uint8_t i = 0; i < 3; ++i) {
    const float o1 = fabs(m[(i + 1) % 3]), o2 = fabs(m[(i + 2) % 3]);
    if (fabs(m[i]) > 0.8f && o1 < 0.3f && o2 < 0.3f) axis = i;
  }
  if (axis < 0) return -1;

  if (m[axis] > 0) { _posePos[axis] = m[axis]; _poseMask |= (uint8_t)(1 << (2 * axis)); }
  else             { _poseNeg[axis] = m[axis]; _poseMask |= (uint8_t)(1 << (2 * axis + 1)); }
  return (int8_t)_poseMask;
}

bool BOTGyroCore::solveAccelCalibration() {
  if (_poseMask != 0x3F) return false;
  float off[3], sc[3];
  for (uint8_t i = 0; i < 3; ++i) {
    const float span = _posePos[i] - _poseNeg[i];          // ideally 2 g
    if (span < 1.6f || span > 2.4f) return false;
    off[i] = 0.5f * (_posePos[i] + _poseNeg[i]);
    sc[i]  = 2.0f / span;
    if (fabs(off[i]) > 0.3f) return false;
  }
  for (uint8_t i = 0; i < 3; ++i) { _aOff[i] = off[i]; _aScale[i] = sc[i]; }
  _accelCal = true;
  return true;
}

void BOTGyroCore::resetAccelCalibration() {
  for (uint8_t i = 0; i < 3; ++i) {
    _aOff[i] = 0.0f; _aScale[i] = 1.0f; _posePos[i] = 1.0f; _poseNeg[i] = -1.0f;
  }
  _poseMask = 0;
  _accelCal = false;
}


// ===========================================================================
//  Mounting (level) calibration
// ===========================================================================
// device = Ry(roll) * Rx(pitch) * sensor. Pitch is chosen to null the Y
// component of gravity, roll to null X, leaving gravity on +Z.
bool BOTGyroCore::calibrateLevel(bool levelPitch, bool levelRoll, uint16_t samples) {
  float m[3];
  if (!averageStill(samples, m, true)) return false;
  const float gx = m[0], gy = m[1], gz = m[2];
  if (sqrt(gx * gx + gy * gy + gz * gz) < 0.5f) return false;

  const float al = levelPitch ? atan2(gy, gz) : 0.0f;
  const float gz1 = sin(al) * gy + cos(al) * gz;      // Z after the pitch step
  const float be = levelRoll ? atan2(-gx, gz1) : 0.0f;
  setMount(al * RAD2DEG, be * RAD2DEG);
  return true;
}

void BOTGyroCore::setMount(float pitchDeg, float rollDeg) {
  _mountPitch = pitchDeg;
  _mountRoll  = rollDeg;
  rebuildMount();
  _attInit = false;                                   // re-seed pitch/roll
}

void BOTGyroCore::rebuildMount() {
  const float a = _mountPitch * DEG2RAD, b = _mountRoll * DEG2RAD;
  const float ca = cos(a), sa = sin(a), cb = cos(b), sb = sin(b);
  // R = Ry(b) * Rx(a)
  _R[0] = cb;   _R[1] = sb * sa;  _R[2] = sb * ca;
  _R[3] = 0.0f; _R[4] = ca;       _R[5] = -sa;
  _R[6] = -sb;  _R[7] = cb * sa;  _R[8] = cb * ca;
  _mountOn = (_mountPitch != 0.0f || _mountRoll != 0.0f);
}


// ===========================================================================
//  Save / restore
// ===========================================================================
BOTGyroCalibration BOTGyroCore::getCalibration() const {
  BOTGyroCalibration c;
  c.flags = 0;
  if (_calibrated) c.flags |= BOTGyroCalibration::HAS_GYRO;
  if (_accelCal)   c.flags |= BOTGyroCalibration::HAS_ACCEL;
  if (_mountOn)    c.flags |= BOTGyroCalibration::HAS_MOUNT;
  for (uint8_t i = 0; i < 3; ++i) {
    c.gyroBias[i]      = _b0[i];
    c.gyroTempCoeff[i] = _tc[i];
    c.accelOffset[i]   = _aOff[i];
    c.accelScale[i]    = _aScale[i];
  }
  c.gyroNoise[0] = _noise.x; c.gyroNoise[1] = _noise.y; c.gyroNoise[2] = _noise.z;
  c.refTemp    = _refTemp;
  c.mountPitch = _mountPitch;
  c.mountRoll  = _mountRoll;
  return c;
}

bool BOTGyroCore::setCalibration(const BOTGyroCalibration &c) {
  if (!c.isValid()) return false;
  if (c.flags & BOTGyroCalibration::HAS_GYRO) {
    for (uint8_t i = 0; i < 3; ++i) {
      _b0[i] = c.gyroBias[i];
      _tc[i] = clampf(c.gyroTempCoeff[i], -0.05f, 0.05f);
    }
    _refTemp = c.refTemp;
    _noise   = { c.gyroNoise[0], c.gyroNoise[1], c.gyroNoise[2] };
    _kx.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.x, _kfRamp);
    _ky.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.y, _kfRamp);
    _kz.configure(_kfR, _kfQMin, _kfQMax, _kfDeadzoneK * _noise.z, _kfRamp);
    _calibrated = true;
  }
  if (c.flags & BOTGyroCalibration::HAS_ACCEL) {
    for (uint8_t i = 0; i < 3; ++i) { _aOff[i] = c.accelOffset[i]; _aScale[i] = c.accelScale[i]; }
    _accelCal = true;
  }
  if (c.flags & BOTGyroCalibration::HAS_MOUNT) setMount(c.mountPitch, c.mountRoll);
  return true;
}
