/*
 * BOTGyro - CalibrateAndSave
 *
 * Full calibration in one go, saved to memory (EEPROM on AVR, flash on ESP32)
 * and restored automatically on every start - no need to hold still again.
 *
 * Open the Serial Monitor at 115200 baud (line ending: Newline) and send:
 *   g   gyro bias calibration           (keep the board still)
 *   a   capture one accelerometer pose  (do it 6 times, one per face, still)
 *   l   level / mounting calibration    (hold the device in its "level" pose)
 *   s   save everything
 *   c   clear the saved calibration
 *   p   print the current calibration
 *
 * After 'g' + six 'a' + 'l' + 's', the board starts fully calibrated.
 */

#include <BOTGyro.h>

#if defined(ARDUINO_ARCH_ESP32)
  #include <Preferences.h>
  Preferences prefs;
#else
  #include <EEPROM.h>
  const int EEPROM_ADDR = 0;
#endif

BOTGyro gyro;

bool loadCalibration(BOTGyroCalibration &cal) {
#if defined(ARDUINO_ARCH_ESP32)
  prefs.begin("botgyro", true);
  const size_t n = prefs.getBytes("cal", &cal, sizeof(cal));
  prefs.end();
  return n == sizeof(cal) && cal.isValid();
#else
  EEPROM.get(EEPROM_ADDR, cal);
  return cal.isValid();
#endif
}

void saveCalibration(const BOTGyroCalibration &cal) {
#if defined(ARDUINO_ARCH_ESP32)
  prefs.begin("botgyro", false);
  prefs.putBytes("cal", &cal, sizeof(cal));
  prefs.end();
#else
  EEPROM.put(EEPROM_ADDR, cal);
#endif
}

void clearCalibration() {
  BOTGyroCalibration blank;
  blank.magic = 0;
  saveCalibration(blank);
}

void printCalibration() {
  const BOTGyroCalibration c = gyro.getCalibration();
  Serial.print(F("gyro bias (dps):  "));
  Serial.print(c.gyroBias[0], 3); Serial.print(' ');
  Serial.print(c.gyroBias[1], 3); Serial.print(' ');
  Serial.print(c.gyroBias[2], 3);
  Serial.print(F("  @ ")); Serial.print(c.refTemp, 1); Serial.println(F(" C"));
  Serial.print(F("temp coeff (dps/C): "));
  Serial.print(c.gyroTempCoeff[0], 4); Serial.print(' ');
  Serial.print(c.gyroTempCoeff[1], 4); Serial.print(' ');
  Serial.println(c.gyroTempCoeff[2], 4);
  Serial.print(F("accel offset (g): "));
  Serial.print(c.accelOffset[0], 4); Serial.print(' ');
  Serial.print(c.accelOffset[1], 4); Serial.print(' ');
  Serial.println(c.accelOffset[2], 4);
  Serial.print(F("accel scale:      "));
  Serial.print(c.accelScale[0], 4); Serial.print(' ');
  Serial.print(c.accelScale[1], 4); Serial.print(' ');
  Serial.println(c.accelScale[2], 4);
  Serial.print(F("mount pitch/roll (deg): "));
  Serial.print(c.mountPitch, 2); Serial.print(' ');
  Serial.println(c.mountRoll, 2);
  Serial.print(F("now: ")); Serial.print(gyro.getTemperature(), 1);
  Serial.print(F(" C, pose mask 0x")); Serial.println(gyro.getAccelPoseMask(), HEX);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  if (!gyro.begin()) {
    Serial.println(F("BOTGyro not found - check wiring."));
    while (true) {}
  }
  gyro.enableAttitude();
  gyro.enableBiasTracking();          // keep the bias fresh while still

  BOTGyroCalibration cal;
  if (loadCalibration(cal) && gyro.setCalibration(cal)) {
    Serial.println(F("Loaded saved calibration:"));
    printCalibration();
  } else {
    Serial.println(F("No saved calibration. Send 'g' to start."));
  }
  Serial.println(F("Commands: g a l s c p"));
}

void loop() {
  if (Serial.available()) {
    const char cmd = Serial.read();
    switch (cmd) {
      case 'g':
        Serial.println(F("Gyro calibration - keep still..."));
        Serial.println(gyro.calibrate() ? F("done") : F("FAILED (moved?)"));
        break;
      case 'a': {
        Serial.println(F("Capturing pose - keep still..."));
        const int8_t mask = gyro.captureAccelPose();
        if (mask < 0) { Serial.println(F("FAILED: moved, or no face pointing up")); break; }
        Serial.print(F("faces captured: "));
        const char* names[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
        for (uint8_t i = 0; i < 6; ++i) if (mask & (1 << i)) { Serial.print(names[i]); Serial.print(' '); }
        Serial.println();
        if (mask == 0x3F)
          Serial.println(gyro.solveAccelCalibration() ? F("Accelerometer calibrated.") : F("Solve FAILED - redo the poses."));
        break;
      }
      case 'l':
        Serial.println(F("Levelling - hold the device level and still..."));
        Serial.println(gyro.calibrateLevel() ? F("done") : F("FAILED (moved?)"));
        break;
      case 's':
        saveCalibration(gyro.getCalibration());
        Serial.println(F("Saved."));
        break;
      case 'c':
        clearCalibration();
        Serial.println(F("Saved calibration cleared."));
        break;
      case 'p':
        printCalibration();
        break;
      default: break;
    }
  }

  static uint32_t last = 0;
  if (gyro.update() && millis() - last > 500) {
    last = millis();
    Serial.print(F("pitch ")); Serial.print(gyro.getPitch(), 2);
    Serial.print(F("  roll ")); Serial.print(gyro.getRoll(), 2);
    Serial.print(F("  temp ")); Serial.print(gyro.getTemperature(), 1);
    Serial.println(gyro.isStill() ? F("  still") : F(""));
  }
}
