/*
 * BOTGyro - DriftLogger
 *
 * Logs temperature, raw rates, bias and the learned temperature coefficients
 * as CSV, for drift / Allan-variance tests and warm-up checks.
 *
 *   1. Leave the board completely still on a solid surface.
 *   2. Open the Serial Monitor (115200) or capture the port to a file.
 *   3. Warm the board slowly (or just let it warm up) and watch the bias
 *      follow the temperature while the rates stay near zero.
 *
 * Columns: ms, tempC, still, rateX, rateY, rateZ (dps, bias removed),
 *          biasX, biasY, biasZ (dps), tcX, tcY, tcZ (dps/C)
 *
 * For Allan variance, set PRINT_EVERY to 1, BAUD to 921600 (ESP32; every
 * sample is ~17 kB/s, more than 115200 baud can carry) and log for hours.
 */

#include <BOTGyro.h>

const uint8_t  PRINT_EVERY = 10;      // print every Nth sample (1 = every sample)
const uint32_t BAUD        = 115200;  // 921600 on ESP32 for PRINT_EVERY = 1

BOTGyro gyro;

void setup() {
  Serial.begin(BAUD);
  while (!Serial) {}

  gyro.setODR(208);
  gyro.setFullScale(250);           // finest resolution for still tests
  gyro.setFilterEnabled(false);     // raw rates (no Kalman smoothing)
  if (!gyro.begin()) {
    Serial.println(F("BOTGyro not found - check wiring."));
    while (true) {}
  }
  Serial.println(F("# calibrating - keep still"));
  gyro.calibrate();
  gyro.enableBiasTracking();
  Serial.println(F("ms,tempC,still,rateX,rateY,rateZ,biasX,biasY,biasZ,tcX,tcY,tcZ"));
}

void loop() {
  static uint8_t n = 0;
  if (!gyro.update() || ++n < PRINT_EVERY) return;
  n = 0;
  Serial.print(millis());                    Serial.print(',');
  Serial.print(gyro.getTemperature(), 2);    Serial.print(',');
  Serial.print(gyro.isStill() ? 1 : 0);      Serial.print(',');
  Serial.print(gyro.getRawX(), 4);           Serial.print(',');
  Serial.print(gyro.getRawY(), 4);           Serial.print(',');
  Serial.print(gyro.getRawZ(), 4);           Serial.print(',');
  Serial.print(gyro.getBiasX(), 4);          Serial.print(',');
  Serial.print(gyro.getBiasY(), 4);          Serial.print(',');
  Serial.print(gyro.getBiasZ(), 4);          Serial.print(',');
  Serial.print(gyro.getTempCoeffX(), 5);     Serial.print(',');
  Serial.print(gyro.getTempCoeffY(), 5);     Serial.print(',');
  Serial.println(gyro.getTempCoeffZ(), 5);
}
