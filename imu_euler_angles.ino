// we implemented a Madgwick filter which uses gradient descent 
// to estimate orientation in the form of a quaternion

#include <Wire.h>
#define MPU_ADDR 0x68

// --- filter parameters ---
float beta = 0.05f;          // gain (higher = faster response, more noise)
float sampleFreq = 30.0f;  // Hz

// --- quaternion state ---
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

#define BUZZER_PIN 9

// --- timing ---
unsigned long lastUpdate = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  // wake up MPU
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  lastUpdate = micros();
}

void loop() {
  int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
  readMPU(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);

  // convert to real units
  float ax = axRaw / 16384.0f;
  float ay = ayRaw / 16384.0f;
  float az = azRaw / 16384.0f;
  float gx = gxRaw / 131.0f * DEG_TO_RAD;
  float gy = gyRaw / 131.0f * DEG_TO_RAD;
  float gz = gzRaw / 131.0f * DEG_TO_RAD;

  // compute dt
  unsigned long now = micros();
  float dt = (now - lastUpdate) / 1000000.0f;
  lastUpdate = now;
  if (dt <= 0) dt = 1.0f / sampleFreq;

  // run Madgwick update
  MadgwickUpdateIMU(gx, gy, gz, ax, ay, az, dt);

  // convert quaternion to Euler angles (deg)
  float roll  = atan2f(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * RAD_TO_DEG;
  float pitch = asinf(2.0f*(q0*q2 - q3*q1)) * RAD_TO_DEG;
  float yaw   = atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * RAD_TO_DEG;

  // Serial.print("Roll: ");  Serial.print(roll, 2);
  // Serial.print("  Pitch: "); Serial.print(pitch, 2);
  // Serial.print("  Yaw: ");   Serial.println(yaw, 2);

  // after computing yaw, pitch, roll in degrees
  Serial.print("Orientation: ");
  Serial.print(yaw, 2);
  Serial.print(" ");
  Serial.print(pitch, 2);
  Serial.print(" ");
  Serial.println(roll, 2);   // println adds newline

  // 0° → 200 Hz, 90° → 2000 Hz
  float freq = map(pitch, -90, 90, 200, 2000);
  freq = constrain(freq, 200, 2000);
  tone(BUZZER_PIN, freq);


  delay(5);
}

// ------------------------------------------------------------
// read raw accel + gyro
// ------------------------------------------------------------
void readMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // temp
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

// ------------------------------------------------------------
// Madgwick IMU update (no magnetometer)
// ------------------------------------------------------------
void MadgwickUpdateIMU(float gx, float gy, float gz,
                       float ax, float ay, float az, float dt)
{
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;

  float accelMag = sqrtf(ax*ax + ay*ay + az*az);
  if (accelMag < 0.75f || accelMag > 1.24f) {
    // skip accel correction this frame, use gyro integration only
    ax = ay = az = 0.0f;
  }

  // normalise accelerometer
  recipNorm = sqrtf(ax*ax + ay*ay + az*az);
  if (recipNorm == 0.0f) return;
  recipNorm = 1.0f / recipNorm;
  ax *= recipNorm;
  ay *= recipNorm;
  az *= recipNorm;

  // rate of change of quaternion from gyro
  qDot1 = 0.5f * (-q1*gx - q2*gy - q3*gz);
  qDot2 = 0.5f * ( q0*gx + q2*gz - q3*gy);
  qDot3 = 0.5f * ( q0*gy - q1*gz + q3*gx);
  qDot4 = 0.5f * ( q0*gz + q1*gy - q2*gx);

  // compute feedback step
  float _2q0 = 2.0f * q0;
  float _2q1 = 2.0f * q1;
  float _2q2 = 2.0f * q2;
  float _2q3 = 2.0f * q3;
  float _4q0 = 4.0f * q0;
  float _4q1 = 4.0f * q1;
  float _4q2 = 4.0f * q2;
  float _8q1 = 8.0f * q1;
  float _8q2 = 8.0f * q2;
  float q0q0 = q0 * q0;
  float q1q1 = q1 * q1;
  float q2q2 = q2 * q2;
  float q3q3 = q3 * q3;

  float f1 = _2q1*q3 - _2q0*q2 - ax;
  float f2 = _2q0*q1 + _2q2*q3 - ay;
  float f3 = 1.0f - _2q1*q1 - _2q2*q2 - az;
  s0 = -_2q2*f1 + _2q1*f2;
  s1 =  _2q3*f1 + _2q0*f2 - _4q1*f3;
  s2 = -_4q2*f1 + _2q0*f2 + _2q3*f3;
  s3 =  _2q1*f1 + _2q2*f2;
  recipNorm = sqrtf(s0*s0 + s1*s1 + s2*s2 + s3*s3);
  if (recipNorm == 0.0f) return;
  recipNorm = 1.0f / recipNorm;
  s0 *= recipNorm;
  s1 *= recipNorm;
  s2 *= recipNorm;
  s3 *= recipNorm;

  // apply feedback
  qDot1 -= beta * s0;
  qDot2 -= beta * s1;
  qDot3 -= beta * s2;
  qDot4 -= beta * s3;

  // integrate to yield quaternion
  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  // normalise quaternion
  recipNorm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  if (recipNorm == 0.0f) return;
  recipNorm = 1.0f / recipNorm;
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

