#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"

MAX30105 particleSensor;

// I2C Addresses 
#define LSM6DSO_ADDR  0x6B
#define MAX30205_ADDR 0x48

// LSM6DSO Registers 
#define LSM6DSO_WHO_AM_I  0x0F
#define LSM6DSO_CTRL1_XL  0x10
#define LSM6DSO_CTRL2_G   0x11
#define LSM6DSO_OUTX_L_A  0x28
#define LSM6DSO_OUTX_L_G  0x22

// SpO2 / HR buffers 
#define BUFFER_LENGTH 100
uint32_t irBuffer[BUFFER_LENGTH];
uint32_t redBuffer[BUFFER_LENGTH];
int32_t  spo2;
int8_t   validSPO2;
int32_t  heartRate;
int8_t   validHeartRate;

// Heart rate averaging 
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;

// Generic I2C read/write 
void writeRegister(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

int16_t readAxis(uint8_t addr, uint8_t regLow) {
  Wire.beginTransmission(addr);
  Wire.write(regLow);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)2);
  uint8_t low  = Wire.read();
  uint8_t high = Wire.read();
  return (int16_t)(high << 8 | low);
}

// LSM6DSO Setup 
bool setupLSM6DSO() {
  uint8_t whoAmI = readRegister(LSM6DSO_ADDR, LSM6DSO_WHO_AM_I);
  if (whoAmI != 0x6C) {
    Serial.print("LSM6DSO not found. WHO_AM_I: 0x");
    Serial.println(whoAmI, HEX);
    return false;
  }
  writeRegister(LSM6DSO_ADDR, LSM6DSO_CTRL1_XL, 0x40);
  writeRegister(LSM6DSO_ADDR, LSM6DSO_CTRL2_G,  0x40);
  Serial.println("LSM6DSO detected and configured");
  return true;
}

// MAX30205 Read Temperature
float readMAX30205() {
  Wire.beginTransmission(MAX30205_ADDR);
  Wire.write(0x00);
  Wire.endTransmission(false);
  Wire.requestFrom(MAX30205_ADDR, (uint8_t)2);
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  int16_t raw = (int16_t)(msb << 8 | lsb);
  return raw * 0.00390625;
}

// Setup 
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  delay(100);

  Serial.println("Initializing sensors...\n");

  // LSM6DSO 
  if (!setupLSM6DSO()) {
    Serial.println("LSM6DSO failed. Check wiring.");
    while (true);
  }

  // MAX30102 via SparkFun library 
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found. Check wiring.");
    while (true);
  }

  particleSensor.setPulseAmplitudeRed(0x0f);  
  particleSensor.setPulseAmplitudeIR(0x1f);  
  particleSensor.setPulseAmplitudeGreen(0);
  particleSensor.setSampleRate(100);
  particleSensor.setPulseWidth(411);

  // Configure MAX30102
  byte ledBrightness = 60;   // 0-255, controls LED power
  byte sampleAverage = 4;    // average 4 samples per reading
  byte ledMode = 2;    // 1 = Red only, 2 = Red + IR
  int sampleRate = 100;  // samples per second
  int pulseWidth = 411;  // pulse width in microseconds
  int adcRange = 4096; // ADC range

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  Serial.println("MAX30102 detected and configured");

  // Fill initial buffer 
  Serial.println("Filling initial buffer, place finger on sensor...");
  for (byte i = 0; i < BUFFER_LENGTH; i++) {
    while (particleSensor.available() == false)
      particleSensor.check();
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i]  = particleSensor.getIR();
    particleSensor.nextSample();
  }

  // Calculate initial HR and SpO2 
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LENGTH, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);

  Serial.println("\nAll sensors ready. Reading data...\n");
}

//  Loop 
void loop() {
  // Shift buffer and add new samples 
  for (byte i = 0; i < BUFFER_LENGTH - 25; i++) {
    redBuffer[i] = redBuffer[i + 25];
    irBuffer[i]  = irBuffer[i + 25];
  }

  for (byte i = BUFFER_LENGTH - 25; i < BUFFER_LENGTH; i++) {
    while (particleSensor.available() == false)
      particleSensor.check();
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i]  = particleSensor.getIR();
    particleSensor.nextSample();
  }

  // Recalculate HR and SpO2 
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LENGTH, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);

  // LSM6DSO 
  int16_t rawAccX = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_A);
  int16_t rawAccY = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_A + 2);
  int16_t rawAccZ = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_A + 4);
  int16_t rawGyrX = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_G);
  int16_t rawGyrY = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_G + 2);
  int16_t rawGyrZ = readAxis(LSM6DSO_ADDR, LSM6DSO_OUTX_L_G + 4);

  float accX = rawAccX * 0.061 / 1000.0;
  float accY = rawAccY * 0.061 / 1000.0;
  float accZ = -(rawAccZ * 0.061 / 1000.0);
  float gyrX = rawGyrX * 8.75 / 1000.0;
  float gyrY = rawGyrY * 8.75 / 1000.0;
  float gyrZ = rawGyrZ * 8.75 / 1000.0;
  float magnitude = sqrt(accX * accX + accY * accY + accZ * accZ);

  // MAX30205 
  float tempC = readMAX30205();

  Serial.println("──────────────────────────────────────");

  Serial.print("Heart Rate: ");
  if (validHeartRate) {
    Serial.print(heartRate);
    Serial.println(" BPM");
  } else {
    Serial.println("Calculating... keep finger on sensor");
  }

  Serial.print("SpO2: ");
  if (validSPO2) {
    Serial.print(spo2);
    Serial.println(" %");
  } else {
    Serial.println("Calculating... keep finger on sensor");
  }

  Serial.println("Accelerometer (g):");
  Serial.print("  X: "); Serial.print(accX, 4);
  Serial.print("  Y: "); Serial.print(accY, 4);
  Serial.print("  Z: "); Serial.println(accZ, 4);

  Serial.println("Gyroscope (dps):");
  Serial.print("  X: "); Serial.print(gyrX, 4);
  Serial.print("  Y: "); Serial.print(gyrY, 4);
  Serial.print("  Z: "); Serial.println(gyrZ, 4);

  Serial.print("Magnitude (g): "); Serial.println(magnitude, 4);
  Serial.print("Skin Temp: "); Serial.print(tempC, 2); Serial.println(" C");

  // Alerts 
  if (magnitude < 0.3)  Serial.println("WARNING: FREE FALL DETECTED");
  if (magnitude > 2.5)  Serial.println("WARNING: IMPACT DETECTED");
  if (tempC > 37.8)     Serial.println("WARNING: ELEVATED TEMPERATURE");
  if (validSPO2 && spo2 < 95) Serial.println("WARNING: LOW BLOOD OXYGEN");
  if (validHeartRate && heartRate > 100) Serial.println("WARNING: ELEVATED HEART RATE");
  if (validHeartRate && heartRate < 50)  Serial.println("WARNING: LOW HEART RATE");

  Serial.println();
}