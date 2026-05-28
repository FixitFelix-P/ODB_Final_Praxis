#include "config.h"

Adafruit_BMP3XX bmp;
bool bmpOK = false;
bool inaOK = false;

static int16_t inaReadReg(uint8_t reg) {
  Wire.beginTransmission(INA3221_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  Wire.requestFrom((uint8_t)INA3221_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  return (int16_t)((Wire.read() << 8) | Wire.read());
}

static bool inaPresent() {
  Wire.beginTransmission(INA3221_ADDR);
  return Wire.endTransmission() == 0;
}

void initSensors() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setDefaultTimeout(I2C_TIMEOUT_US);   // prevent infinite hang on bus fault
  Wire1.setSDA(17); Wire1.setSCL(16);
  Wire1.begin();
  Wire1.setClock(400000);
  Wire1.setDefaultTimeout(I2C_TIMEOUT_US);

  inaOK = inaPresent();
  if (inaOK) {
    Wire.beginTransmission(INA3221_ADDR);
    Wire.write(INA3221_REG_CONFIG);
    Wire.write(0x72);
    Wire.write(0x27);
    Wire.endTransmission();
  }

  bmpOK = bmp.begin_I2C(BMP390_ADDR, &Wire1);
  if (bmpOK) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }
}

void sensorsRead(float* busV, float* curMA,
                 float* bmpTemp, float* bmpPres, float* bmpAlt) {
  if (inaOK) {
    for (uint8_t ch = 0; ch < 3; ch++) {
      int16_t shuntRaw = inaReadReg(INA3221_REG_CH1_SHUNT + ch * 2);
      int16_t busRaw   = inaReadReg(INA3221_REG_CH1_BUS   + ch * 2);
      float shuntV = (shuntRaw >> 3) * 40e-6f;
      busV[ch]  = (busRaw >> 3) * 8e-3f;
      curMA[ch] = (shuntV / SHUNT_OHMS) * 1e3f;
    }
  } else {
    for (uint8_t ch = 0; ch < 3; ch++) { busV[ch] = 0; curMA[ch] = 0; }
  }

  *bmpTemp = 0; *bmpPres = 0; *bmpAlt = 0;
  if (bmpOK && bmp.performReading()) {
    *bmpTemp = bmp.temperature;
    *bmpPres = bmp.pressure / 100.0f;
    *bmpAlt  = bmp.readAltitude(1013.25f);
  }
}
