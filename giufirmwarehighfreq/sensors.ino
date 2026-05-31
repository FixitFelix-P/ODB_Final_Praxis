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
  Wire1.setSDA(17); Wire1.setSCL(16);
  Wire1.begin();
  Wire1.setClock(400000);

  inaOK = inaPresent();
  if (inaOK) {
    // Config reg 0x00 = 0x7227: enable all 3 channels, multi-sample averaging,
    // continuous shunt+bus conversion (INA3221 datasheet). Written MSB then LSB.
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
                 float* bmpTemp, float* bmpPres) {
  if (inaOK) {
    // INA3221 shunt/bus registers carry a signed value in bits [15:3]; the low 3
    // bits are status/reserved, hence ">> 3". Datasheet LSBs: shunt 40 µV/bit,
    // bus 8 mV/bit. Per-channel regs are 2 apart (CH1/CH2/CH3). I = Vshunt / R.
    for (uint8_t ch = 0; ch < 3; ch++) {
      int16_t shuntRaw = inaReadReg(INA3221_REG_CH1_SHUNT + ch * 2);
      int16_t busRaw   = inaReadReg(INA3221_REG_CH1_BUS   + ch * 2);
      float shuntV = (shuntRaw >> 3) * 40e-6f;      // volts
      busV[ch]  = (busRaw >> 3) * 8e-3f;            // volts
      curMA[ch] = (shuntV / SHUNT_OHMS) * 1e3f;     // milliamps
    }
  } else {
    for (uint8_t ch = 0; ch < 3; ch++) { busV[ch] = 0; curMA[ch] = 0; }
  }

  *bmpTemp = 0; *bmpPres = 0;
  if (bmpOK && bmp.performReading()) {
    *bmpTemp = bmp.temperature;
    *bmpPres = bmp.pressure / 100.0f;
    // Altitude is NOT derived on the OBC: it is a pure function of pressure + QNH,
    // computed on the ground (live dashboard + extract_log.py) where the launch
    // QNH is known. Dropping readAltitude() also removes a 2nd blocking BMP
    // conversion per tick — it internally re-samples (readPressure→performReading).
  }
}
