#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

/*
  UnifiedAS72xx
  Unifies AS7261, AS7262, AS7263, and AS7265x (triad) behind one API.

  Notes
  - Does not call Wire.begin() internally.
  - Auto-detects device on I2C 0x49 using the virtual register bridge.
  - Temperatures returned in Celsius as float values in Reading.
  - One-shot read path with DRDY polling.
  - Indicator and bulb control preserved.
*/

class UnifiedAS72xx {
public:
  enum Type : uint8_t {
    TYPE_NONE  = 0,
    TYPE_7261  = 0x3D,
    TYPE_7262  = 0x3E,
    TYPE_7263  = 0x3F,
    TYPE_7265X = 0x65
  };

  enum Mode : uint8_t {
    MODE_4CHAN_0 = 0,
    MODE_4CHAN_1 = 1,
    MODE_6CHAN_CONTINUOUS = 2,
    MODE_6CHAN_ONE_SHOT   = 3
  };

  enum Gain : uint8_t {
    GAIN_1X  = 0b00,
    GAIN_37X = 0b01,
    GAIN_16X = 0b10,
    GAIN_64X = 0b11
  };

  enum TriadDevice : uint8_t {
    TRIAD_NIR = 0,
    TRIAD_VISIBLE = 1,
    TRIAD_UV = 2
  };

  struct Reading {
    Type type = TYPE_NONE;
    uint32_t timestampMs = 0;

    // Temperatures in Celsius as float
    float temperatureC[3] = {NAN, NAN, NAN};
    uint8_t numTemps = 0;

    static const uint8_t MAX_CH = 18;
    uint8_t numCh = 0;
    char label[MAX_CH][8] = {{0}};
    uint16_t raw[MAX_CH] = {0};
    float cal[MAX_CH] = {NAN};

    // AS7261 extras (others leave as NAN)
    float x1931 = NAN, y1931 = NAN;
    float uPrime1976 = NAN, vPrime1976 = NAN;
    float u1976 = NAN, v1976 = NAN, dUV1976 = NAN;
    float lux = NAN, cct = NAN;
  };

  UnifiedAS72xx() {}

  bool begin(TwoWire &wire = Wire,
             Gain gain = GAIN_64X,
             Mode mode = MODE_6CHAN_ONE_SHOT,
             uint8_t integrationCycles = 50);

  bool isConnected() const { return _connected; }
  Type getType()     const { return _type; }

  void setGain(Gain g);
  Gain getGain() const;

  void setMeasurementMode(Mode m);
  Mode getMeasurementMode() const;

  void setIntegrationCycles(uint8_t cycles);
  uint8_t getIntegrationCycles() const;

  void enableInterrupt();
  void disableInterrupt();

  void enableIndicator();
  void disableIndicator();
  void setIndicatorCurrent(uint8_t currentLimitBits); // 0..3

  void enableBulb(uint8_t device = 0);
  void disableBulb(uint8_t device = 0);
  void setBulbCurrent(uint8_t currentLimitBits, uint8_t device = 0); // 0..3

  uint8_t getTemperatureC(uint8_t device = 0);

  bool takeMeasurements();
  bool takeMeasurementsWithBulb();
  bool dataAvailable() const;

  bool readAll(Reading &out);
  void softReset();

private:
  static constexpr uint8_t I2C_ADDR = 0x49;

  // virtual bridge
  static constexpr uint8_t REG_STATUS = 0x00;
  static constexpr uint8_t REG_WRITE  = 0x01;
  static constexpr uint8_t REG_READ   = 0x02;

  // common regs
  static constexpr uint8_t REG_CONFIG = 0x04;
  static constexpr uint8_t REG_INT_T  = 0x05;
  static constexpr uint8_t REG_TEMP   = 0x06;
  static constexpr uint8_t REG_LED    = 0x07;

  // id
  static constexpr uint8_t REG_HW_VERSION = 0x01;

  // triad specific
  static constexpr uint8_t REG_DEV_SELECT = 0x4F;

  // AS7262 raw and cal bases
  static constexpr uint8_t AS7262_V = 0x08;  static constexpr uint8_t AS7262_V_CAL = 0x14;
  static constexpr uint8_t AS7262_B = 0x0A;  static constexpr uint8_t AS7262_B_CAL = 0x18;
  static constexpr uint8_t AS7262_G = 0x0C;  static constexpr uint8_t AS7262_G_CAL = 0x1C;
  static constexpr uint8_t AS7262_Y = 0x0E;  static constexpr uint8_t AS7262_Y_CAL = 0x20;
  static constexpr uint8_t AS7262_O = 0x10;  static constexpr uint8_t AS7262_O_CAL = 0x24;
  static constexpr uint8_t AS7262_R = 0x12;  static constexpr uint8_t AS7262_R_CAL = 0x28;

  // AS7263 raw and cal bases
  static constexpr uint8_t AS7263_R = 0x08;  static constexpr uint8_t AS7263_R_CAL = 0x14;
  static constexpr uint8_t AS7263_S = 0x0A;  static constexpr uint8_t AS7263_S_CAL = 0x18;
  static constexpr uint8_t AS7263_T = 0x0C;  static constexpr uint8_t AS7263_T_CAL = 0x1C;
  static constexpr uint8_t AS7263_U = 0x0E;  static constexpr uint8_t AS7263_U_CAL = 0x20;
  static constexpr uint8_t AS7263_V = 0x10;  static constexpr uint8_t AS7263_V_CAL = 0x24;
  static constexpr uint8_t AS7263_W = 0x12;  static constexpr uint8_t AS7263_W_CAL = 0x28;

  // AS7261 bases and extras
  static constexpr uint8_t AS7261_X = 0x08;  static constexpr uint8_t AS7261_X_CAL = 0x14;
  static constexpr uint8_t AS7261_Y = 0x0A;  static constexpr uint8_t AS7261_Y_CAL = 0x18;
  static constexpr uint8_t AS7261_Z = 0x0C;  static constexpr uint8_t AS7261_Z_CAL = 0x1C;
  static constexpr uint8_t AS7261_NIR = 0x0E;
  static constexpr uint8_t AS7261_DARK = 0x10;
  static constexpr uint8_t AS7261_CLEAR = 0x12;
  static constexpr uint8_t AS7261_X1931_CAL = 0x20;
  static constexpr uint8_t AS7261_Y1931_CAL = 0x24;
  static constexpr uint8_t AS7261_UPRI_CAL  = 0x28;
  static constexpr uint8_t AS7261_VPRI_CAL  = 0x2C;
  static constexpr uint8_t AS7261_U_CAL     = 0x30;
  static constexpr uint8_t AS7261_V_CAL     = 0x34;
  static constexpr uint8_t AS7261_DUV_CAL   = 0x38;
  static constexpr uint8_t AS7261_LUX_CAL   = 0x3C; // 16 bit
  static constexpr uint8_t AS7261_CCT_CAL   = 0x3E; // 16 bit

  // AS7265x bases
  static constexpr uint8_t AS7265X_R_G_A     = 0x08;  static constexpr uint8_t AS7265X_R_G_A_CAL     = 0x14;
  static constexpr uint8_t AS7265X_S_H_B     = 0x0A;  static constexpr uint8_t AS7265X_S_H_B_CAL     = 0x18;
  static constexpr uint8_t AS7265X_T_I_C     = 0x0C;  static constexpr uint8_t AS7265X_T_I_C_CAL     = 0x1C;
  static constexpr uint8_t AS7265X_U_J_D     = 0x0E;  static constexpr uint8_t AS7265X_U_J_D_CAL     = 0x20;
  static constexpr uint8_t AS7265X_V_K_E     = 0x10;  static constexpr uint8_t AS7265X_V_K_E_CAL     = 0x24;
  static constexpr uint8_t AS7265X_W_L_F     = 0x12;  static constexpr uint8_t AS7265X_W_L_F_CAL     = 0x28;

  TwoWire* _i2c = nullptr;
  Type _type = TYPE_NONE;
  bool _connected = false;
  uint16_t _maxWaitMs = 1200;

  // low level
  uint8_t  readReg(uint8_t addr) const;
  bool     writeReg(uint8_t addr, uint8_t val) const;
  uint8_t  vRead(uint8_t vaddr) const;
  bool     vWrite(uint8_t vaddr, uint8_t val) const;
  void     selectTriadDevice(uint8_t dev) const;

  // conversions
  static float beBytesToFloat(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3);

  // read helpers
  uint16_t readU16(uint8_t base) const;
  float    readCalFloat(uint8_t base) const;

  // setup
  bool detectType();
  void setDefaultConfig(Gain gain, Mode mode, uint8_t cycles);
};
