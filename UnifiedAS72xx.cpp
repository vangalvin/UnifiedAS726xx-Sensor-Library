#include "UnifiedAS72xx.h"

// big endian bytes to float on little endian MCU
float UnifiedAS72xx::beBytesToFloat(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
  union { uint8_t b[4]; float f; } u;
  u.b[0] = b3; u.b[1] = b2; u.b[2] = b1; u.b[3] = b0;
  return u.f;
}

// low level I2C
uint8_t UnifiedAS72xx::readReg(uint8_t addr) const {
  if (!_i2c) return 0xFF;
  _i2c->beginTransmission(I2C_ADDR);
  _i2c->write(addr);
  if (_i2c->endTransmission() != 0) return 0xFF;
  if (_i2c->requestFrom((uint8_t)I2C_ADDR, (uint8_t)1) == 0) return 0xFF;
  if (_i2c->available()) return _i2c->read();
  return 0xFF;
}

bool UnifiedAS72xx::writeReg(uint8_t addr, uint8_t val) const {
  if (!_i2c) return false;
  _i2c->beginTransmission(I2C_ADDR);
  _i2c->write(addr);
  _i2c->write(val);
  return (_i2c->endTransmission() == 0);
}

uint8_t UnifiedAS72xx::vRead(uint8_t vaddr) const {
  // clear pending RX
  uint8_t status = readReg(REG_STATUS);
  if (status == 0xFF) return 0xFF;
  if (status & 0x01) (void)readReg(REG_READ);

  // wait TX clear
  uint32_t start = millis();
  while (true) {
    status = readReg(REG_STATUS);
    if (status == 0xFF) return 0xFF;
    if ((status & 0x02) == 0) break;
    if (millis() - start > _maxWaitMs) return 0xFF;
    delay(2);
  }

  if (!writeReg(REG_WRITE, vaddr)) return 0xFF;

  // wait RX ready
  start = millis();
  while (true) {
    status = readReg(REG_STATUS);
    if (status == 0xFF) return 0xFF;
    if (status & 0x01) break;
    if (millis() - start > _maxWaitMs) return 0xFF;
    delay(2);
  }
  return readReg(REG_READ);
}

bool UnifiedAS72xx::vWrite(uint8_t vaddr, uint8_t val) const {
  // wait TX clear
  uint32_t start = millis();
  while (true) {
    uint8_t status = readReg(REG_STATUS);
    if (status == 0xFF) return false;
    if ((status & 0x02) == 0) break;
    if (millis() - start > _maxWaitMs) return false;
    delay(2);
  }

  if (!writeReg(REG_WRITE, uint8_t(vaddr | 0x80))) return false;

  // wait TX clear again
  start = millis();
  while (true) {
    uint8_t status = readReg(REG_STATUS);
    if (status == 0xFF) return false;
    if ((status & 0x02) == 0) break;
    if (millis() - start > _maxWaitMs) return false;
    delay(2);
  }

  return writeReg(REG_WRITE, val);
}

void UnifiedAS72xx::selectTriadDevice(uint8_t dev) const {
  if (_type == TYPE_7265X) (void)vWrite(REG_DEV_SELECT, dev);
}

// raw and calibrated
uint16_t UnifiedAS72xx::readU16(uint8_t base) const {
  uint16_t hi = vRead(base);
  uint16_t lo = vRead(base + 1);
  return uint16_t((hi << 8) | lo);
}

float UnifiedAS72xx::readCalFloat(uint8_t base) const {
  uint8_t b0 = vRead(base + 0);
  uint8_t b1 = vRead(base + 1);
  uint8_t b2 = vRead(base + 2);
  uint8_t b3 = vRead(base + 3);
  return beBytesToFloat(b0, b1, b2, b3);
}

// detection and defaults
bool UnifiedAS72xx::detectType() {
  // try single device first
  uint8_t ver = vRead(REG_HW_VERSION);
  if (ver == TYPE_7261 || ver == TYPE_7262 || ver == TYPE_7263) {
    _type = static_cast<Type>(ver);
    _connected = true;
    return true;
  }

  // try triad by checking slave presence bits in dev select
  // bits 4 and 5 correspond to Slave1 and Slave2 detected
  uint8_t sel = vRead(REG_DEV_SELECT);
  if (sel != 0xFF && (sel & 0b00110000) == 0b00110000) {
    _type = TYPE_7265X;
    _connected = true;
    return true;
  }

  _type = TYPE_NONE;
  _connected = false;
  return false;
}

void UnifiedAS72xx::setDefaultConfig(Gain gain, Mode mode, uint8_t cycles) {
  if (_type == TYPE_7265X) {
    setBulbCurrent(0, TRIAD_VISIBLE);
    setBulbCurrent(0, TRIAD_NIR);
    setBulbCurrent(0, TRIAD_UV);
    disableBulb(TRIAD_VISIBLE);
    disableBulb(TRIAD_NIR);
    disableBulb(TRIAD_UV);
    setIndicatorCurrent(0);
    enableIndicator();
  } else {
    setBulbCurrent(0);
    disableBulb();
    setIndicatorCurrent(0);
    disableIndicator();
  }
  setIntegrationCycles(cycles);
  setGain(gain);
  setMeasurementMode(mode);
  enableInterrupt();
}

// public API
bool UnifiedAS72xx::begin(TwoWire &wire, Gain gain, Mode mode, uint8_t integrationCycles) {
  _i2c = &wire;
  _connected = false;
  _type = TYPE_NONE;
  _maxWaitMs = 1200;

  if (!detectType()) return false;
  setDefaultConfig(gain, mode, integrationCycles);
  return true;
}

void UnifiedAS72xx::setGain(Gain g) {
  uint8_t val = vRead(REG_CONFIG);
  val &= 0b11001111;
  val |= (uint8_t(g) << 4);
  (void)vWrite(REG_CONFIG, val);
}

UnifiedAS72xx::Gain UnifiedAS72xx::getGain() const {
  uint8_t val = vRead(REG_CONFIG);
  return static_cast<Gain>((val & 0b00110000) >> 4);
}

void UnifiedAS72xx::setMeasurementMode(Mode m) {
  uint8_t val = vRead(REG_CONFIG);
  val &= 0b11110011;
  val |= (uint8_t(m) << 2);
  (void)vWrite(REG_CONFIG, val);
}

UnifiedAS72xx::Mode UnifiedAS72xx::getMeasurementMode() const {
  uint8_t val = vRead(REG_CONFIG);
  return static_cast<Mode>((val & 0b00001100) >> 2);
}

void UnifiedAS72xx::setIntegrationCycles(uint8_t cycles) {
  (void)vWrite(REG_INT_T, cycles);
  // cycles are 2.8 ms units. give margin
  _maxWaitMs = uint16_t(float(cycles) * 2.8f * 3.0f) + 50;
  if (_maxWaitMs < 50) _maxWaitMs = 50;
}

uint8_t UnifiedAS72xx::getIntegrationCycles() const {
  return vRead(REG_INT_T);
}

void UnifiedAS72xx::enableInterrupt() {
  uint8_t val = vRead(REG_CONFIG);
  val |= (1 << 6);
  (void)vWrite(REG_CONFIG, val);
}

void UnifiedAS72xx::disableInterrupt() {
  uint8_t val = vRead(REG_CONFIG);
  val &= ~(1 << 6);
  (void)vWrite(REG_CONFIG, val);
}

void UnifiedAS72xx::enableIndicator() {
  if (_type == TYPE_7265X) selectTriadDevice(TRIAD_NIR);
  uint8_t val = vRead(REG_LED);
  val |= (1 << 0);
  (void)vWrite(REG_LED, val);
}

void UnifiedAS72xx::disableIndicator() {
  if (_type == TYPE_7265X) selectTriadDevice(TRIAD_NIR);
  uint8_t val = vRead(REG_LED);
  val &= ~(1 << 0);
  (void)vWrite(REG_LED, val);
}

void UnifiedAS72xx::setIndicatorCurrent(uint8_t currentLimitBits) {
  if (_type == TYPE_7265X) selectTriadDevice(TRIAD_NIR);
  if (currentLimitBits > 0b11) currentLimitBits = 0b11;
  uint8_t val = vRead(REG_LED);
  val &= 0b11111001;
  val |= (currentLimitBits << 1);
  (void)vWrite(REG_LED, val);
}

void UnifiedAS72xx::enableBulb(uint8_t device) {
  if (_type == TYPE_7265X) selectTriadDevice(device);
  uint8_t val = vRead(REG_LED);
  val |= (1 << 3);
  (void)vWrite(REG_LED, val);
}

void UnifiedAS72xx::disableBulb(uint8_t device) {
  if (_type == TYPE_7265X) selectTriadDevice(device);
  uint8_t val = vRead(REG_LED);
  val &= ~(1 << 3);
  (void)vWrite(REG_LED, val);
}

void UnifiedAS72xx::setBulbCurrent(uint8_t currentLimitBits, uint8_t device) {
  if (_type == TYPE_7265X) selectTriadDevice(device);
  if (currentLimitBits > 0b11) currentLimitBits = 0b11;
  uint8_t val = vRead(REG_LED);
  val &= 0b11001111;
  val |= (currentLimitBits << 4);
  (void)vWrite(REG_LED, val);
}

uint8_t UnifiedAS72xx::getTemperatureC(uint8_t device) {
  if (_type == TYPE_7265X) selectTriadDevice(device);
  return vRead(REG_TEMP);
}

bool UnifiedAS72xx::dataAvailable() const {
  uint8_t val = vRead(REG_CONFIG);
  return (val & (1 << 1));
}

bool UnifiedAS72xx::takeMeasurements() {
  // clear DRDY
  uint8_t val = vRead(REG_CONFIG);
  val &= ~(1 << 1);
  (void)vWrite(REG_CONFIG, val);

  setMeasurementMode(MODE_6CHAN_ONE_SHOT);

  uint32_t start = millis();
  while (!dataAvailable()) {
    if (millis() - start > _maxWaitMs) return false;
    delay(2);
  }
  return true;
}

bool UnifiedAS72xx::takeMeasurementsWithBulb() {
  if (_type == TYPE_7265X) {
    enableBulb(TRIAD_VISIBLE);
    enableBulb(TRIAD_NIR);
    enableBulb(TRIAD_UV);
  } else {
    enableBulb();
  }
  bool ok = takeMeasurements();
  if (_type == TYPE_7265X) {
    disableBulb(TRIAD_VISIBLE);
    disableBulb(TRIAD_NIR);
    disableBulb(TRIAD_UV);
  } else {
    disableBulb();
  }
  return ok;
}

void UnifiedAS72xx::softReset() {
  uint8_t val = vRead(REG_CONFIG);
  val |= (1 << 7);
  (void)vWrite(REG_CONFIG, val);
}

bool UnifiedAS72xx::readAll(Reading &out) {
  if (!takeMeasurements()) return false;

  out = Reading{};
  out.type = _type;
  out.timestampMs = millis();

  if (_type == TYPE_7265X) {
    out.temperatureC[0] = getTemperatureC(TRIAD_NIR);
    out.temperatureC[1] = getTemperatureC(TRIAD_VISIBLE);
    out.temperatureC[2] = getTemperatureC(TRIAD_UV);
    out.numTemps = 3;
  } else {
    out.temperatureC[0] = getTemperatureC(0);
    out.numTemps = 1;
  }

  if (_type == TYPE_7262) {
    const uint8_t rawBase[6] = {AS7262_V, AS7262_B, AS7262_G, AS7262_Y, AS7262_O, AS7262_R};
    const uint8_t calBase[6] = {AS7262_V_CAL, AS7262_B_CAL, AS7262_G_CAL, AS7262_Y_CAL, AS7262_O_CAL, AS7262_R_CAL};
    const char* lbl[6] = {"V","B","G","Y","O","R"};
    out.numCh = 6;
    for (uint8_t i = 0; i < 6; ++i) {
      strncpy(out.label[i], lbl[i], sizeof(out.label[i]));
      out.label[i][sizeof(out.label[i])-1] = 0;
      out.raw[i] = readU16(rawBase[i]);
      out.cal[i] = readCalFloat(calBase[i]);
    }
  }
  else if (_type == TYPE_7263) {
    const uint8_t rawBase[6] = {AS7263_R, AS7263_S, AS7263_T, AS7263_U, AS7263_V, AS7263_W};
    const uint8_t calBase[6] = {AS7263_R_CAL, AS7263_S_CAL, AS7263_T_CAL, AS7263_U_CAL, AS7263_V_CAL, AS7263_W_CAL};
    const char* lbl[6] = {"R","S","T","U","V","W"};
    out.numCh = 6;
    for (uint8_t i = 0; i < 6; ++i) {
      strncpy(out.label[i], lbl[i], sizeof(out.label[i]));
      out.label[i][sizeof(out.label[i])-1] = 0;
      out.raw[i] = readU16(rawBase[i]);
      out.cal[i] = readCalFloat(calBase[i]);
    }
  }
  else if (_type == TYPE_7261) {
    const uint8_t rawBase[6] = {AS7261_X, AS7261_Y, AS7261_Z, AS7261_NIR, AS7261_DARK, AS7261_CLEAR};
    const uint8_t calBase[6] = {AS7261_X_CAL, AS7261_Y_CAL, AS7261_Z_CAL, 0, 0, 0};
    const char* lbl[6] = {"X","Y","Z","NIR","DARK","CLEAR"};
    out.numCh = 6;
    for (uint8_t i = 0; i < 6; ++i) {
      strncpy(out.label[i], lbl[i], sizeof(out.label[i]));
      out.label[i][sizeof(out.label[i])-1] = 0;
      out.raw[i] = readU16(rawBase[i]);
      out.cal[i] = (calBase[i] ? readCalFloat(calBase[i]) : NAN);
    }
    out.x1931 = readCalFloat(AS7261_X1931_CAL);
    out.y1931 = readCalFloat(AS7261_Y1931_CAL);
    out.uPrime1976 = readCalFloat(AS7261_UPRI_CAL);
    out.vPrime1976 = readCalFloat(AS7261_VPRI_CAL);
    out.u1976 = readCalFloat(AS7261_U_CAL);
    out.v1976 = readCalFloat(AS7261_V_CAL);
    out.dUV1976 = readCalFloat(AS7261_DUV_CAL);
    out.lux = float(readU16(AS7261_LUX_CAL));
    out.cct = float(readU16(AS7261_CCT_CAL));
  }
  else if (_type == TYPE_7265X) {
    const char* uvLbl[6]  = {"A","B","C","D","E","F"};
    const char* visLbl[6] = {"G","H","I","J","K","L"};
    const char* nirLbl[6] = {"R","S","T","U","V","W"};
    out.numCh = 18;

    selectTriadDevice(TRIAD_UV);
    for (uint8_t i = 0; i < 6; ++i) {
      strncpy(out.label[i], uvLbl[i], sizeof(out.label[i]));
      out.label[i][sizeof(out.label[i])-1] = 0;
      out.raw[i] = readU16(AS7265X_R_G_A + 2*i);
      out.cal[i] = readCalFloat(AS7265X_R_G_A_CAL + 4*i);
    }

    selectTriadDevice(TRIAD_VISIBLE);
    for (uint8_t i = 0; i < 6; ++i) {
      uint8_t idx = i + 6;
      strncpy(out.label[idx], visLbl[i], sizeof(out.label[idx]));
      out.label[idx][sizeof(out.label[idx])-1] = 0;
      out.raw[idx] = readU16(AS7265X_R_G_A + 2*i);
      out.cal[idx] = readCalFloat(AS7265X_R_G_A_CAL + 4*i);
    }

    selectTriadDevice(TRIAD_NIR);
    for (uint8_t i = 0; i < 6; ++i) {
      uint8_t idx = i + 12;
      strncpy(out.label[idx], nirLbl[i], sizeof(out.label[idx]));
      out.label[idx][sizeof(out.label[idx])-1] = 0;
      out.raw[idx] = readU16(AS7265X_R_G_A + 2*i);
      out.cal[idx] = readCalFloat(AS7265X_R_G_A_CAL + 4*i);
    }
  }
  else {
    return false;
  }

  return true;
}
