
#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>

// ---------------- RS-485 Configuration ----------------
#define RS485_RX 4
#define RS485_TX 5
#define RS485_RE 2

// ---------------- I2C Configuration -------------------
#define I2C_ADDR 0x08   // Arduino I2C slave address for Pico

// ---------------- Encoder Configuration ---------------
#define ENCODER_COUNT   4
#define COUNTS_PER_REV  1024
#define MULTI_TURN_REV  50
#define READ_TIMEOUT_MS 40      // per Modbus read

// RS-485 serial (to encoders)
SoftwareSerial rs485(RS485_RX, RS485_TX);   // RX, TX

// Data sent to Pico: 4 floats (16 bytes)
float angles[ENCODER_COUNT] = { -1.0f, -1.0f, -1.0f, -1.0f };

// Tag request flags (from Pico via I2C)
volatile bool    g_tagRequestPending = false;
volatile uint8_t g_tagNewId          = 0;

// Zero request flags (from Pico via I2C)
// Pico should send encoder index 0..3; we convert to encoder ID 1..4.
volatile bool    g_zeroRequestPending = false;
volatile uint8_t g_zeroEncoderIndex   = 0;

// Last zero result for debug only (not part of I2C response to avoid
// breaking the existing working 16-byte float protocol).
volatile bool    g_lastZeroOk         = false;
volatile uint8_t g_lastZeroEncoderId  = 0;

// ---------------- RS-485 helpers & CRC ----------------
static inline void enableTx() { digitalWrite(RS485_RE, HIGH); }
static inline void enableRx() { digitalWrite(RS485_RE, LOW);  }

uint16_t modbusCRC(const uint8_t *data, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// ------------- Read holding registers (Modbus 0x03) --
bool readHoldingRegisters(uint8_t id, uint16_t startReg, uint16_t regCount, uint8_t *dataOut, uint8_t dataLen) {
  if (regCount == 0) return false;
  if (dataLen < (uint8_t)(regCount * 2)) return false;

  // Request: [ID, 0x03, REG_HI, REG_LO, COUNT_HI, COUNT_LO, CRC_LO, CRC_HI]
  uint8_t req[8] = {
    id, 0x03,
    (uint8_t)(startReg >> 8), (uint8_t)(startReg & 0xFF),
    (uint8_t)(regCount >> 8), (uint8_t)(regCount & 0xFF),
    0x00, 0x00
  };
  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  // Clear any pending bytes
  while (rs485.available()) rs485.read();

  // Send request
  enableTx();
  delayMicroseconds(2000);          // driver settle
  rs485.write(req, 8);
  rs485.flush();
  delayMicroseconds(2000);
  enableRx();

  // Read response: [ID, 0x03, BYTE_COUNT, DATA..., CRC_LO, CRC_HI]
  const uint8_t expectedBytes = (uint8_t)(5 + regCount * 2);
  uint8_t resp[32];
  uint8_t bytesRead = 0;
  uint32_t startTime = millis();

  while ((millis() - startTime < READ_TIMEOUT_MS) && (bytesRead < expectedBytes) && (bytesRead < sizeof(resp))) {
    if (rs485.available()) {
      resp[bytesRead++] = rs485.read();
      startTime = millis();  // reset timeout on each byte
    }
  }

  if (bytesRead != expectedBytes) return false;
  if (resp[0] != id)  return false;
  if (resp[1] != 0x03) return false;
  if (resp[2] != (uint8_t)(regCount * 2)) return false;

  uint16_t recvCRC = (resp[bytesRead - 1] << 8) | resp[bytesRead - 2];
  uint16_t calcCRC = modbusCRC(resp, bytesRead - 2);
  if (recvCRC != calcCRC) return false;

  for (uint8_t i = 0; i < (uint8_t)(regCount * 2); i++) {
    dataOut[i] = resp[3 + i];
  }
  return true;
}

// Read encoder 32-bit absolute value from registers 0x0000~0x0001.
bool readEncoderValue32(uint8_t id, uint32_t &value32) {
  uint8_t data[4];
  if (!readHoldingRegisters(id, 0x0000, 2, data, sizeof(data))) return false;
  value32 = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
            ((uint32_t)data[2] << 8)  | ((uint32_t)data[3]);
  return true;
}

bool readEncoderSingleTurnCount(uint8_t id, uint16_t &count) {
  uint32_t value32 = 0;
  if (!readEncoderValue32(id, value32)) return false;
  // For this installation: 50 turns, 10-bit (1024 counts/turn).
  // Convert absolute multi-turn value to single-turn phase for angle transport.
  count = (uint16_t)(value32 % COUNTS_PER_REV);
  return true;
}

// ------------- Write register (Modbus 0x06) -------------
bool writeRegister(uint8_t slave, uint16_t reg, uint16_t val) {
  uint8_t tx[8];
  tx[0] = slave;
  tx[1] = 0x06;
  tx[2] = reg >> 8;
  tx[3] = reg & 0xFF;
  tx[4] = val >> 8;
  tx[5] = val & 0xFF;

  uint16_t crc = modbusCRC(tx, 6);
  tx[6] = crc & 0xFF;
  tx[7] = crc >> 8;

  while (rs485.available()) rs485.read();

  enableTx();
  delayMicroseconds(2000);
  rs485.write(tx, 8);
  rs485.flush();
  delayMicroseconds(2000);
  enableRx();

  // Read echoed reply
  uint8_t rx[16];
  uint8_t idx = 0;
  uint32_t start = millis();
  while ((millis() - start) < READ_TIMEOUT_MS && idx < sizeof(rx)) {
    if (rs485.available()) {
      rx[idx++] = rs485.read();
      start = millis();
    }
  }

  if (idx < 8) return false;

  uint16_t crcCalc = modbusCRC(rx, idx - 2);
  uint16_t crcRecv = (rx[idx - 1] << 8) | rx[idx - 2];
  if (crcCalc != crcRecv) return false;

  if (rx[0] != slave || rx[1] != 0x06 ||
      rx[2] != (reg >> 8) || rx[3] != (reg & 0xFF) ||
      rx[4] != (val >> 8) || rx[5] != (val & 0xFF)) {
    return false;
  }

  return true;
}

// ------------- Find any encoder on 1..127 ---------------
int findEncoderAnyId() {
  uint32_t dummy;
  for (uint8_t id = 1; id <= 127; id++) {
    if (readEncoderValue32(id, dummy)) {
      return id;
    }
  }
  return -1;
}

// ------------- TAG routine ------------------------------
bool performTag(uint8_t newId) {
  Serial.println();
  Serial.println(F("=== TAG MODE: Change Encoder ID ==="));
  Serial.print(F("Requested NEW ID = "));
  Serial.println(newId);

  if (newId < 1 || newId > 127) {
    Serial.println(F("ERROR: Invalid new ID (1..127)"));
    return false;
  }

  int oldId = findEncoderAnyId();
  if (oldId < 0) {
    Serial.println(F("ERROR: No encoder found on RS-485 (1..127)"));
    return false;
  }

  Serial.print(F("Found encoder at ID "));
  Serial.println(oldId);

  Serial.print(F("Writing new ID to reg 0x0004... "));
  if (!writeRegister((uint8_t)oldId, 0x0004, newId)) {
    Serial.println(F("FAILED"));
    return false;
  }
  Serial.println(F("OK"));

  delay(200);

  uint16_t checkRaw;
  if (readEncoderSingleTurnCount(newId, checkRaw)) {
    Serial.print(F("Verification OK at NEW ID "));
    Serial.print(newId);
    Serial.print(F(" (raw="));
    Serial.print(checkRaw);
    Serial.println(F(")"));
    Serial.println(F("SUCCESS: Encoder ID changed and verified."));
    return true;
  } else {
    Serial.println(F("WARNING: No reply from NEW ID. Try power-cycle & rescan."));
    return false;
  }
}

// ------------- ZERO routine (Modbus 0x06, reg 0x0008, val 0x0001) ----
bool setEncoderZero(uint8_t encoderId) {
  Serial.println();
  Serial.println(F("=== ZERO MODE: Set current position as encoder zero ==="));
  Serial.print(F("Target encoder ID = "));
  Serial.println(encoderId);

  uint16_t beforeRaw = 0;
  if (readEncoderSingleTurnCount(encoderId, beforeRaw)) {
    Serial.print(F("Before ZERO raw="));
    Serial.println(beforeRaw);
  } else {
    Serial.println(F("WARNING: Could not read encoder before ZERO"));
  }

  Serial.print(F("Writing reg 0x0008 = 0x0001 ... "));
  if (!writeRegister(encoderId, 0x0008, 0x0001)) {
    Serial.println(F("FAILED"));
    return false;
  }
  Serial.println(F("OK"));

  // Let encoder commit the new zero internally
  delay(150);

  uint16_t afterRaw = 0;
  bool sawNearZero = false;
  for (uint8_t i = 0; i < 6; i++) {
    if (readEncoderSingleTurnCount(encoderId, afterRaw)) {
      uint16_t wrapped = afterRaw % COUNTS_PER_REV;
      // Accept values near 0 or near full-scale wrap.
      if (wrapped <= 6 || wrapped >= (COUNTS_PER_REV - 6)) {
        sawNearZero = true;
        break;
      }
    }
    delay(25);
  }
  if (sawNearZero) {
    Serial.print(F("After ZERO raw="));
    Serial.println(afterRaw);
  } else {
    Serial.print(F("WARNING: ZERO verify not near 0, last raw="));
    Serial.println(afterRaw);
    return false;
  }

  // Refresh angles immediately so Pico sees updated value on next read
  uint8_t idx = encoderId - 1;
  if (idx < ENCODER_COUNT && readEncoderSingleTurnCount(encoderId, afterRaw)) {
    float deg = (float)(afterRaw % COUNTS_PER_REV) * (360.0f / (COUNTS_PER_REV - 1));
    angles[idx] = deg;
  }

  Serial.println(F("SUCCESS: Encoder zero command sent."));
  return true;
}

// ------------- Normal mode: update angles ----------------
void updateAngles() {
  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    uint8_t  encoderID = i + 1;
    uint16_t raw;

    if (readEncoderSingleTurnCount(encoderID, raw)) {
      float deg = (float)(raw % COUNTS_PER_REV) * (360.0f / (COUNTS_PER_REV - 1));
      angles[i] = deg;
    } else {
      angles[i] = -1.0f;   // OFF / not responding
    }
  }
}

// ------------- I2C handlers ------------------------------
void onI2CRequest() {
  // Keep the existing working protocol:
  // Pico reads exactly 16 bytes = 4 floats.
  Wire.write((uint8_t *)angles, sizeof(angles));
}

// Commands from Pico:
//   'T' <newID>           -> change encoder ID
//   'Z' <encoderIndex>    -> zero request for encoder index 0..3 (NOT encoder ID)
void onI2CReceive(int numBytes) {
  if (numBytes <= 0) return;

  char cmd = Wire.read();

  if (cmd == 'T' && numBytes >= 2) {
    uint8_t newId = Wire.read();
    if (newId >= 1 && newId <= 127) {
      g_tagNewId          = newId;
      g_tagRequestPending = true;
    }
  } else if (cmd == 'Z' && numBytes >= 2) {
    uint8_t encoderIndex = Wire.read();   // expected 0..3
    if (encoderIndex < ENCODER_COUNT) {
      g_zeroEncoderIndex   = encoderIndex;
      g_zeroRequestPending = true;
    }
  } else {
    while (Wire.available()) Wire.read();
  }
}

// ------------- Setup & loop ------------------------------
void setup() {
  pinMode(RS485_RE, OUTPUT);
  enableRx();

  // RS-485 serial
  rs485.begin(9600);

  // For debug messages
  Serial.begin(115200);

  // I2C slave to Pico
  Wire.begin(I2C_ADDR);
  Wire.onRequest(onI2CRequest);
  Wire.onReceive(onI2CReceive);

  Serial.println(F("Arduino encoder bridge started"));
  Serial.println(F("Mode: continuous query polling + Modbus ZERO support"));
}

void loop() {
  // 1) Handle pending TAG request (from I2C)
  bool doTag = false;
  uint8_t newId = 0;

  // 2) Handle pending ZERO request (from I2C)
  bool doZero = false;
  uint8_t zeroIndex = 0;

  noInterrupts();
  if (g_tagRequestPending) {
    doTag = true;
    newId = g_tagNewId;
    g_tagRequestPending = false;
  }
  if (g_zeroRequestPending) {
    doZero = true;
    zeroIndex = g_zeroEncoderIndex;
    g_zeroRequestPending = false;
  }
  interrupts();

  if (doTag) {
    performTag(newId);
    updateAngles();
  }

  if (doZero) {
    uint8_t encoderId = zeroIndex + 1;   // Arduino converts index 0..3 -> Modbus encoder ID 1..4
    bool ok = setEncoderZero(encoderId);

    noInterrupts();
    g_lastZeroOk = ok;
    g_lastZeroEncoderId = encoderId;
    interrupts();

    // Refresh angle cache after zero command
    updateAngles();
  }

  // 3) Normal mode: continuously update angles fast, no protocol changes
  updateAngles();

  // Keep polling fast so encoders remain in active queried state (green blink)
  delay(10);
}
