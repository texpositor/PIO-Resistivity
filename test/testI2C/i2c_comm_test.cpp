/*
 * I2C communication test: INA228 (0x40) + ADS1115 (0x48)
 *
 * Uses raw Wire register access only (no driver libraries), so a failure here
 * means a bus / wiring / address problem, not a library problem.
 *
 * Build & run:
 *   pio run -e i2c_comm_test -t upload -t monitor
 *
 * Serial commands after the first run:
 *   r  re-run the full test
 *   c  toggle continuous mode (re-runs every second; useful while wiggling cables)
 *   1  toggle relay CH1 (refused while PWR is on)
 *   p  toggle PWR relay (HV on/off)
 *   x  all relays off
 *
 * To find which chip drops out under load: 'c', then '1', then 'p' and watch.
 */
#include <Arduino.h>
#include <Wire.h>

// ---- Bus config (matches main.cpp) ----
#define I2C_SDA 21
#define I2C_SCL 22
#define I2C_CLOCK_HZ 100000

// ---- INA228 ----
#define INA228_ADDR          0x40
#define INA228_REG_SHUNT_CAL 0x02   // 16-bit, bits 14:0 R/W
#define INA228_REG_VBUS      0x05   // 24-bit
#define INA228_REG_DIETEMP   0x06   // 16-bit
#define INA228_REG_MFR_ID    0x3E   // expect 0x5449 ("TI")
#define INA228_REG_DEVICE_ID 0x3F   // bits 15:4 expect 0x228
#define INA228_MFR_ID        0x5449
#define INA228_DIE_ID        0x228

// ---- ADS1115 ----
#define ADS1115_ADDR         0x48
#define ADS_REG_CONVERSION   0x00
#define ADS_REG_CONFIG       0x01
#define ADS_REG_LO_THRESH    0x02   // 16-bit R/W
// Single-shot, AIN0-AIN1 differential, ±2.048 V, 128 SPS, comparator off.
// Bit 15 (OS) = 1 starts a conversion.
#define ADS_CONFIG_START     0x8583

// ---- Relays (match main.cpp) ----
#define RELAY_CH1  32   // active LOW
#define RELAY_PWR  4    // active HIGH
#define RELAY_CNG  5    // active HIGH
static bool ch1On = false;
static bool pwrOn = false;

static void setCh1(bool on) { ch1On = on; digitalWrite(RELAY_CH1, on ? LOW : HIGH); }
static void setPwr(bool on) { pwrOn = on; digitalWrite(RELAY_PWR, on ? HIGH : LOW); }

// Number of repeated ID reads in the reliability step
#define STRESS_READS 200

static int passCount = 0;
static int failCount = 0;
static bool continuous = false;

// ===== Helpers =====
static void report(bool ok, const char *name, const char *fmt = nullptr, ...) {
    Serial.printf("  [%s] %s", ok ? "PASS" : "FAIL", name);
    if (fmt) {
        char buf[128];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        Serial.printf(" - %s", buf);
    }
    Serial.println();
    ok ? passCount++ : failCount++;
}

static bool ping(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

// Read `len` bytes (MSB first) from register `reg`. Returns false on any bus error.
static bool readReg(uint8_t addr, uint8_t reg, uint8_t len, uint32_t &out) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, len) != len) return false;
    out = 0;
    for (uint8_t i = 0; i < len; i++) out = (out << 8) | Wire.read();
    return true;
}

static bool readReg16(uint8_t addr, uint8_t reg, uint16_t &out) {
    uint32_t v;
    if (!readReg(addr, reg, 2, v)) return false;
    out = (uint16_t)v;
    return true;
}

static bool writeReg16(uint8_t addr, uint8_t reg, uint16_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val >> 8);
    Wire.write(val & 0xFF);
    return Wire.endTransmission() == 0;
}

// Write a pattern to a R/W register, read it back, then restore the original value.
static bool writeReadback(uint8_t addr, uint8_t reg, uint16_t pattern, uint16_t mask,
                          uint16_t &readBack) {
    uint16_t original;
    if (!readReg16(addr, reg, original)) return false;
    bool ok = writeReg16(addr, reg, pattern) &&
              readReg16(addr, reg, readBack) &&
              ((readBack & mask) == (pattern & mask));
    writeReg16(addr, reg, original);
    return ok;
}

// ===== Test steps =====
static void checkBusIdle() {
    Serial.println("\n-- Bus idle check --");
    // Before Wire takes the pins, both lines should be pulled HIGH by the pull-ups.
    pinMode(I2C_SDA, INPUT);
    pinMode(I2C_SCL, INPUT);
    delay(2);
    bool sda = digitalRead(I2C_SDA);
    bool scl = digitalRead(I2C_SCL);
    report(sda && scl, "SDA/SCL idle high",
           "SDA=%d SCL=%d%s", sda, scl,
           (sda && scl) ? "" : " (missing pull-ups or line shorted/held low)");
}

static void scanBus() {
    Serial.println("\n-- Bus scan --");
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (ping(a)) {
            Serial.printf("  device at 0x%02X%s\n", a,
                          a == INA228_ADDR ? "  (INA228)" :
                          a == ADS1115_ADDR ? "  (ADS1115)" : "");
            found++;
        }
    }
    if (found == 0) Serial.println("  no devices found");
}

static bool testINA228() {
    Serial.println("\n-- INA228 @ 0x40 --");
    bool acked = ping(INA228_ADDR);
    report(acked, "ACK");
    if (!acked) return false;

    uint16_t mfr = 0, dev = 0;
    bool ok = readReg16(INA228_ADDR, INA228_REG_MFR_ID, mfr);
    report(ok && mfr == INA228_MFR_ID, "Manufacturer ID", "0x%04X (expect 0x%04X)", mfr, INA228_MFR_ID);

    ok = readReg16(INA228_ADDR, INA228_REG_DEVICE_ID, dev);
    report(ok && (dev >> 4) == INA228_DIE_ID, "Device ID", "0x%04X (die 0x%03X, rev %d; expect die 0x%03X)",
           dev, dev >> 4, dev & 0xF, INA228_DIE_ID);

    uint16_t rb = 0;
    ok = writeReadback(INA228_ADDR, INA228_REG_SHUNT_CAL, 0x2A5A, 0x7FFF, rb);
    report(ok, "SHUNT_CAL write/readback", "wrote 0x2A5A, read 0x%04X", rb);

    uint16_t rawT = 0;
    ok = readReg16(INA228_ADDR, INA228_REG_DIETEMP, rawT);
    float tempC = (int16_t)rawT * 7.8125e-3f;
    report(ok && tempC > -40.0f && tempC < 125.0f, "Die temperature", "%.2f C", tempC);

    uint32_t rawV = 0;
    ok = readReg(INA228_ADDR, INA228_REG_VBUS, 3, rawV);
    float vbus = (rawV >> 4) * 195.3125e-6f;
    report(ok, "Bus voltage read", "%.4f V", vbus);
    return true;
}

static bool testADS1115() {
    Serial.println("\n-- ADS1115 @ 0x48 --");
    bool acked = ping(ADS1115_ADDR);
    report(acked, "ACK");
    if (!acked) return false;

    uint16_t cfg = 0;
    bool ok = readReg16(ADS1115_ADDR, ADS_REG_CONFIG, cfg);
    report(ok, "Config register read", "0x%04X (power-on default 0x8583)", cfg);

    uint16_t rb = 0;
    ok = writeReadback(ADS1115_ADDR, ADS_REG_LO_THRESH, 0x1234, 0xFFFF, rb);
    report(ok, "LO_THRESH write/readback", "wrote 0x1234, read 0x%04X", rb);

    // Trigger a single-shot conversion and wait for OS bit to go high (done).
    ok = writeReg16(ADS1115_ADDR, ADS_REG_CONFIG, ADS_CONFIG_START);
    uint32_t t0 = millis();
    bool done = false;
    while (ok && millis() - t0 < 50) {
        if (readReg16(ADS1115_ADDR, ADS_REG_CONFIG, cfg) && (cfg & 0x8000)) { done = true; break; }
        delay(1);
    }
    uint16_t raw = 0;
    if (done) done = readReg16(ADS1115_ADDR, ADS_REG_CONVERSION, raw);
    float volts = (int16_t)raw * (2.048f / 32768.0f);
    report(done, "Single-shot conversion (A0-A1)", done ? "%d counts = %.5f V in %lu ms" : "timed out",
           (int16_t)raw, volts, millis() - t0);
    return true;
}

// Hammer the ID registers to catch marginal wiring (intermittent NACKs / corrupt bytes).
static void stressTest(bool inaPresent, bool adsPresent) {
    Serial.printf("\n-- Reliability: %d reads per device --\n", STRESS_READS);
    if (inaPresent) {
        int errors = 0;
        for (int i = 0; i < STRESS_READS; i++) {
            uint16_t v;
            if (!readReg16(INA228_ADDR, INA228_REG_MFR_ID, v) || v != INA228_MFR_ID) errors++;
        }
        report(errors == 0, "INA228 repeated reads", "%d/%d errors", errors, STRESS_READS);
    }
    if (adsPresent) {
        // LO_THRESH holds a known value; set it, hammer it, restore it.
        uint16_t original = 0;
        readReg16(ADS1115_ADDR, ADS_REG_LO_THRESH, original);
        writeReg16(ADS1115_ADDR, ADS_REG_LO_THRESH, 0x5AA5);
        int errors = 0;
        for (int i = 0; i < STRESS_READS; i++) {
            uint16_t v;
            if (!readReg16(ADS1115_ADDR, ADS_REG_LO_THRESH, v) || v != 0x5AA5) errors++;
        }
        writeReg16(ADS1115_ADDR, ADS_REG_LO_THRESH, original);
        report(errors == 0, "ADS1115 repeated reads", "%d/%d errors", errors, STRESS_READS);
    }
}

static void runAll() {
    passCount = failCount = 0;
    Serial.println("\n========== I2C COMMUNICATION TEST ==========");
    Serial.printf("Relays: CH1 %s, PWR %s\n", ch1On ? "ON" : "off", pwrOn ? "ON" : "off");

    Wire.end();
    checkBusIdle();
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(50);

    scanBus();
    bool ina = testINA228();
    bool ads = testADS1115();
    stressTest(ina, ads);

    Serial.println("\n============================================");
    Serial.printf("RESULT: %s  (%d passed, %d failed)\n",
                  failCount == 0 ? "ALL PASS" : "FAILURES", passCount, failCount);
    Serial.println("============================================");
    Serial.println("'r' re-run | 'c' continuous | '1' CH1 | 'p' PWR | 'x' all off");
}

void setup() {
    // Relays off first thing
    pinMode(RELAY_CH1, OUTPUT);
    pinMode(RELAY_PWR, OUTPUT);
    pinMode(RELAY_CNG, OUTPUT);
    setCh1(false);
    setPwr(false);
    digitalWrite(RELAY_CNG, LOW);

    Serial.begin(115200);
    delay(1000);
    runAll();
}

void loop() {
    if (Serial.available()) {
        char ch = Serial.read();
        if (ch == 'r') runAll();
        if (ch == 'c') {
            continuous = !continuous;
            Serial.printf("Continuous mode %s\n", continuous ? "ON" : "OFF");
        }
        if (ch == '1') {
            if (pwrOn) {
                Serial.println("Turn PWR off ('p') before switching CH1");
            } else {
                setCh1(!ch1On);
                Serial.printf("CH1 %s\n", ch1On ? "ON" : "off");
            }
        }
        if (ch == 'p') {
            setPwr(!pwrOn);
            Serial.printf("PWR %s\n", pwrOn ? "ON" : "off");
        }
        if (ch == 'x') {
            setPwr(false);
            delay(200);
            setCh1(false);
            Serial.println("All relays off");
        }
    }
    if (continuous) {
        runAll();
        delay(1000);
    }
}
