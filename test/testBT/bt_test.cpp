/*
 * Minimal Bluetooth start-up test.
 *
 * Does nothing but start Bluetooth Classic SPP, so it isolates radio start-up
 * from the rest of the firmware. Run it powered from USB only, then from the
 * bench PSU, and compare.
 *
 * Build & run:
 *   pio run -e bt_test -t upload -t monitor
 */
#include <Arduino.h>
#include <BluetoothSerial.h>
#include <esp_system.h>

BluetoothSerial SerialBT;

static const char *resetReasonStr(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON (power-up or EN pin)";
        case ESP_RST_SW:        return "SW (esp_restart)";
        case ESP_RST_PANIC:     return "PANIC (exception)";
        case ESP_RST_INT_WDT:   return "INT_WDT (interrupt watchdog)";
        case ESP_RST_TASK_WDT:  return "TASK_WDT (task watchdog)";
        case ESP_RST_WDT:       return "WDT (other watchdog)";
        case ESP_RST_BROWNOUT:  return "BROWNOUT (supply dipped)";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        default:                return "OTHER";
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n===== BT START-UP TEST =====");
    Serial.printf("Last reset reason: %s\n", resetReasonStr(esp_reset_reason()));
    Serial.printf("Free heap before BT: %u bytes\n", ESP.getFreeHeap());
    Serial.println("Calling SerialBT.begin() ...");
    Serial.flush();

    uint32_t t0 = millis();
    bool ok = SerialBT.begin("ESP32_BT_Test");

    Serial.printf("SerialBT.begin() returned %s in %lu ms\n", ok ? "true" : "FALSE", millis() - t0);
    Serial.printf("Free heap after BT: %u bytes\n", ESP.getFreeHeap());
    Serial.println(ok ? "PASS: Bluetooth started. Pair with 'ESP32_BT_Test' to test echo."
                      : "FAIL: Bluetooth did not start.");
}

void loop() {
    static uint32_t last = 0;
    if (millis() - last >= 2000) {
        last = millis();
        Serial.printf("alive %lus, BT client %s\n", millis() / 1000,
                      SerialBT.hasClient() ? "connected" : "none");
    }
    // Echo BT -> USB serial and USB serial -> BT
    while (SerialBT.available()) Serial.write(SerialBT.read());
    while (Serial.available()) SerialBT.write(Serial.read());
}
