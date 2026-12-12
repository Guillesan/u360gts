#include <Arduino.h>

extern "C" {
void esp32_usb_begin(void) {
    Serial.begin(115200);
}
uint8_t esp32_usb_available(void) {
    int a = Serial.available();
    return (a > 255) ? 255 : (uint8_t)a;
}
uint8_t esp32_usb_read(void) {
    int c = Serial.read();
    return (c < 0) ? 0 : (uint8_t)c;
}
void esp32_usb_write(uint8_t ch) {
    // Only when a host has the CDC port open, so writes never block
    Serial.write(ch); // non-blocking (setTxTimeoutMs(0))
}
void esp32_usb_print(const char *str) {
    if (str) Serial.print(str);
}
}
