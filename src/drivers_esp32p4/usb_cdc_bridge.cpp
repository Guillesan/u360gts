#include <Arduino.h>

// Guition JC4880P443: depending on which USB-C the user plugs in, the PC sees
// either the ESP32-P4 USB-Serial/JTAG (Serial = HWCDC, ARDUINO_USB_MODE=1) or
// the USB-UART bridge wired to UART0 (Serial0). The tracker CLI is mirrored
// to both so it works on whichever port is connected.

extern "C" {
void esp32_usb_begin(void) {
    Serial.begin(115200);
    Serial0.begin(115200);
}
uint8_t esp32_usb_available(void) {
    int a = Serial.available() + Serial0.available();
    return (a > 255) ? 255 : (uint8_t)a;
}
uint8_t esp32_usb_read(void) {
    int c = -1;
    if (Serial.available()) c = Serial.read();
    else if (Serial0.available()) c = Serial0.read();
    return (c < 0) ? 0 : (uint8_t)c;
}
void esp32_usb_write(uint8_t ch) {
    // HWCDC only when a host has the port open, so writes never block
    Serial.write(ch); // non-blocking (setTxTimeoutMs(0))
    Serial0.write(ch);
}
void esp32_usb_print(const char *str) {
    if (!str) return;
    Serial.print(str);
    Serial0.print(str);
}
}
