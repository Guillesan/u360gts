#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/uart.h"

#include "platform.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_usb_vcp.h"
#include "drivers/serial_softserial.h"

extern void esp32_usb_begin(void);
extern uint8_t esp32_usb_available(void);
extern uint8_t esp32_usb_read(void);
extern void esp32_usb_write(uint8_t ch);
// Wi-Fi CLI (TCP port 23) in wifi_manager.cpp
extern uint8_t esp32_tcp_available(void);
extern uint8_t esp32_tcp_read(void);
extern void esp32_tcp_write(uint8_t ch);
extern void esp32_usb_print(const char *str);
extern void esp32_udp_out_write(uint8_t ch);
extern uint8_t cliMode;

// ============================================================================
// USB VCP (via usb_cdc_bridge.cpp)
// ============================================================================
static vcpPort_t vcpPort;
static bool vcpInitialized = false;

static void vcpSetBaudRate(serialPort_t *instance, uint32_t baudRate) { (void)instance; (void)baudRate; }
static void vcpSetMode(serialPort_t *instance, portMode_t mode) { (void)instance; (void)mode; }
static bool isVcpTransmitBufferEmpty(serialPort_t *instance) { (void)instance; return true; }
static uint8_t vcpTotalTxBytesFree(serialPort_t *instance) { (void)instance; return 255; }

uint8_t usbVcpAvailable(serialPort_t *instance)
{
    (void)instance;
    return esp32_usb_available();
}

uint8_t usbVcpRead(serialPort_t *instance)
{
    (void)instance;
    return esp32_usb_read();
}

void usbVcpWrite(serialPort_t *instance, uint8_t ch)
{
    (void)instance;
    esp32_usb_write(ch);
}

void usbPrintStr(const char *str)
{
    esp32_usb_print(str);
}

static const struct serialPortVTable usbVTable = {
    .serialWrite = usbVcpWrite,
    .serialTotalRxWaiting = usbVcpAvailable,
    .serialTotalTxFree = vcpTotalTxBytesFree,
    .serialRead = usbVcpRead,
    .serialSetBaudRate = vcpSetBaudRate,
    .isSerialTransmitBufferEmpty = isVcpTransmitBufferEmpty,
    .setMode = vcpSetMode,
};

serialPort_t *usbVcpOpen(void)
{
    if (!vcpInitialized) {
        esp32_usb_begin();
        vcpInitialized = true;
    }
    vcpPort.port.vTable = &usbVTable;
    return &vcpPort.port;
}

// ============================================================================
// Hardware UART1 & UART2 (ESP-IDF driver/uart.h)
// ============================================================================
typedef struct {
    serialPort_t port;
    uart_port_t uartNum;
    bool initialized;
    bool isUdp;      // virtual USART3 -> Wi-Fi UDP broadcast
} espUartPort_t;

static espUartPort_t espUarts[3];

#define UDP_TLM_RING_SIZE 2048
static uint8_t udpRxBuf[UDP_TLM_RING_SIZE];
static volatile uint16_t udpRxHead = 0;
static volatile uint16_t udpRxTail = 0;

static uint16_t udp_ring_count(void)
{
    uint16_t h = udpRxHead;
    uint16_t t = udpRxTail;
    return (uint16_t)((h - t) & (UDP_TLM_RING_SIZE - 1));
}

void esp32_udp_telemetry_push(const uint8_t *data, size_t len)
{
    if (!data || len == 0) return;
    if (cliMode) return; // keep CLI input clean while configuring
    for (size_t i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((udpRxHead + 1) & (UDP_TLM_RING_SIZE - 1));
        if (next == udpRxTail) {
            break; // Ring full
        }
        udpRxBuf[udpRxHead] = data[i];
        udpRxHead = next;
    }
}

static int getUartIndex(USART_TypeDef *USARTx)
{
    if (USARTx == USART1) return 0;
    if (USARTx == USART2) return 1;
    if (USARTx == USART3) return 2;
    return -1;
}

static uart_port_t getEspUartNum(int idx)
{
    return (idx == 0) ? UART_NUM_1 : UART_NUM_2;
}

void uartWrite(serialPort_t *instance, uint8_t ch)
{
    espUartPort_t *u = (espUartPort_t *)instance;
    if (!u || !u->initialized) return;
    if (u->isUdp) {
        esp32_udp_out_write(ch);
        return;
    }
    uart_write_bytes(u->uartNum, (const char *)&ch, 1);
    if (u->uartNum == UART_NUM_1) {
        // Mirror tracker port (CLI / configurator / printf) on USB-C and Wi-Fi CLI
        esp32_usb_write(ch);
        esp32_tcp_write(ch);
    }
}

uint8_t uartTotalRxBytesWaiting(serialPort_t *instance)
{
    espUartPort_t *u = (espUartPort_t *)instance;
    if (!u || !u->initialized || u->isUdp) return 0;
    size_t len = 0;
    uart_get_buffered_data_len(u->uartNum, &len);
    if (u->uartNum == UART_NUM_1) {
        len += esp32_usb_available();
        len += esp32_tcp_available();
        len += udp_ring_count();
    }
    return (len > 255) ? 255 : (uint8_t)len;
}

uint8_t uartTotalTxBytesFree(serialPort_t *instance)
{
    (void)instance;
    return 255;
}

uint8_t uartRead(serialPort_t *instance)
{
    espUartPort_t *u = (espUartPort_t *)instance;
    if (!u || !u->initialized || u->isUdp) return 0;
    if (u->uartNum == UART_NUM_1) {
        // USB-C input first so CLI commands ('RRR', set, save...) arrive contiguous
        if (esp32_usb_available()) {
            return esp32_usb_read();
        }
        if (esp32_tcp_available()) {
            return esp32_tcp_read();
        }
        if (udpRxHead != udpRxTail) {
            uint8_t ch = udpRxBuf[udpRxTail];
            udpRxTail = (uint16_t)((udpRxTail + 1) & (UDP_TLM_RING_SIZE - 1));
            return ch;
        }
    }
    uint8_t ch = 0;
    uart_read_bytes(u->uartNum, &ch, 1, 0);
    return ch;
}

void uartSetBaudRate(serialPort_t *instance, uint32_t baudRate)
{
    espUartPort_t *u = (espUartPort_t *)instance;
    if (!u || !u->initialized || u->isUdp) return;
    uart_set_baudrate(u->uartNum, baudRate);
}

bool isUartTransmitBufferEmpty(serialPort_t *instance)
{
    (void)instance;
    return true;
}

static void espUartSetMode(serialPort_t *instance, portMode_t mode)
{
    (void)instance;
    (void)mode;
}

static const struct serialPortVTable uartVTable = {
    .serialWrite = uartWrite,
    .serialTotalRxWaiting = uartTotalRxBytesWaiting,
    .serialTotalTxFree = uartTotalTxBytesFree,
    .serialRead = uartRead,
    .serialSetBaudRate = uartSetBaudRate,
    .isSerialTransmitBufferEmpty = isUartTransmitBufferEmpty,
    .setMode = espUartSetMode,
};

serialPort_t *uartOpen(USART_TypeDef *USARTx, serialReceiveCallbackPtr callback, uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    int idx = getUartIndex(USARTx);
    if (idx < 0) return NULL;

    espUartPort_t *u = &espUarts[idx];

    if (idx == 2) {
        // Virtual USART3: no hardware, output goes to Wi-Fi UDP broadcast
        u->isUdp = true;
        u->uartNum = UART_NUM_MAX;
        u->initialized = true;
        u->port.vTable = &uartVTable;
        u->port.callback = callback;
        u->port.mode = mode;
        u->port.baudRate = baudRate;
        u->port.options = options;
        return &u->port;
    }

    uart_port_t num = getEspUartNum(idx);
    u->isUdp = false;

    if (u->initialized) {
        uart_driver_delete(num);
        u->initialized = false;
    }

    uart_config_t cfg = {
        .baud_rate = (int)baudRate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = (options & SERIAL_STOPBITS_2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(num, 1024, 512, 0, NULL, 0);
    uart_param_config(num, &cfg);

    int txPin = (idx == 0) ? UART1_TX_PIN : UART2_TX_PIN;
    int rxPin = (idx == 0) ? UART1_RX_PIN : UART2_RX_PIN;
    uart_set_pin(num, txPin, rxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    if (options & SERIAL_INVERTED) {
        uart_set_line_inverse(num, UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV);
    } else {
        uart_set_line_inverse(num, UART_SIGNAL_INV_DISABLE);
    }

    u->uartNum = num;
    u->initialized = true;
    u->port.vTable = &uartVTable;
    u->port.callback = callback;
    u->port.mode = mode;
    u->port.baudRate = baudRate;
    u->port.options = options;

    return &u->port;
}

serialPort_t *openSoftSerial(softSerialPortIndex_e portIndex, serialReceiveCallbackPtr callback, uint32_t baud, portOptions_t options)
{
    (void)portIndex; (void)callback; (void)baud; (void)options;
    return NULL;
}
