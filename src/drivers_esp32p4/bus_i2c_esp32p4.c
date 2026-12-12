#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "platform.h"
#include "drivers/bus_i2c.h"

#include "driver/i2c_master.h"
#include "esp_err.h"

static i2c_master_bus_handle_t ext_i2c_bus = NULL;
static uint16_t i2cErrorCount = 0;
static int i2cLastErr = 0;
static uint32_t i2cFreqHz = 50000;

typedef struct {
    uint8_t addr;
    i2c_master_dev_handle_t handle;
} i2c_dev_cache_t;

#define MAX_I2C_CACHED_DEVS 8
static i2c_dev_cache_t devCache[MAX_I2C_CACHED_DEVS];
static int devCacheCount = 0;

static i2c_master_dev_handle_t get_or_add_device(uint8_t addr7)
{
    if (!ext_i2c_bus) return NULL;
    for (int i = 0; i < devCacheCount; i++) {
        if (devCache[i].addr == addr7) {
            return devCache[i].handle;
        }
    }
    if (devCacheCount >= MAX_I2C_CACHED_DEVS) {
        return NULL;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr7,
        .scl_speed_hz = i2cFreqHz,
    };
    i2c_master_dev_handle_t handle = NULL;
    if (i2c_master_bus_add_device(ext_i2c_bus, &dev_cfg, &handle) != ESP_OK) {
        return NULL;
    }
    devCache[devCacheCount].addr = addr7;
    devCache[devCacheCount].handle = handle;
    devCacheCount++;
    return handle;
}

void i2cSetOverclock(uint8_t OverClock)
{
    i2cFreqHz = OverClock ? 400000 : 50000;
}

void i2cInit(I2CDevice index)
{
    (void)index;
    if (ext_i2c_bus != NULL) return;

#ifdef I2C_EXT_SDA_PIN
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = (gpio_num_t)I2C_EXT_SDA_PIN,
        .scl_io_num = (gpio_num_t)I2C_EXT_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {
            .enable_internal_pullup = true,
        },
    };
    if (i2c_new_master_bus(&bus_cfg, &ext_i2c_bus) != ESP_OK) {
        ext_i2c_bus = NULL;
        i2cErrorCount++;
    }
#endif
}

bool i2cWriteBuffer(uint8_t addr_, uint8_t reg_, uint8_t len_, uint8_t *data)
{
    i2c_master_dev_handle_t dev = get_or_add_device(addr_);
    if (!dev || len_ > 160) {
        i2cErrorCount++;
        return false;
    }
    uint8_t buf[161];
    buf[0] = reg_;
    if (len_ > 0 && data) {
        memcpy(&buf[1], data, len_);
    }
    esp_err_t err = i2c_master_transmit(dev, buf, (size_t)(len_ + 1), 50);
    i2cLastErr = (int)err;
    if (err != ESP_OK) {
        i2cErrorCount++;
        if (err == ESP_ERR_TIMEOUT && ext_i2c_bus) {
            i2c_master_bus_reset(ext_i2c_bus);
        }
        return false;
    }
    return true;
}

bool i2cWrite(uint8_t addr_, uint8_t reg, uint8_t data)
{
    return i2cWriteBuffer(addr_, reg, 1, &data);
}

bool i2cRead(uint8_t addr_, uint8_t reg, uint8_t len, uint8_t *buf)
{
    i2c_master_dev_handle_t dev = get_or_add_device(addr_);
    if (!dev || !buf || len == 0) {
        i2cErrorCount++;
        return false;
    }
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, buf, len, 50);
    i2cLastErr = (int)err;
    if (err != ESP_OK) {
        i2cErrorCount++;
        if (err == ESP_ERR_TIMEOUT && ext_i2c_bus) {
            i2c_master_bus_reset(ext_i2c_bus);
        }
        return false;
    }
    return true;
}

bool i2cReadStopStart(uint8_t addr_, uint8_t reg, uint8_t len, uint8_t *buf)
{
    i2c_master_dev_handle_t dev = get_or_add_device(addr_);
    if (!dev || !buf || len == 0) {
        i2cErrorCount++;
        return false;
    }
    esp_err_t err = i2c_master_transmit(dev, &reg, 1, 50);
    i2cLastErr = (int)err;
    if (err != ESP_OK) {
        i2cErrorCount++;
        if (err == ESP_ERR_TIMEOUT && ext_i2c_bus) {
            i2c_master_bus_reset(ext_i2c_bus);
        }
        return false;
    }
    err = i2c_master_receive(dev, buf, len, 50);
    i2cLastErr = (int)err;
    if (err != ESP_OK) {
        i2cErrorCount++;
        if (err == ESP_ERR_TIMEOUT && ext_i2c_bus) {
            i2c_master_bus_reset(ext_i2c_bus);
        }
        return false;
    }
    return true;
}

uint16_t i2cGetErrorCounter(void)
{
    return i2cErrorCount;
}

int i2cGetLastError(void)
{
    return i2cLastErr;
}

// Address-only probe (START + address + ACK + STOP), used by CLI i2c_scan
bool i2cProbe(uint8_t addr)
{
    if (!ext_i2c_bus) return false;
    return i2c_master_probe(ext_i2c_bus, addr, 20) == ESP_OK;
}
