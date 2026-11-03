#pragma once

#include <cstdint>

/**
 * Abstract register-oriented I2C bus.
 *
 * Implementations decide how the transfer is done (blocking HAL, DMA +
 * semaphore, mutex-guarded shared bus under FreeRTOS, ...). The driver only
 * needs 16-bit register index, big-endian on the wire, auto-increment bursts.
 */
class I2cBus {
public:
    /** @param addr7 7-bit slave address. @return true on ACK/success. */
    virtual bool writeReg(uint8_t addr7, uint16_t reg, const uint8_t* data, uint16_t len) = 0;
    virtual bool readReg(uint8_t addr7, uint16_t reg, uint8_t* data, uint16_t len) = 0;

protected:
    ~I2cBus() = default;  // non-virtual: objects are never deleted through this interface
};
