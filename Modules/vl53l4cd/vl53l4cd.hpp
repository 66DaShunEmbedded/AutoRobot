#pragma once

#include <cstdint>
#include "i2c_bus.hpp"

/**
 * Lightweight VL53L4CD driver (polling only, no INT / XSHUT GPIO).
 *
 * Ported from the ST ULD (vl53l4cd_api). No heap, no float, no exceptions.
 * All waiting goes through the injected delay function so it can be backed by
 * HAL_Delay() now and vTaskDelay() under FreeRTOS later.
 */
class Vl53l4cd {
public:
    using DelayMsFn = void (*)(uint32_t ms);

    static constexpr uint8_t  kDefaultAddr7 = 0x29;
    static constexpr uint16_t kModelId      = 0xEBAA;

    enum class Status : uint8_t {
        Ok = 0,
        BusError,
        Timeout,
        InvalidArgument,
        WrongId,
    };

    /** Range status after ST's remapping (0 = valid, 11..13 see UM2931). */
    enum RangeStatus : uint8_t {
        RangeValid           = 0,
        RangeSigmaWarn       = 1,  // sigma above threshold
        RangeSignalWarn      = 2,  // signal below threshold
        RangeBelowMin        = 3,  // target below min detection
        RangePhaseOutOfLimit = 4,
        RangeHwFail          = 5,
        RangeNoWrapCheck     = 6,  // valid, no wraparound check done
        RangeWrapAround      = 7,
        RangeProcessingFail  = 8,
        RangeXtalkSignalFail = 9,
        RangeSyncInterrupt   = 10, // first sample after start, ignore
        RangeNone            = 255, // unknown / no SPAD enabled
    };

    struct Result {
        uint8_t  rangeStatus;        // see RangeStatus
        uint16_t distanceMm;
        uint16_t sigmaMm;
        uint16_t signalRateKcps;
        uint16_t ambientRateKcps;
        uint16_t signalPerSpadKcps;
        uint16_t ambientPerSpadKcps;
        uint16_t numberOfSpad;
    };

    constexpr Vl53l4cd(I2cBus& bus, DelayMsFn delayMs, uint8_t addr7 = kDefaultAddr7)
        : bus_(bus), delayMs_(delayMs), addr_(addr7) {}

    /** Wait for boot, check model ID, load default config, run VHV, set 50 ms continuous. */
    Status init();

    Status readModelId(uint16_t& id);

    /**
     * @param timingBudgetMs     10..200 ms
     * @param interMeasurementMs 0 = continuous, otherwise must be > timingBudgetMs (autonomous low power)
     */
    Status setRangeTiming(uint32_t timingBudgetMs, uint32_t interMeasurementMs);

    /** Offset correction added to every distance (mm, signed). */
    Status setOffset(int16_t offsetMm);

    /** Start ranging; blocks until the first (sync) sample and discards it. */
    Status startRanging();
    Status stopRanging();

    Status isDataReady(bool& ready);
    Status readResult(Result& out);
    Status clearInterrupt();

    /** Non-blocking helper: if a sample is ready, read it and re-arm. @return true if `out` was updated. */
    bool poll(Result& out);

    uint8_t address() const { return addr_; }

private:
    Status waitDataReady(uint32_t timeoutMs);

    Status rd8(uint16_t reg, uint8_t& v);
    Status rd16(uint16_t reg, uint16_t& v);
    Status rd32(uint16_t reg, uint32_t& v);
    Status wr8(uint16_t reg, uint8_t v);
    Status wr16(uint16_t reg, uint16_t v);
    Status wr32(uint16_t reg, uint32_t v);

    I2cBus&   bus_;
    DelayMsFn delayMs_;
    uint8_t   addr_;
};
