#include "vl53l4cd.hpp"

namespace {

// Register map (subset of ST ULD vl53l4cd_api.h)
constexpr uint16_t REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND = 0x0008;
constexpr uint16_t REG_RANGE_OFFSET_MM                      = 0x001E;
constexpr uint16_t REG_INNER_OFFSET_MM                      = 0x0020;
constexpr uint16_t REG_OUTER_OFFSET_MM                      = 0x0022;
constexpr uint16_t REG_GPIO_HV_MUX_CTRL                     = 0x0030;
constexpr uint16_t REG_GPIO_TIO_HV_STATUS                   = 0x0031;
constexpr uint16_t REG_RANGE_CONFIG_A                       = 0x005E;
constexpr uint16_t REG_RANGE_CONFIG_B                       = 0x0061;
constexpr uint16_t REG_INTERMEASUREMENT_MS                  = 0x006C;
constexpr uint16_t REG_SYSTEM_INTERRUPT_CLEAR               = 0x0086;
constexpr uint16_t REG_SYSTEM_START                         = 0x0087;
constexpr uint16_t REG_RESULT_RANGE_STATUS                  = 0x0089;
constexpr uint16_t REG_RESULT_OSC_CALIBRATE_VAL             = 0x00DE;
constexpr uint16_t REG_FIRMWARE_SYSTEM_STATUS               = 0x00E5;
constexpr uint16_t REG_IDENTIFICATION_MODEL_ID              = 0x010F;
constexpr uint16_t REG_OSC_FREQUENCY                        = 0x0006;

constexpr uint8_t START_CONTINUOUS = 0x21;
constexpr uint8_t START_AUTONOMOUS = 0x40;  // also used for the one-shot VHV run
constexpr uint8_t STOP             = 0x80;  // ULD >= 1.1; the 2021 Arduino port wrote 0x00

constexpr uint32_t kTimeoutMs = 1000;
constexpr uint32_t kBootBusRetries = 10;

// Block result layout, read in one burst from REG_RESULT_RANGE_STATUS (0x89..0x97)
constexpr uint16_t kResultLen       = 15;
constexpr uint8_t  OFS_RANGE_STATUS = 0x89 - 0x89;
constexpr uint8_t  OFS_SPAD_NB      = 0x8C - 0x89;
constexpr uint8_t  OFS_SIGNAL_RATE  = 0x8E - 0x89;
constexpr uint8_t  OFS_AMBIENT_RATE = 0x90 - 0x89;
constexpr uint8_t  OFS_SIGMA        = 0x92 - 0x89;
constexpr uint8_t  OFS_DISTANCE     = 0x96 - 0x89;

// Default configuration written to 0x2D..0x87 (ST ULD).
constexpr uint8_t kConfigFirstReg = 0x2D;
constexpr uint8_t kDefaultConfig[] = {
    0x00, // 0x2d : 0x12 for fast mode plus (1 MHz I2C); bus runs at 100 kHz
    0x00, // 0x2e : I2C pulled up at 1.8V (bit0=1 for AVDD)
    0x00, // 0x2f : GPIO pulled up at 1.8V (bit0=1 for AVDD)
    0x11, // 0x30 : bit4 = 1 -> interrupt active low
    0x02, // 0x31 : bit1 = interrupt status, see isDataReady()
    0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, // 0x32..0x39
    0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0F, 0x00, // 0x3a..0x41
    0x00, 0x00, 0x00, 0x00,                         // 0x42..0x45
    0x20, // 0x46 : interrupt on new sample ready
    0x0b, 0x00, 0x00, 0x02, 0x14, 0x21, 0x00, 0x00, // 0x47..0x4e
    0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, // 0x4f..0x56
    0x38, 0xff, 0x01, 0x00, 0x08, 0x00, 0x00,       // 0x57..0x5d
    0x01, 0xcc, 0x07, 0x01, 0xf1, 0x05,             // 0x5e..0x63 : range config A/B
    0x00, 0xa0, // 0x64..0x65 : sigma threshold (mm, 14.2 format)
    0x00, 0x80, // 0x66..0x67 : min count rate (9.7 MCPS)
    0x08, 0x38, 0x00, 0x00,                         // 0x68..0x6b
    0x00, 0x00, 0x0f, 0x89, // 0x6c..0x6f : inter-measurement period
    0x00, 0x00,             // 0x70..0x71
    0x00, 0x00,             // 0x72..0x73 : distance threshold high
    0x00, 0x00,             // 0x74..0x75 : distance threshold low
    0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00, 0x00, // 0x76..0x7d
    0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, // 0x7e..0x85
    0x00, // 0x86 : clear interrupt
    0x00, // 0x87 : start ranging
};
static_assert(sizeof(kDefaultConfig) == 0x87 - 0x2D + 1, "default config must cover 0x2D..0x87");

// Raw RESULT__RANGE_STATUS -> user range status
constexpr uint8_t kStatusMap[24] = {
    255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
    9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12,
};

inline uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }

// Encode a timeout in macro periods into the sensor's (ms_byte << 8 | ls_byte) format.
uint16_t encodeTimeout(uint32_t budgetUsQ12, uint32_t macroPeriodUs, uint32_t vcselFactor)
{
    const uint32_t step = (macroPeriodUs * vcselFactor) >> 6;
    uint32_t ls = ((budgetUsQ12 + (step >> 1)) / step) - 1u;
    uint16_t ms = 0;
    while (ls & 0xFFFFFF00u) {
        ls >>= 1;
        ms++;
    }
    return static_cast<uint16_t>((ms << 8) | (ls & 0xFFu));
}

} // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

Vl53l4cd::Status Vl53l4cd::init()
{
    // Wait for firmware boot. The sensor may NACK for ~1.2 ms after power-up,
    // so a few bus errors are retried; a dead bus fails fast instead of
    // spinning (each failed HAL transfer burns its own timeout).
    uint8_t fw = 0;
    uint32_t t = 0, busErrors = 0;
    for (;;) {
        const Status s = rd8(REG_FIRMWARE_SYSTEM_STATUS, fw);
        if (s == Status::Ok && fw == 0x03) break;
        if (s != Status::Ok && ++busErrors > kBootBusRetries) return s;
        if (++t > kTimeoutMs) return Status::Timeout;
        delayMs_(1);
    }

    uint16_t id = 0;
    Status s = readModelId(id);
    if (s != Status::Ok) return s;
    if (id != kModelId) return Status::WrongId;

    // Byte-wise like the ULD; only runs once so speed does not matter.
    for (uint8_t i = 0; i < sizeof(kDefaultConfig); i++) {
        s = wr8(kConfigFirstReg + i, kDefaultConfig[i]);
        if (s != Status::Ok) return s;
    }

    // One-shot VHV (temperature) calibration
    if ((s = wr8(REG_SYSTEM_START, START_AUTONOMOUS)) != Status::Ok) return s;
    if ((s = waitDataReady(kTimeoutMs)) != Status::Ok) return s;
    if ((s = clearInterrupt()) != Status::Ok) return s;
    if ((s = stopRanging()) != Status::Ok) return s;

    if ((s = wr8(REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09)) != Status::Ok) return s;
    if ((s = wr8(0x000B, 0x00)) != Status::Ok) return s;
    if ((s = wr16(0x0024, 0x0500)) != Status::Ok) return s;

    return setRangeTiming(50, 0);
}

Vl53l4cd::Status Vl53l4cd::readModelId(uint16_t& id)
{
    return rd16(REG_IDENTIFICATION_MODEL_ID, id);
}

Vl53l4cd::Status Vl53l4cd::setRangeTiming(uint32_t timingBudgetMs, uint32_t interMeasurementMs)
{
    if (timingBudgetMs < 10 || timingBudgetMs > 200) return Status::InvalidArgument;
    if (interMeasurementMs != 0 && interMeasurementMs <= timingBudgetMs) return Status::InvalidArgument;

    uint16_t osc = 0;
    Status s = rd16(REG_OSC_FREQUENCY, osc);
    if (s != Status::Ok) return s;
    if (osc == 0) return Status::InvalidArgument;

    const uint32_t macroPeriodUs = (2304u * (0x40000000u / osc)) >> 6;
    uint32_t budgetUs = timingBudgetMs * 1000u;

    if (interMeasurementMs == 0) {
        // Continuous mode
        if ((s = wr32(REG_INTERMEASUREMENT_MS, 0)) != Status::Ok) return s;
        budgetUs -= 2500u;
    } else {
        // Autonomous low power mode: period is expressed in oscillator ticks (x1.055)
        uint16_t pll = 0;
        if ((s = rd16(REG_RESULT_OSC_CALIBRATE_VAL, pll)) != Status::Ok) return s;
        pll &= 0x3FF;
        const uint32_t period = static_cast<uint32_t>(
            (static_cast<uint64_t>(interMeasurementMs) * pll * 1055u) / 1000u);
        if ((s = wr32(REG_INTERMEASUREMENT_MS, period)) != Status::Ok) return s;
        budgetUs = (budgetUs - 4300u) / 2u;
    }

    const uint32_t budgetQ12 = budgetUs << 12;
    if ((s = wr16(REG_RANGE_CONFIG_A, encodeTimeout(budgetQ12, macroPeriodUs, 16))) != Status::Ok) return s;
    return wr16(REG_RANGE_CONFIG_B, encodeTimeout(budgetQ12, macroPeriodUs, 12));
}

Vl53l4cd::Status Vl53l4cd::setOffset(int16_t offsetMm)
{
    Status s = wr16(REG_RANGE_OFFSET_MM, static_cast<uint16_t>(offsetMm * 4));  // 11.2 format
    if (s != Status::Ok) return s;
    if ((s = wr16(REG_INNER_OFFSET_MM, 0)) != Status::Ok) return s;
    return wr16(REG_OUTER_OFFSET_MM, 0);
}

Vl53l4cd::Status Vl53l4cd::startRanging()
{
    uint32_t period = 0;
    Status s = rd32(REG_INTERMEASUREMENT_MS, period);
    if (s != Status::Ok) return s;

    if ((s = wr8(REG_SYSTEM_START, period == 0 ? START_CONTINUOUS : START_AUTONOMOUS)) != Status::Ok) return s;

    // First interrupt after start is a sync event; drop it.
    if ((s = waitDataReady(kTimeoutMs)) != Status::Ok) return s;
    return clearInterrupt();
}

Vl53l4cd::Status Vl53l4cd::stopRanging()
{
    return wr8(REG_SYSTEM_START, STOP);
}

Vl53l4cd::Status Vl53l4cd::isDataReady(bool& ready)
{
    uint8_t mux = 0, tio = 0;
    Status s = rd8(REG_GPIO_HV_MUX_CTRL, mux);
    if (s != Status::Ok) return s;
    if ((s = rd8(REG_GPIO_TIO_HV_STATUS, tio)) != Status::Ok) return s;

    // Bit4 of MUX_CTRL = 1 -> active low, so "ready" is TIO bit0 == 0
    const uint8_t activeLevel = (mux & 0x10) ? 0u : 1u;
    ready = (tio & 0x01) == activeLevel;
    return Status::Ok;
}

Vl53l4cd::Status Vl53l4cd::readResult(Result& out)
{
    uint8_t buf[kResultLen];
    if (!bus_.readReg(addr_, REG_RESULT_RANGE_STATUS, buf, kResultLen)) return Status::BusError;

    uint8_t raw = buf[OFS_RANGE_STATUS] & 0x1F;
    out.rangeStatus  = raw < sizeof(kStatusMap) ? kStatusMap[raw] : raw;
    out.numberOfSpad = be16(&buf[OFS_SPAD_NB]) / 256u;

    if (out.numberOfSpad == 0) {
        out.rangeStatus = RangeNone;
        return Status::Ok;
    }

    out.signalRateKcps     = static_cast<uint16_t>(be16(&buf[OFS_SIGNAL_RATE]) * 8u);
    out.ambientRateKcps    = static_cast<uint16_t>(be16(&buf[OFS_AMBIENT_RATE]) * 8u);
    out.sigmaMm            = be16(&buf[OFS_SIGMA]) / 4u;
    out.distanceMm         = be16(&buf[OFS_DISTANCE]);
    out.signalPerSpadKcps  = out.signalRateKcps / out.numberOfSpad;
    out.ambientPerSpadKcps = out.ambientRateKcps / out.numberOfSpad;
    return Status::Ok;
}

Vl53l4cd::Status Vl53l4cd::clearInterrupt()
{
    return wr8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

bool Vl53l4cd::poll(Result& out)
{
    bool ready = false;
    if (isDataReady(ready) != Status::Ok || !ready) return false;
    const bool ok = readResult(out) == Status::Ok;
    clearInterrupt();
    return ok;
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

Vl53l4cd::Status Vl53l4cd::waitDataReady(uint32_t timeoutMs)
{
    for (uint32_t t = 0; t <= timeoutMs; t++) {
        bool ready = false;
        Status s = isDataReady(ready);
        if (s != Status::Ok) return s;
        if (ready) return Status::Ok;
        delayMs_(1);
    }
    return Status::Timeout;
}

Vl53l4cd::Status Vl53l4cd::rd8(uint16_t reg, uint8_t& v)
{
    return bus_.readReg(addr_, reg, &v, 1) ? Status::Ok : Status::BusError;
}

Vl53l4cd::Status Vl53l4cd::rd16(uint16_t reg, uint16_t& v)
{
    uint8_t b[2];
    if (!bus_.readReg(addr_, reg, b, 2)) return Status::BusError;
    v = be16(b);
    return Status::Ok;
}

Vl53l4cd::Status Vl53l4cd::rd32(uint16_t reg, uint32_t& v)
{
    uint8_t b[4];
    if (!bus_.readReg(addr_, reg, b, 4)) return Status::BusError;
    v = (static_cast<uint32_t>(b[0]) << 24) | (static_cast<uint32_t>(b[1]) << 16)
      | (static_cast<uint32_t>(b[2]) << 8) | b[3];
    return Status::Ok;
}

Vl53l4cd::Status Vl53l4cd::wr8(uint16_t reg, uint8_t v)
{
    return bus_.writeReg(addr_, reg, &v, 1) ? Status::Ok : Status::BusError;
}

Vl53l4cd::Status Vl53l4cd::wr16(uint16_t reg, uint16_t v)
{
    const uint8_t b[2] = { static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v) };
    return bus_.writeReg(addr_, reg, b, 2) ? Status::Ok : Status::BusError;
}

Vl53l4cd::Status Vl53l4cd::wr32(uint16_t reg, uint32_t v)
{
    const uint8_t b[4] = { static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16),
                           static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v) };
    return bus_.writeReg(addr_, reg, b, 4) ? Status::Ok : Status::BusError;
}
