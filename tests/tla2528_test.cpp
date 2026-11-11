#include <assert.h>

#include "sensor/tla2528.hpp"

namespace
{
I2CCallback registered_callback = nullptr;
uint16_t responding_address = 0;
uint16_t received_address = 0;
uint8_t *receive_buffer = nullptr;
unsigned receive_calls = 0;
HAL_StatusTypeDef registration_status = HAL_OK;
}  // namespace

HAL_StatusTypeDef HAL_I2C_RegisterCallback(I2C_HandleTypeDef *,
                                           HAL_I2C_CallbackIDTypeDef id,
                                           I2CCallback callback)
{
    assert(id == HAL_I2C_MASTER_RX_COMPLETE_CB_ID);
    if (registration_status == HAL_OK)
        registered_callback = callback;
    return registration_status;
}

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *, uint16_t address, uint32_t trials, uint32_t timeout)
{
    assert(trials == 5 && timeout == 10);
    return address == responding_address ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_Master_Receive_DMA(I2C_HandleTypeDef *,
                                            uint16_t address,
                                            uint8_t *data,
                                            uint16_t size)
{
    assert(size == 16);
    received_address = address;
    receive_buffer = data;
    ++receive_calls;
    return HAL_OK;
}

HAL_I2C_StateTypeDef HAL_I2C_GetState(I2C_HandleTypeDef *hi2c) { return hi2c->state; }
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *hi2c) { return hi2c->error; }

int main()
{
    I2C_HandleTypeDef missing_dma{nullptr, HAL_I2C_STATE_READY, 0};
    Hardware::TLA2528 invalid(&missing_dma);
    assert(invalid.init() == HAL_ERROR);

    int dma = 0;
    I2C_HandleTypeDef handle{&dma, HAL_I2C_STATE_READY, 0};
    Hardware::TLA2528 sensor(&handle);
    registration_status = HAL_ERROR;
    assert(sensor.init() == HAL_ERROR);
    assert(registered_callback == nullptr);
    registration_status = HAL_OK;
    assert(sensor.init() == HAL_OK);
    assert(registered_callback != nullptr);

    Hardware::TLA2528 other(&handle);
    assert(other.init() == HAL_BUSY);
    assert(sensor.startDMA() == HAL_ERROR);
    assert(receive_calls == 0);

    responding_address = 0x13 << 1;
    assert(sensor.startDMA() == HAL_OK);
    assert(received_address == responding_address && receive_calls == 1);
    for (unsigned i = 0; i < 8; ++i)
    {
        receive_buffer[2 * i] = static_cast<uint8_t>(i + 1);
        receive_buffer[2 * i + 1] = 0xA0;
    }

    I2C_HandleTypeDef unrelated{&dma, HAL_I2C_STATE_READY, 0};
    registered_callback(&unrelated);
    assert(sensor.channel_data_[0] == 0);
    registered_callback(&handle);
    for (unsigned i = 0; i < 8; ++i)
        assert(sensor.channel_data_[i] == ((i + 1) << 4 | 0xA));
    assert(receive_calls == 1);

    assert(sensor.isReady());
    handle.state = HAL_I2C_STATE_BUSY;
    assert(!sensor.isReady());
    assert(!sensor.hasError());
    handle.error = 1;
    assert(sensor.hasError());
}
