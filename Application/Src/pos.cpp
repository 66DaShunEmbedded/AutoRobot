#include "pos.hpp"

#include <math.h>

#include "mpu6500/mpu6500.hpp"
#include "stm32f1xx_hal.h"

Hardware::Mpu6500 mpu(Hardware::Mpu6500::Config{&hspi2,       // spi
                                                GPIOA,        // cs_port
                                                GPIO_PIN_10,  // cs_pin
                                                Hardware::Mpu6500::Gyro::DPS_2000,
                                                Hardware::Mpu6500::Accel::G_8});
static Position position;

float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float exInt = 0.0f, eyInt = 0.0f, ezInt = 0.0f;

float Kd = 0.0f;
float dt = 0.001f;

uint32_t calib_cnt = 0;
float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f;

TaskHandle_t posCalculateTaskHandle = NULL;
uint32_t lastTime                   = 0;
uint32_t deltaTime                  = 0;
static constexpr float kAlpha       = 0.999f;

void calculatePosition()
{
    // 1. 上电前 500ms 自动采集并扣除陀螺仪静态零偏 (请保持小车静止)
    if (calib_cnt < 200)
    {
        gyro_bias_x += mpu.feedback.gyro_x * 0.005f;
        gyro_bias_y += mpu.feedback.gyro_y * 0.005f;
        gyro_bias_z += mpu.feedback.gyro_z * 0.005f;
        calib_cnt++;
        return;
    }

    float ay = mpu.feedback.accel_y;
    float az = mpu.feedback.accel_z;

    // 2. 提取去零偏后的纯净角速度 (rad/s)
    float gx = mpu.feedback.gyro_x - gyro_bias_x;
    float gy = mpu.feedback.gyro_y - gyro_bias_y;
    float gz = mpu.feedback.gyro_z - gyro_bias_z;

    if (fabsf(gz) < 0.005f)
        gz = 0.0f;

    position.gyro_x = gx;
    position.gyro_y = gy;
    position.gyro_z = gz;

    float accel_pitch           = atan2f(ay, az);
    static bool is_angle_inited = false;
    if (!is_angle_inited)
    {
        position.pitch  = accel_pitch;
        position.yaw    = 0.0f;
        is_angle_inited = true;
        return;
    }

    position.pitch = kAlpha * (position.pitch + gx * dt) + (1.0f - kAlpha) * accel_pitch;

    position.yaw += gz * dt;
    if (position.yaw > 3.14159265f)
        position.yaw -= 6.2831853f;
    if (position.yaw < -3.14159265f)
        position.yaw += 6.2831853f;
}

void posCalculateTask(void *parameters)
{
    posCalculateTaskHandle = xTaskGetCurrentTaskHandle();
    mpu.Init();
    while (1)
    {
        uint32_t ulNotificationValue = ulTaskNotifyTake(pdTRUE, 2U);
        if (ulNotificationValue > 0)
        {
            mpu.ParseDMAData();
            calculatePosition();
        }
    }
}

const Position &getPosition() { return position; }

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) { mpu.ReadDMAData(); };

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi2 && posCalculateTaskHandle != NULL)
    {
        BaseType_t xHigherPriorityTaskWoken = pdTRUE;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        vTaskNotifyGiveFromISR(posCalculateTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
};