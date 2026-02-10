/**
  ******************************************************************************
  * @file    mpu6050_i2c2.c
  * @brief   MPU6050 六轴传感器驱动实现 (I2C2版本)
  *          使用I2C2 (PF1=SCL, PF0=SDA)
  ******************************************************************************
  */

#include "mpu6050_i2c2.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

/* 外部声明CubeMX生成的I2C2句柄 */
extern I2C_HandleTypeDef hi2c2;

/* 全局变量 */
static uint8_t s_accelRange = MPU6050_ACCEL_RANGE_2G;
static uint8_t s_gyroRange = MPU6050_GYRO_RANGE_250;

/* 零偏校准值 */
static int16_t s_gyroOffset[3] = {0, 0, 0};
static int16_t s_accelOffset[3] = {0, 0, 0};
static float s_gyroZZero = 0;       /* Z轴零偏 °/s */
static bool s_isCalibrated = false;

/* 量程对应的灵敏度 */
static const float ACCEL_SENSITIVITY[4] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
static const float GYRO_SENSITIVITY[4] = {131.0f, 65.5f, 32.8f, 16.4f};

/**
  * @brief  I2C2写寄存器
  */
static bool MPU6050_I2C2_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2] = {reg, data};
    if (HAL_I2C_Master_Transmit(&hi2c2, MPU6050_I2C2_ADDR, buf, 2, 100) != HAL_OK) {
        return false;
    }
    return true;
}

/**
  * @brief  I2C2读寄存器
  */
static bool MPU6050_I2C2_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (HAL_I2C_Master_Transmit(&hi2c2, MPU6050_I2C2_ADDR, &reg, 1, 100) != HAL_OK) {
        return false;
    }
    if (HAL_I2C_Master_Receive(&hi2c2, MPU6050_I2C2_ADDR, buf, len, 100) != HAL_OK) {
        return false;
    }
    return true;
}

/**
  * @brief  检查MPU6050是否存在 (I2C2)
  */
bool MPU6050_I2C2_Check(void)
{
    uint8_t data = 0;
    HAL_StatusTypeDef status;
    
    /* Test I2C2 comm */
    status = HAL_I2C_IsDeviceReady(&hi2c2, MPU6050_I2C2_ADDR, 1, 10);
    if (status != HAL_OK) {
        USART1_Printf("[MPU6050_I2C2] No response! Addr=0x%02X\r\n", MPU6050_I2C2_ADDR);
        return false;
    }
    
    /* Read PWR reg to verify */
    if (!MPU6050_I2C2_ReadRegs(MPU6050_REG_PWR_MGMT_1, &data, 1)) {
        return false;
    }
    
    USART1_SendString("[MPU6050_I2C2] Comm OK\r\n");
    return true;
}

/**
  * @brief  初始化MPU6050 (I2C2)
  */
bool MPU6050_I2C2_Init(void)
{
    /* 检查设备 */
    if (!MPU6050_I2C2_Check()) {
        return false;
    }
    
    /* Wake up device */
    MPU6050_I2C2_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x00);
    osDelay(10);
    
    /* Set clock to gyro X PLL */
    MPU6050_I2C2_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01);
    osDelay(10);
    
    /* Set range */
    MPU6050_I2C2_WriteReg(MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_RANGE_250 << 3);
    MPU6050_I2C2_WriteReg(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_RANGE_2G << 3);
    
    /* Set LPF 98Hz */
    MPU6050_I2C2_WriteReg(MPU6050_REG_CONFIG, 2);
    
    /* Set sample rate 100Hz */
    MPU6050_I2C2_WriteReg(MPU6050_REG_SMPLRT_DIV, 9);
    
    /* Disable FIFO */
    MPU6050_I2C2_WriteReg(MPU6050_REG_FIFO_EN, 0x00);
    
    return true;
}

/**
  * @brief  读取原始数据
  */
bool MPU6050_I2C2_ReadRaw(MPU6050_I2C2_RawData_t *data)
{
    uint8_t buf[14];
    
    if (data == NULL) return false;
    
    /* Read 14 bytes (accel6 + temp2 + gyro6) */
    if (!MPU6050_I2C2_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, buf, 14)) {
        return false;
    }
    
    /* Combine data (big endian) */
    int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    data->temp = (int16_t)((buf[6] << 8) | buf[7]);
    int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);
    
    /* Apply coord correction */
    ax *= MPU6050_ACC_X_DIR;
    ay *= MPU6050_ACC_Y_DIR;
    az *= MPU6050_ACC_Z_DIR;
    gx *= MPU6050_GYRO_X_DIR;
    gy *= MPU6050_GYRO_Y_DIR;
    gz *= MPU6050_GYRO_Z_DIR;
    
    /* Apply X/Y swap */
    #if MPU6050_SWAP_XY
        data->ax = ay;
        data->ay = ax;
        data->gx = gy;
        data->gy = gx;
    #else
        data->ax = ax;
        data->ay = ay;
        data->gx = gx;
        data->gy = gy;
    #endif
    
    data->az = az;
    data->gz = gz;
    
    /* Subtract zero offset */
    data->ax -= s_accelOffset[0];
    data->ay -= s_accelOffset[1];
    data->az -= s_accelOffset[2];
    data->gx -= s_gyroOffset[0];
    data->gy -= s_gyroOffset[1];
    data->gz -= s_gyroOffset[2];
    
    return true;
}

/**
  * @brief  读取转换后的物理量
  */
bool MPU6050_I2C2_ReadFloat(MPU6050_I2C2_FloatData_t *data)
{
    MPU6050_I2C2_RawData_t raw;
    
    if (!MPU6050_I2C2_ReadRaw(&raw)) {
        return false;
    }
    
    /* Convert to physical units */
    data->ax = raw.ax / ACCEL_SENSITIVITY[s_accelRange];
    data->ay = raw.ay / ACCEL_SENSITIVITY[s_accelRange];
    data->az = raw.az / ACCEL_SENSITIVITY[s_accelRange];
    
    data->gx = raw.gx / GYRO_SENSITIVITY[s_gyroRange];
    data->gy = raw.gy / GYRO_SENSITIVITY[s_gyroRange];
    data->gz = raw.gz / GYRO_SENSITIVITY[s_gyroRange];
    
    /* Temp conversion */
    data->temp = raw.temp / 340.0f + 36.53f;
    
    return true;
}

/**
  * @brief  读取温度
  */
bool MPU6050_I2C2_ReadTemp(float *temp)
{
    uint8_t buf[2];
    int16_t raw;
    
    if (!MPU6050_I2C2_ReadRegs(MPU6050_REG_TEMP_OUT_H, buf, 2)) {
        return false;
    }
    
    raw = (int16_t)((buf[0] << 8) | buf[1]);
    *temp = raw / 340.0f + 36.53f;
    
    return true;
}

/**
  * @brief  打印数据 (清晰格式)
  */
void MPU6050_I2C2_PrintData(void)
{
    MPU6050_I2C2_FloatData_t data;
    
    if (!MPU6050_I2C2_ReadFloat(&data)) {
        USART1_SendString("[MPU6050] Read fail!\r\n");
        return;
    }
    
    /* Clear format output */
    USART1_SendString("\r\n========== MPU6050 Data ==========\r\n");
    
    /* Accel data */
    USART1_SendString("[Accel] (unit: g)\r\n");
    USART1_Printf("  X(roll): %.3f g\r\n", data.ax);
    USART1_Printf("  Y(pitch): %.3f g\r\n", data.ay);
    USART1_Printf("  Z(vert): %.3f g  (static ~1.0g)\r\n", data.az);
    
    /* Gyro data */
    USART1_SendString("[Gyro] (unit: deg/s)\r\n");
    USART1_Printf("  X(pitch rate): %7.2f deg/s\r\n", data.gx);
    USART1_Printf("  Y(roll rate): %7.2f deg/s\r\n", data.gy);
    USART1_Printf("  Z(yaw rate): %7.2f deg/s\r\n", data.gz);
    
    /* Temperature */
    USART1_Printf("[Temp]: %.2f degC\r\n", data.temp);
    
    /* Attitude hint */
    USART1_SendString("[Attitude]\r\n");
    if (fabs(data.ax) < 0.1f && fabs(data.ay) < 0.1f && data.az > 0.9f) {
        USART1_SendString("  [OK] Level\r\n");
    } else {
        USART1_SendString("  [WARN] Tilted\r\n");
    }
    
    USART1_SendString("==================================\r\n");
}

/**
  * @brief  校准MPU6050陀螺仪零偏（静止时使用）
  * @param  无
  * @retval 无
  */
void MPU6050_I2C2_Calibrate(void)
{
    MPU6050_I2C2_FloatData_t data;
    float gyroZSum = 0;
    uint16_t samples = 100;
    
    USART1_SendString("\r\n[MPU6050] Calibrating, keep still...\r\n");
    osDelay(500);
    
    /* Collect 100 samples */
    for (uint16_t i = 0; i < samples; i++) {
        if (MPU6050_I2C2_ReadFloat(&data)) {
            gyroZSum += data.gz;
        }
        osDelay(10);
    }
    
    /* Calc avg as zero offset */
    s_gyroZZero = gyroZSum / samples;
    s_isCalibrated = true;
    
    USART1_Printf("[MPU6050] Cal done! Z zero=%.3f deg/s\r\n", s_gyroZZero);
    USART1_SendString("         Auto zero offset applied\r\n");
}

/**
  * @brief  获取校准后的角速度
  * @param  data: 原始数据
  * @retval 无
  */
void MPU6050_I2C2_GetCalibratedGyro(MPU6050_I2C2_FloatData_t *data)
{
    if (data == NULL) return;
    
    MPU6050_I2C2_ReadFloat(data);
    
    /* Subtract zero offset */
    if (s_isCalibrated) {
        data->gz -= s_gyroZZero;
    }
}
