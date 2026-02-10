/**
  ******************************************************************************
  * @file    mpu6050_i2c2.h
  * @brief   MPU6050 六轴传感器驱动头文件 (I2C2版本)
  *          使用I2C2 (PF1=SCL, PF0=SDA)
  *          功能: 加速度、陀螺仪、温度读取
  ******************************************************************************
  */

#ifndef __MPU6050_I2C2_H__
#define __MPU6050_I2C2_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "i2c.h"
#include <stdbool.h>
#include <stdint.h>

/* ========================================== 宏定义 ========================================== */

/* I2C2设备地址 (AD0接地=0x68, 接VCC=0x69) */
#define MPU6050_I2C2_ADDR       0xD0    /* 7位地址0x68 << 1 */

/* ========================================== 坐标校正配置 ========================================== */
/* 
 * MPU6050模块方向校正 - 根据实际输出调整
 * Z轴为负值说明模块倒置，需要反转Z轴
 * 1 = 正常, -1 = 反向
 */
#define MPU6050_ACC_X_DIR       (1)     /* X轴方向 */
#define MPU6050_ACC_Y_DIR       (1)     /* Y轴方向 */
#define MPU6050_ACC_Z_DIR       (-1)    /* Z轴方向: -1=倒置修正 */

#define MPU6050_GYRO_X_DIR      (1)     /* 陀螺仪X轴 */
#define MPU6050_GYRO_Y_DIR      (1)     /* 陀螺仪Y轴 */
#define MPU6050_GYRO_Z_DIR      (1)     /* 陀螺仪Z轴 */

/* 如果模块旋转了90度，可以交换X和Y轴 */
#define MPU6050_SWAP_XY         0       /* 1=交换X和Y轴, 0=不交换 */

/* MPU6050寄存器定义 */
#define MPU6050_REG_SELF_TEST_X     0x0D
#define MPU6050_REG_SELF_TEST_Y     0x0E
#define MPU6050_REG_SELF_TEST_Z     0x0F
#define MPU6050_REG_SELF_TEST_A     0x10
#define MPU6050_REG_SMPLRT_DIV      0x19
#define MPU6050_REG_CONFIG          0x1A
#define MPU6050_REG_GYRO_CONFIG     0x1B
#define MPU6050_REG_ACCEL_CONFIG    0x1C
#define MPU6050_REG_FIFO_EN         0x23
#define MPU6050_REG_INT_PIN_CFG     0x37
#define MPU6050_REG_INT_ENABLE      0x38
#define MPU6050_REG_INT_STATUS      0x3A
#define MPU6050_REG_ACCEL_XOUT_H    0x3B
#define MPU6050_REG_ACCEL_XOUT_L    0x3C
#define MPU6050_REG_ACCEL_YOUT_H    0x3D
#define MPU6050_REG_ACCEL_YOUT_L    0x3E
#define MPU6050_REG_ACCEL_ZOUT_H    0x3F
#define MPU6050_REG_ACCEL_ZOUT_L    0x40
#define MPU6050_REG_TEMP_OUT_H      0x41
#define MPU6050_REG_TEMP_OUT_L      0x42
#define MPU6050_REG_GYRO_XOUT_H     0x43
#define MPU6050_REG_GYRO_XOUT_L     0x44
#define MPU6050_REG_GYRO_YOUT_H     0x45
#define MPU6050_REG_GYRO_YOUT_L     0x46
#define MPU6050_REG_GYRO_ZOUT_H     0x47
#define MPU6050_REG_GYRO_ZOUT_L     0x48
#define MPU6050_REG_USER_CTRL       0x6A
#define MPU6050_REG_PWR_MGMT_1      0x6B
#define MPU6050_REG_PWR_MGMT_2      0x6C
#define MPU6050_REG_WHO_AM_I        0x75

/* 量程配置 */
#define MPU6050_GYRO_RANGE_250      0   /* ±250°/s */
#define MPU6050_GYRO_RANGE_500      1   /* ±500°/s */
#define MPU6050_GYRO_RANGE_1000     2   /* ±1000°/s */
#define MPU6050_GYRO_RANGE_2000     3   /* ±2000°/s */

#define MPU6050_ACCEL_RANGE_2G      0   /* ±2g */
#define MPU6050_ACCEL_RANGE_4G      1   /* ±4g */
#define MPU6050_ACCEL_RANGE_8G      2   /* ±8g */
#define MPU6050_ACCEL_RANGE_16G     3   /* ±16g */

/* ========================================== 数据类型 ========================================== */

typedef struct {
    int16_t ax, ay, az;     /* 原始加速度值 */
    int16_t gx, gy, gz;     /* 原始陀螺仪值 */
    int16_t temp;           /* 原始温度值 */
} MPU6050_I2C2_RawData_t;

typedef struct {
    float ax, ay, az;       /* 加速度 (g) */
    float gx, gy, gz;       /* 角速度 (°/s) */
    float temp;             /* 温度 (℃) */
} MPU6050_I2C2_FloatData_t;

/* ========================================== 函数声明 ========================================== */

/* 初始化 */
bool MPU6050_I2C2_Init(void);
bool MPU6050_I2C2_Check(void);

/* 数据读取 */
bool MPU6050_I2C2_ReadRaw(MPU6050_I2C2_RawData_t *data);
bool MPU6050_I2C2_ReadFloat(MPU6050_I2C2_FloatData_t *data);
bool MPU6050_I2C2_ReadTemp(float *temp);

/* 工具函数 */
void MPU6050_I2C2_PrintData(void);

/* 校准 */
void MPU6050_I2C2_Calibrate(void);
void MPU6050_I2C2_GetCalibratedGyro(MPU6050_I2C2_FloatData_t *data);

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_I2C2_H__ */
