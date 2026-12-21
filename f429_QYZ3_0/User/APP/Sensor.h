#ifndef __SENSOR_H
#define __SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define SENSOR_APP_PRIORITY      25
#define SENSOR_APP_STACK_SIZE    2048
#define SENSOR_APP_TIMESLICE     10

/* ================== 传感器设备ID ================== */
#define SENSOR_ID_NEW           0x01            // 新传感器设备ID（温度+PH）
#define PHDeviceID              0x13            // PH计设备ID
#define EcDeviceID              0x14            // 盐度计设备ID
#define DODeviceID              0x11            // 溶解氧设备ID
#define NH3NDeviceID            0x17            // 氨氮设备ID

/* ================== 传感器寄存器地址 ================== */
#define TempADDR                0x0000          // 新传感器读取起始地址
#define SENSOR_ADDR             0x0000          // 新传感器读取起始地址
#define PHADDR                  0x0006          // 读PH值地址
#define EcADDR0                 0x0004          // 读电导地址
#define EcADDR1                 0x0006          // 读比电阻地址
#define EcADDR2                 0x0008          // 读盐度地址
#define EcADDR3                 0x000A          // 读TDS地址
#define FSADDR                  0x0010          // 出厂设置地址
#define CorrectADDR             0x0032          // 校正方式
#define TempRepairADDR          0x0028          // 温度补偿（自动/手动）
#define PHTempModeADDR          0x002C          // 温度采样方式地址（PH）
#define ECTempModeADDR          0x0030          // 温度采样方式地址（EC）
#define DOTempADDR              0x0002          // 溶解氧温度读值地址
#define DOValueADDR             0x0006          // 溶解氧 DO 读值地址（mg/L）
#define NH3NTempADDR            0x0002          // 氨氮温度读值地址
#define NH3NValueADDR           0x0004          // 氨氮 NH3-N 读值地址（mg/L）

/* ================== 全局变量声明 ================== */
extern UART_HandleTypeDef *Sensor_uart;
extern uint8_t Sensor_buff[512];
extern rt_mq_t SENSOR_DATA_MQ;
extern float PH_Value;
extern float Sensor_WaterTemp_C;
extern int Sensor_Salinity;
extern int Sensor_Salinity_Temp;
extern float Sensor_DO_Value;       // 溶解氧（mg/L，整数）
extern float Sensor_NH3N_Value;     // 氨氮（mg/L，浮点）

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_H */