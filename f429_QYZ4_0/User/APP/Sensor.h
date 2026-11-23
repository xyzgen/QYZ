#ifndef __SENSOR_H
#define __SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define SENSOR_APP_PRIORITY      25
#define SENSOR_APP_STACK_SIZE    3072
#define SENSOR_APP_TIMESLICE     10

/* ================== 传感器设备ID(与旧固件保持一致, 现场不能变) ================== */
#define SENSOR_ID_NEW           0x01            // 新传感器设备ID（温度+PH）
#define PHDeviceID              0x13            // PH计设备ID
#define EcDeviceID              0x14            // 盐度计设备ID
#define DODeviceID              0x11            // 溶解氧设备ID(旧款)
#define NH3NDeviceID            0x17            // 氨氮设备ID

/* ================== 传感器寄存器地址(与旧固件保持一致) ================== */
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
#define DOValueADDR             0x0006          // 溶解氧 DO 读值地址（mg/L, 旧款）
/* ★ 2026-11-10: 荧光法溶解氧(新品牌) —— 与旧款不会混用, 开机谁应答用谁。
 *   寄存器: 0x0000=DO(mg/L) 0x0002=饱和度(%) 0x0004=温度(℃), IEEE754 低字在前。
 *   ★ 2026-11-12: 0x0A 是资料上写的出厂地址, **尚未在现场核实**。
 *     现场用 `sensor bus` 扫出真实地址后, 用 `sensor setunit 5 <addr>` 先跑通,
 *     再把核实过的值写回下面的 #define 固化。 */
#define DO2DeviceID             0x0A            // 荧光法溶解氧设备ID(待现场核实)
#define DO2ValueADDR            0x0000          // 荧光法 DO 读值地址
#define NH3NTempADDR            0x0002          // 氨氮温度读值地址
#define NH3NValueADDR           0x0004          // 氨氮 NH3-N 读值地址（mg/L）

/* ================== 双 485 传感器口(2026-11-03, 网表 hardware/new_board.net) ==================
 *  J11  ->  U12(SN65HVD10DR, BOM=yes)  DE/RE# = PD3   TX=PA9   RX=PA10  -> USART1
 *  J16  ->  U5 (SN65HVD10DR, BOM=yes)  DE/RE# = PE1   TX=PC12  RX=PD2   -> UART5
 *  两个口都是 24V 供电、9600 8N1、Modbus RTU(功能码 0x03/0x10)。
 *  ★ U26(USART2/PD5/PD6) 是 5V-485 口, 网表里 BOM=no(不贴片), 这里**不纳入**传感器口。
 *  ★ 两个口各自一把锁: 同一条总线上不允许两个线程同时收发, 否则帧会互相踩。 */
#define SENSOR_PORT_COUNT        2U
#define SENSOR_PORT_J11          0U             /* USART1 */
#define SENSOR_PORT_J16          1U             /* UART5  */

#define SENSOR_MODBUS_TIMEOUT_MS 300U           /* 单次收发超时 */
#define SENSOR_SCAN_TIMEOUT_MS   120U           /* 扫描用的短超时(扫完一个地址空间不能卡住串口) */
#define SENSOR_MODBUS_RETRY      3U             /* 单次读取失败重试次数 */
#define SENSOR_REPORT_SEC        600U           /* 上报周期(秒), 2026-11-04: 300->600 省消息包 */
#define SENSOR_FAIL_BEFORE_REBIND 3U            /* 连续失败几次后重新发现端口 */

/* ================== 全局变量声明(保持旧符号, 供 Shell_init.c 等旧引用链接) ================== */
extern UART_HandleTypeDef *Sensor_uart;
extern uint8_t Sensor_buff[512];
extern rt_mq_t SENSOR_DATA_MQ;
extern float PH_Value;
extern float Sensor_WaterTemp_C;
extern int Sensor_Salinity;
extern int Sensor_Salinity_Temp;
extern float Sensor_DO_Value;       // 溶解氧（mg/L）
extern float Sensor_NH3N_Value;     // 氨氮（mg/L）

/* 供 shell / 其它模块查询 */
int  sensor_port_of(uint8_t sensor_index);          /* -1 = 未绑定 */
const char *sensor_name(uint8_t sensor_index);
void sensor_force_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_H */
