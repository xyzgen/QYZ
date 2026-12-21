#include "Sensor.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "aiot_mqtt_data.h"
#include "input_output.h"
#include "net_work.h"
#include "OTA.h"
#include "uart_rx_pool.h"

/* ================== RS485控制 ================== */
#define Modbus_R        HAL_GPIO_WritePin(RS485_EN_YULIU_GPIO_Port, RS485_EN_YULIU_Pin, GPIO_PIN_RESET)
#define Modbus_W        HAL_GPIO_WritePin(RS485_EN_YULIU_GPIO_Port, RS485_EN_YULIU_Pin, GPIO_PIN_SET)

/* ================== 全局变量 ================== */
UART_HandleTypeDef *Sensor_uart = &huart5;
uint8_t Sensor_buff[512];
rt_mq_t SENSOR_DATA_MQ;
float PH_Value = -1.0;
float Sensor_WaterTemp_C = -1.0f;
int Sensor_Salinity = -1.0;
int Sensor_Salinity_Temp = -1.0;
float   Sensor_DO_Value = -1.0f;         // 溶解氧（mg/L，整数）
float Sensor_NH3N_Value = -1.0f;     // 氨氮（mg/L，浮点）

extern uint8_t ota_flag;

/* ================== CRC16 查表 ================== */
static unsigned char auchCRCHi[] = { 
0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81,
0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0,
0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
0x40 } ; 

static char auchCRCLo[] = { 
0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7, 0x05, 0xC5, 0xC4,
0x04, 0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E, 0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09,
0x08, 0xC8, 0xD8, 0x18, 0x19, 0xD9, 0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD,
0x1D, 0x1C, 0xDC, 0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3,
0x11, 0xD1, 0xD0, 0x10, 0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32, 0x36, 0xF6, 0xF7,
0x37, 0xF5, 0x35, 0x34, 0xF4, 0x3C, 0xFC, 0xFD, 0x3D, 0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A,
0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38, 0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE,
0x2E, 0x2F, 0xEF, 0x2D, 0xED, 0xEC, 0x2C, 0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26,
0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0, 0xA0, 0x60, 0x61, 0xA1, 0x63, 0xA3, 0xA2,
0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4, 0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F,
0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 0x69, 0xA9, 0xA8, 0x68, 0x78, 0xB8, 0xB9, 0x79, 0xBB,
0x7B, 0x7A, 0xBA, 0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C, 0xB4, 0x74, 0x75, 0xB5,
0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0, 0x50, 0x90, 0x91,
0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97, 0x55, 0x95, 0x94, 0x54, 0x9C, 0x5C,
0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E, 0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98, 0x88,
0x48, 0x49, 0x89, 0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83, 0x41, 0x81, 0x80,
0x40 }; 

unsigned short CRC16(unsigned char *puchMsg, unsigned short usDataLen) { 
    unsigned char uchCRCHi = 0xFF ;  
    unsigned char uchCRCLo = 0xFF ;  
    unsigned uIndex ;  
    
    while (usDataLen--) { 
        uIndex = uchCRCLo ^ *puchMsg++ ;   
        uchCRCLo = uchCRCHi ^ auchCRCHi[uIndex] ; 
        uchCRCHi = auchCRCLo[uIndex] ; 
    } 
    return (uchCRCLo  | uchCRCHi << 8) ; 
} 

/* ================== Modbus 发送函数 ================== */
void  ModBus_Read(uint16_t deviceID,uint16_t addr,uint16_t cont){
	uint8_t Cmd[10];
	uint16_t crc;
	Modbus_W;
	rt_thread_mdelay(10);
	Cmd[0] = deviceID;
	Cmd[1] = 0x03;
	Cmd[2] = (addr >> 8)&0xff;
	Cmd[3] = (addr)&0xff;
	Cmd[4] = (cont >> 8)&0xff;
	Cmd[5] = (cont)&0xff;
	crc = CRC16(Cmd,6);

	Cmd[6] = (crc)&0xff;
	Cmd[7] = (crc >> 8)&0xff;

	HAL_UART_Transmit(Sensor_uart, Cmd, 8, 2000);
	Modbus_R;
}

void ModBus_Write(uint16_t deviceID, uint16_t addr, uint16_t cont, uint8_t size, uint8_t *data) {
    uint8_t Cmd[50];
    uint16_t crc;
    uint8_t i;
    Modbus_W;
    rt_thread_mdelay(10);
    Cmd[0] = deviceID;
    Cmd[1] = 0x10;
    Cmd[2] = (addr >> 8) & 0xff;
    Cmd[3] = (addr) & 0xff;
    Cmd[4] = (cont >> 8) & 0xff;
    Cmd[5] = (cont) & 0xff;
    Cmd[6] = (size) & 0xff;
    for(i = 7; i < size + 7; i++) {
        Cmd[i] = data[i-7];
    }
    crc = CRC16(Cmd, i);
    Cmd[i++] = (crc) & 0xff;      
    Cmd[i++] = (crc >> 8) & 0xff; 
    HAL_UART_Transmit(Sensor_uart, Cmd, i, 2000);
    Modbus_R;
}

/* ================== 新传感器数据解析（温度+PH） ================== */
rt_err_t ProcessSensorData(uint16_t device, uint16_t addr, float *ph, float *temp) {
    rt_err_t result;
    uint32_t data_mq[2];
    void *data_P;

    /* 清空队列防串台 */
    while (rt_mq_recv(SENSOR_DATA_MQ, data_mq, 8, 0) == RT_EOK) {
        uart_rx_pool_put((void *)data_mq[0]);
    }

    /* 读取2个寄存器 (温度和PH) */
    ModBus_Read(device, addr, 2);

    result = rt_mq_recv(SENSOR_DATA_MQ, data_mq, 9, rt_tick_from_millisecond(1000));
    
    if(result == RT_EOK) {
        data_P = (void *)data_mq[0];
        uint8_t *ptr = (uint8_t *)data_P;
        
        /* 校验帧: 功能码0x03, 长度0x04 */
        if (ptr[1] == 0x03 && ptr[2] == 0x04) {
            /* 解析温度 (高位*256+低位)/10.0 */
            int16_t raw_temp = (ptr[3] << 8) | ptr[4];
            *temp = raw_temp / 10.0f;
            
            /* 解析PH (高位*256+低位)/10.0 */
            int16_t raw_ph = (ptr[5] << 8) | ptr[6];
            *ph = raw_ph / 10.0f;
            
            uart_rx_pool_put(data_P); 
            return RT_EOK;
        } else {
            rt_kprintf("Data Mismatch! Code: %02X, Len: %02X\r\n", ptr[1], ptr[2]);
        }
        uart_rx_pool_put(data_P);
    } else {
        rt_kprintf("Recv timeout or fail!\r\n");
    }
    
    return -RT_ERROR;
}

/* ================== 读取单个寄存器值（返回float） ================== */
/* 说明：所有传感器共用同一串口，通过设备ID区分，互不影响 */
static float ReadSensorRegValue(uint16_t device, uint16_t addr) {
    rt_err_t result;
    uint32_t data_mq[2];
    void *data_P;
    float value = 0;
    
    /* 清空队列防串台 */
    while (rt_mq_recv(SENSOR_DATA_MQ, data_mq, 8, 0) == RT_EOK) {
        uart_rx_pool_put((void *)data_mq[0]);
    }
    
    ModBus_Read(device, addr, 2);
    result = rt_mq_recv(SENSOR_DATA_MQ, data_mq, 8, rt_tick_from_millisecond(1000));
    
    if(result == RT_EOK) {
        data_P = (void *)data_mq[0];
        uint8_t *ptr = (uint8_t *)data_P;
        
        if (ptr[1] == 0x03 && ptr[2] == 0x04) {
            uint8_t data_buff[4];
            data_buff[0] = ptr[4];
            data_buff[1] = ptr[3];
            data_buff[2] = ptr[6];
            data_buff[3] = ptr[5];
            memcpy(&value, data_buff, sizeof(float));
        }
        uart_rx_pool_put(data_P);
    }
    
    return value;
}

/* ================== 传感器初始化配置 ================== */
/* 注意：新传感器(0x01)不需要初始化配置，直接读取即可 */
/* 仅对PH计(0x13)和盐度计(0x14)进行初始化配置，如果存在的话 */
/* 如果实际只有一根传感器，初始化会超时但不影响使用 */
static void Sensor_Init_Config(void) {
    uint8_t TempMode[2];
    uint8_t ElecConst[4];
    float value = 0.5951f;
    
    union {
        float f;
        uint8_t bytes[4];
    } converter;
    converter.f = value;
    
    /* 按大端模式填充数据 */
    ElecConst[0] = converter.bytes[1];
    ElecConst[1] = converter.bytes[0];
    ElecConst[2] = converter.bytes[3];
    ElecConst[3] = converter.bytes[2];
    
    /* PH温补 0=手动 1=自动 */
    TempMode[0] = 0x00;
    TempMode[1] = 0x01;
    ModBus_Write(PHDeviceID, TempRepairADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* PH温补采样方式 0=NTC10K 1=Pt1000 */
    TempMode[1] = 0x01;
    ModBus_Write(PHDeviceID, PHTempModeADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* EC温补 0=手动 1=自动 */
    TempMode[1] = 0x01;
    ModBus_Write(EcDeviceID, TempRepairADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* EC温补采样方式 0=NTC30K 1=NTC10K */
    TempMode[1] = 0x00;
    ModBus_Write(EcDeviceID, ECTempModeADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* EC校正种类 0=电导 1=比电阻 2=盐度 3=TDS */
    TempMode[1] = 0x02;
    ModBus_Write(EcDeviceID, CorrectADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* PH电极类型 0=PH 1=ORP */
    TempMode[1] = 0x00;
    ModBus_Write(PHDeviceID, CorrectADDR, 1, 2, TempMode);
    rt_thread_mdelay(200);
    
    /* EC电极常数 */
    ModBus_Write(EcDeviceID, 0x004C, 2, 4, ElecConst);
    rt_thread_mdelay(200);
}

/* ================== 传感器主线程 ================== */
void Sensor_entry(void *parameter){
    uint8_t time_out = 170;
		int sali=0, salippt=0, tempEc=0;
    float temp = -1.0f, ph = -1.0f;
    char send_data[256];
    rt_err_t res;
    
    /* 使能串口空闲中断接收 */
    __HAL_UART_ENABLE_IT(Sensor_uart, UART_IT_IDLE);  
    HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));
       
    rt_thread_mdelay(5000);
    
    /* 传感器初始化配置 */
    Sensor_Init_Config();
    
    while(1){
        if(time_out >= 180 && ota_flag == 0){
            time_out = 0;
            
            /* 1. 读取新传感器（温度+PH） */
            res = ProcessSensorData(SENSOR_ID_NEW, SENSOR_ADDR, &ph, &temp);
            if (res != RT_EOK || ph <= 0.0f || ph > 14.0f || temp < 0.0f || temp > 100.0f) {
                rt_kprintf("New sensor read failed or out of range\r\n");
            }
            PH_Value = ph;
            Sensor_WaterTemp_C = temp;
            
            /* 2. 读取老盐度计温度（独立，可能不存在，超时返回0） */
            tempEc = ((int)ReadSensorRegValue(EcDeviceID, TempADDR+2)*10);
            if(tempEc > 0 && tempEc <= 1000) {
                Sensor_Salinity_Temp = tempEc;
            }
            
            /* 3. 读取老盐度计盐度（独立，可能不存在，超时返回0） */
            int sali = (int)(ReadSensorRegValue(EcDeviceID, EcADDR2)*100);
            if(sali > 0) {
                salippt = sali;
								Sensor_Salinity = (salippt - ((tempEc > 175) ? ((tempEc - 175) * 3) : ((175 - tempEc) * 2))) + 130500;
            }
            
            /* 5. 读取老PH计PH值（独立，可能不存在，超时不影响） */
            float ph_old = ReadSensorRegValue(PHDeviceID, PHADDR);
            if(ph_old > 0.0f && ph_old <= 14.0f) {
                PH_Value = ph_old;  /* 用老PH值覆盖 */
            }
						
            /* 6. 读取老PH计温度（独立，可能不存在，超时不影响） */
            float temp_old = ReadSensorRegValue(PHDeviceID, TempADDR + 2);  /* 温度地址 = PH地址 + 2 */
            if(temp_old > 0.0f && temp_old <= 1000.0f) {
                temp = temp_old;  /* 用老PH温度覆盖 */
            }

            /* 7. 读取溶解氧（设备 0x11，DO 值 0x04，不缩放直接用，存 int） */
            float do_value = ReadSensorRegValue(DODeviceID, DOValueADDR);
            if (do_value > 0.0f) {
                Sensor_DO_Value = do_value;  /* 转 int 存 */
            }

            /* 8. 读取氨氮（设备 0x17，NH3-N 值 0x04，不缩放直接用，存 float） */
            float nh3n_value = ReadSensorRegValue(NH3NDeviceID, NH3NValueADDR);
            if (nh3n_value > 0.0f) {
                Sensor_NH3N_Value = nh3n_value;
            }

            /* 9. 统一上报所有传感器数据 */

            snprintf(send_data, sizeof(send_data),
                    "{\"salinity\":%d,\"salinityPPT\":%d,\"salinityTemp\":%d,\"currentTemperature\":%d,\"PH\":%.2f,\"DO\":%.2f,\"AmmoniaNitrogen\":%.2f}",
                    Sensor_Salinity, salippt, Sensor_Salinity_Temp, (uint16_t)(temp * 10), PH_Value, Sensor_DO_Value, Sensor_NH3N_Value);
            Aliyun_Property_Reported(send_data);
            rt_kprintf("Reported: %s\r\n", send_data);
        }
        time_out++;
        rt_thread_mdelay(1000);
    }
}

/* ================== APP 初始化 ================== */
int Sensor_APP_init(void){
    rt_thread_t Sensor_APPID;
    
    SENSOR_DATA_MQ = rt_mq_create("SENSOR_DATA_MQ", 8, 10, RT_IPC_FLAG_FIFO);
    
    if (SENSOR_DATA_MQ == RT_NULL){
        rt_kprintf("create SENSOR_DATA_MQ failed.\n");
        return -1;
    }
    
    Sensor_APPID = rt_thread_create("Sensor_APP",
                           &Sensor_entry, RT_NULL,
                           SENSOR_APP_STACK_SIZE,
                           SENSOR_APP_PRIORITY,
                           SENSOR_APP_TIMESLICE);
    if (Sensor_APPID != RT_NULL)
        rt_thread_startup(Sensor_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Sensor_APP_init);