#ifndef __FLSH_FLASH_H
#define __FLSH_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"

#include "string.h"
	
//FLASH起始地址
#define STM32_FLASH_BASE 0x08000000 	//STM32 FLASH的起始地址
#define FLASH_WAITETIME  50000          //FLASH等待超时时间

#define APP_MIAN_START_ADDR 	0x08010000		//主程序Flash 扇区4-6 (384KB)
#define APP_OTA_START_ADDR 		0x08080000		//OTA Flash 扇区8-11 (512KB)
#define APP_PROTECT_START_ADDR	0x08010000		// 应用程序保护起始地址
#define APP_PROTECT_END_ADDR	0x08080000		// 应用程序保护结束地址（OTA区域不受保护）
	
uint32_t STMFLASH_ReadWord(uint32_t faddr);		  	//读出字  
int STMFLASH_Write(uint32_t WriteAddr,uint8_t *pBuffer,uint32_t NumToWrite); /* 0=成功, -1=失败 */		//从指定地址开始写入指定长度的数据
void STMFLASH_Read(uint32_t ReadAddr,uint8_t *pBuffer,uint32_t NumToRead);
void STMFLASH_EraseSector(uint32_t Address);										//擦除指定地址所在的扇区
   		//从指定地址开始读出指定长度的数据
void STMFLASH_Clear_APP2(void);														//清除OTA FLASH
uint32_t GetSector(uint32_t Address);

#ifdef __cplusplus
}
#endif

#endif /* __FLSH_FLASH_H */

