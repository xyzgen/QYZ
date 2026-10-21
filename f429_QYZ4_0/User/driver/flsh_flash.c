#include "flsh_flash.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

//STM32F429 bank1
#define ADDR_FLASH_SECTOR_0      ((uint32_t)0x08000000) /* Base address of Sector 0, 16 Kbytes   */
#define ADDR_FLASH_SECTOR_1      ((uint32_t)0x08004000) /* Base address of Sector 1, 16 Kbytes   */
#define ADDR_FLASH_SECTOR_2      ((uint32_t)0x08008000) /* Base address of Sector 2, 16 Kbytes   */
#define ADDR_FLASH_SECTOR_3      ((uint32_t)0x0800C000) /* Base address of Sector 3, 16 Kbytes   */
#define ADDR_FLASH_SECTOR_4      ((uint32_t)0x08010000) /* Base address of Sector 4, 64 Kbytes   */
#define ADDR_FLASH_SECTOR_5      ((uint32_t)0x08020000) /* Base address of Sector 5, 128 Kbytes  */
#define ADDR_FLASH_SECTOR_6      ((uint32_t)0x08040000) /* Base address of Sector 6, 128 Kbytes  */
#define ADDR_FLASH_SECTOR_7      ((uint32_t)0x08060000) /* Base address of Sector 7, 128 Kbytes  */

#define ADDR_FLASH_SECTOR_8      ((uint32_t)0x08080000) 	/* Base address of Sector 8, 128 Kbytes  */
#define ADDR_FLASH_SECTOR_9      ((uint32_t)0x080A0000) 	/* Base address of Sector 9, 128 Kbytes  */
#define ADDR_FLASH_SECTOR_10     ((uint32_t)0x080C0000) 	/* Base address of Sector 10, 128 Kbytes  */
#define ADDR_FLASH_SECTOR_11      ((uint32_t)0x080E0000) 	/* Base address of Sector 11, 128 Kbytes  */

//读取指定地址的字(32位数据) 
//faddr:读地址 
//返回值:对应数据.
uint32_t STMFLASH_ReadWord(uint32_t  faddr)
{
   return *(__IO uint8_t*)faddr; 
}
 
//获取某个地址所在的flash扇区
//addr:flash地址
//返回值:0~11,即addr所在的扇区
///**
//  * 函数功能: 根据输入的地址给出它所在的sector
//  * 输入参数: Address flash地址
//  * 返 回 值: 无
//  * 说    明: 无
//  */
uint32_t GetSector(uint32_t Address)
{
  uint32_t sector = 0;
  
  if((Address < ADDR_FLASH_SECTOR_1) && (Address >= ADDR_FLASH_SECTOR_0))
  {
    sector = FLASH_SECTOR_0;  
  }
  else if((Address < ADDR_FLASH_SECTOR_2) && (Address >= ADDR_FLASH_SECTOR_1))
  {
    sector = FLASH_SECTOR_1;  
  }
  else if((Address < ADDR_FLASH_SECTOR_3) && (Address >= ADDR_FLASH_SECTOR_2))
  {
    sector = FLASH_SECTOR_2;  
  }
  else if((Address < ADDR_FLASH_SECTOR_4) && (Address >= ADDR_FLASH_SECTOR_3))
  {
    sector = FLASH_SECTOR_3;  
  }
  else if((Address < ADDR_FLASH_SECTOR_5) && (Address >= ADDR_FLASH_SECTOR_4))
  {
    sector = FLASH_SECTOR_4;  
  }
  else if((Address < ADDR_FLASH_SECTOR_6) && (Address >= ADDR_FLASH_SECTOR_5))
  {
    sector = FLASH_SECTOR_5;  
  }
  else if((Address < ADDR_FLASH_SECTOR_7) && (Address >= ADDR_FLASH_SECTOR_6))
  {
    sector = FLASH_SECTOR_6;  
  }
  else if((Address < ADDR_FLASH_SECTOR_8) && (Address >= ADDR_FLASH_SECTOR_7))
  {
    sector = FLASH_SECTOR_7;  
  }
  else if((Address < ADDR_FLASH_SECTOR_9) && (Address >= ADDR_FLASH_SECTOR_8))
  {
    sector = FLASH_SECTOR_8;  
  }
  else if((Address < ADDR_FLASH_SECTOR_10) && (Address >= ADDR_FLASH_SECTOR_9))
  {
    sector = FLASH_SECTOR_9;  
  }
  else if((Address < ADDR_FLASH_SECTOR_11) && (Address >= ADDR_FLASH_SECTOR_10))
  {
    sector = FLASH_SECTOR_10;
  }
  else{
    sector = FLASH_SECTOR_11;  
  }
  return sector;
}
static uint32_t GetBank(uint32_t Address){
	if(Address < 0x08080000){
		return FLASH_BANK_1;
	}else{
		return FLASH_BANK_2;
	}
}
//从指定地址开始写入指定长度的数据
//特别注意:因为STM32F4的扇区实在太大,没办法本地保存扇区数据,所以本函数
//         写地址如果非0XFF,那么会先擦除整个扇区且不保存扇区数据.所以
//         写非0XFF的地址,将导致整个扇区数据丢失.建议写之前确保扇区里
//         没有重要数据,最好是整个扇区先擦除了,然后慢慢往后写. 
//该函数对OTP区域也有效!可以用来写OTP区!
 
//WriteAddr:起始地址(此地址必须为4的倍数!!)
//pBuffer:数据指针
//NumToWrite:字(32位)数(就是要写入的32位数据的个数.) 
int STMFLASH_Write(uint32_t  WriteAddr,uint8_t  *pBuffer,uint32_t  NumToWrite)	
{ 
	uint32_t  SectorError=0;
	uint32_t addrx=0;
	uint32_t endaddr=0;
	int result = 0;
	FLASH_EraseInitTypeDef FlashEraseInit;
	HAL_StatusTypeDef FlashStatus = HAL_OK;
	if(WriteAddr<STM32_FLASH_BASE||WriteAddr%4)return -1;	//非法地址
    // ========== 新增：应用程序区域保护检查 ==========
	// 禁止写入应用程序区域（Sector 4-7）和OTA区域（Sector 8-11）
	if(WriteAddr >= APP_PROTECT_START_ADDR && WriteAddr < APP_PROTECT_END_ADDR) {
		printf("Error: Cannot write to protected area (0x%08X)!\r\n", WriteAddr);
		printf("Protected range: 0x%08X - 0x%08X\r\n", APP_PROTECT_START_ADDR, APP_PROTECT_END_ADDR);
		return -1;  // 直接返回，不执行写入操作
	}
	// ========== 保护检查结束 ==========
    
	HAL_FLASH_Unlock();             //解锁	
	addrx=WriteAddr;				//写入的起始地址
	endaddr=WriteAddr+NumToWrite;	//写入的结束地址
    
	if(addrx<0X08100000)
	{
		while(addrx<endaddr)		//扫清一切障碍.(对非FFFFFFFF的地方,先擦除)
		{
			 if(STMFLASH_ReadWord(addrx)!=0XFF)//有非0XFFFFFFFF的地方,要擦除这个扇区
			{   
				FlashEraseInit.TypeErase=FLASH_TYPEERASE_SECTORS;       //擦除类型，扇区擦除 
				FlashEraseInit.Sector= GetSector(addrx);   				//要擦除的扇区
//				FlashEraseInit.Banks = GetBank(addrx);
				FlashEraseInit.NbSectors=1;                   			//一次只擦除一个扇区
				FlashEraseInit.VoltageRange=FLASH_VOLTAGE_RANGE_3;      //电压范围，VCC=2.7~3.6V之间!!
				if(HAL_FLASHEx_Erase(&FlashEraseInit,&SectorError)!=HAL_OK) 
				{
					printf("Flash write Faill!!!\r\n");
					break;//发生错误了	
				}
			}else{
				addrx++;
			}
			FLASH_WaitForLastOperation(FLASH_WAITETIME);                //等待上次操作完成
		}
	}
	FlashStatus=FLASH_WaitForLastOperation(FLASH_WAITETIME);            //等待上次操作完成
	if(FlashStatus==HAL_OK)
	{
		 while(WriteAddr<endaddr)//写数据
		 {
			if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE,WriteAddr,*pBuffer)!=HAL_OK)//写入数据
			{ 
				break;	//写入异常
			}
			WriteAddr++;
			pBuffer++;
		}  
	}
	HAL_FLASH_Lock();           //上锁
	return result;
} 
 
//从指定地址开始读出指定长度的数据
//ReadAddr:起始地址
//pBuffer:数据指针
//NumToRead:字(32位)数
void STMFLASH_Read(uint32_t  ReadAddr,uint8_t  *pBuffer,uint32_t  NumToRead)   	
{
	uint32_t  i;
	for(i=0;i<NumToRead;i++)
	{
		pBuffer[i]=STMFLASH_ReadWord(ReadAddr);//读取4个字节.
		ReadAddr++;//偏移4个字节.	
	}
}



/* 擦除指定地址所在的扇区.
 * Flash 只能把 1 写成 0, 写新记录前必须先擦整个扇区;
 * 原 STMFLASH_Write 只在"目标地址不是 0xFF"时隐式擦除, 无法表达"主动重整记录区". */
void STMFLASH_EraseSector(uint32_t Address)
{
	uint32_t SectorError = 0;
	FLASH_EraseInitTypeDef FlashEraseInit;

	if (Address < STM32_FLASH_BASE || Address >= APP_PROTECT_END_ADDR) {
		printf("Error: Cannot erase protected area (0x%08X)!\r\n", Address);
		return;
	}
	HAL_FLASH_Unlock();
	FlashEraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
	FlashEraseInit.Sector = GetSector(Address);
	FlashEraseInit.NbSectors = 1;
	FlashEraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
	if (HAL_FLASHEx_Erase(&FlashEraseInit, &SectorError) != HAL_OK) {
		printf("Flash erase Faill!!!\r\n");
		HAL_FLASH_Lock();
		return;
	}
	FLASH_WaitForLastOperation(FLASH_WAITETIME);
	HAL_FLASH_Lock();
}

void STMFLASH_Clear_APP2(void){
	uint32_t SectorError=0;
	FLASH_EraseInitTypeDef FlashEraseInit;
	HAL_StatusTypeDef FlashStatus = HAL_OK;
	
	HAL_FLASH_Unlock(); 
	FlashEraseInit.TypeErase=FLASH_TYPEERASE_SECTORS;       //擦除类型，扇区擦除 
	FlashEraseInit.Sector = GetSector(APP_OTA_START_ADDR);  //要擦除的扇区
	FlashEraseInit.NbSectors=4;                   			//连续擦除4个扇区
	FlashEraseInit.VoltageRange=FLASH_VOLTAGE_RANGE_3;      //电压范围，VCC=2.7~3.6V之间!!
	if(HAL_FLASHEx_Erase(&FlashEraseInit,&SectorError)!=HAL_OK) 
	{
		printf("Flash write Faill!!!\r\n");
		HAL_FLASH_Lock();           //上锁
		return;
	}
	FlashStatus=FLASH_WaitForLastOperation(FLASH_WAITETIME);            //等待上次操作完成
	HAL_FLASH_Lock();           //上锁
}




