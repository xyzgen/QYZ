#include "input_output.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* 
*	函数名：SystemLED_State
*	用途：根据状态控制外壳等
*		参数：State
*				1： 联网中							3： 连上阿里云
*				2： 已连上wifi，正在连接阿里云		4： 断网
*				5： OTA升级中
*/
void SystemLED_State(uint8_t State){
	switch(State){
		case 1:{		//联网中						三灯全亮
			HAL_GPIO_WritePin(KEY_R_GPIO_Port,KEY_R_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_G_GPIO_Port,KEY_G_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_Y_GPIO_Port,KEY_Y_Pin,GPIO_PIN_SET);
		}break;
		case 2:{		//已连上wifi，正在连接阿里云	绿灯亮	
			HAL_GPIO_WritePin(KEY_R_GPIO_Port,KEY_R_Pin,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(KEY_G_GPIO_Port,KEY_G_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_Y_GPIO_Port,KEY_Y_Pin,GPIO_PIN_RESET);
		}break;
		case 3:{		//连上阿里云					蓝灯亮
			HAL_GPIO_WritePin(KEY_R_GPIO_Port,KEY_R_Pin,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(KEY_G_GPIO_Port,KEY_G_Pin,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(KEY_Y_GPIO_Port,KEY_Y_Pin,GPIO_PIN_SET);
		}break;
		case 4:{		//断网							红灯亮
			HAL_GPIO_WritePin(KEY_R_GPIO_Port,KEY_R_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_G_GPIO_Port,KEY_G_Pin,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(KEY_Y_GPIO_Port,KEY_Y_Pin,GPIO_PIN_RESET);
		}break;
		case 5:{		//ota							红,绿灯亮
			HAL_GPIO_WritePin(KEY_R_GPIO_Port,KEY_R_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_G_GPIO_Port,KEY_G_Pin,GPIO_PIN_SET);
			HAL_GPIO_WritePin(KEY_Y_GPIO_Port,KEY_Y_Pin,GPIO_PIN_RESET);
		}break;
	}
}

int io_init(void){
	
    return RT_EOK;
}

INIT_APP_EXPORT(io_init);

void out(int argc, char**argv)
{
	char* str = argv[1];	
	uint8_t o1 = atoi(argv[1]);
    uint8_t o2 = atoi(argv[2]);
	uint8_t o3 = atoi(argv[3]);
	if(o1 == 1){
		DC1_ON;
	}else{
		DC1_OFF;
	}
	if(o2 == 1){
		DC2_ON;
	}else{
		DC2_OFF;
	}
	if(o3 == 1){
		DC3_ON;
	}else{
		DC3_OFF;
	}
}

MSH_CMD_EXPORT(out , test LED2);
