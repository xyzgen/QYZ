#ifndef __INPUT_OUTPUT_H
#define __INPUT_OUTPUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**************************���? start*******************************/

#define DC1_ON		HAL_GPIO_WritePin(OUT1_GPIO_Port,OUT1_Pin,GPIO_PIN_SET)
#define DC1_OFF		HAL_GPIO_WritePin(OUT1_GPIO_Port,OUT1_Pin,GPIO_PIN_RESET)

/* 读取冲洗泵 DC1 实际状态(用于 Once_Rinse 跑时,其他动作排队等待)
 * 返回 1:DC1 处于 HIGH(冲洗泵开)   返回 0:DC1 处于 LOW(冲洗泵关) */
static inline uint8_t is_wash_pump_on(void){
    return (HAL_GPIO_ReadPin(OUT1_GPIO_Port, OUT1_Pin) == GPIO_PIN_SET) ? 1 : 0;
}
#define DC2_ON		HAL_GPIO_WritePin(OUT2_GPIO_Port,OUT2_Pin,GPIO_PIN_SET)
#define DC2_OFF		HAL_GPIO_WritePin(OUT2_GPIO_Port,OUT2_Pin,GPIO_PIN_RESET)
#define DC3_ON		HAL_GPIO_WritePin(OUT3_GPIO_Port,OUT3_Pin,GPIO_PIN_SET)
#define DC3_OFF		HAL_GPIO_WritePin(OUT3_GPIO_Port,OUT3_Pin,GPIO_PIN_RESET)
#define DC4_ON		HAL_GPIO_WritePin(OUT4_GPIO_Port,OUT4_Pin,GPIO_PIN_SET)
#define DC4_OFF		HAL_GPIO_WritePin(OUT4_GPIO_Port,OUT4_Pin,GPIO_PIN_RESET)
#define DC5_ON		HAL_GPIO_WritePin(OUT5_GPIO_Port,OUT5_Pin,GPIO_PIN_SET)
#define DC5_OFF		HAL_GPIO_WritePin(OUT5_GPIO_Port,OUT5_Pin,GPIO_PIN_RESET)
#define DC6_ON		HAL_GPIO_WritePin(OUT6_GPIO_Port,OUT6_Pin,GPIO_PIN_SET)
#define DC6_OFF		HAL_GPIO_WritePin(OUT6_GPIO_Port,OUT6_Pin,GPIO_PIN_RESET)
#define DC7_ON		HAL_GPIO_WritePin(OUT7_GPIO_Port,OUT7_Pin,GPIO_PIN_SET)
#define DC7_OFF		HAL_GPIO_WritePin(OUT7_GPIO_Port,OUT7_Pin,GPIO_PIN_RESET)
#define DC8_ON		HAL_GPIO_WritePin(OUT8_GPIO_Port,OUT8_Pin,GPIO_PIN_SET)
#define DC8_OFF		HAL_GPIO_WritePin(OUT8_GPIO_Port,OUT8_Pin,GPIO_PIN_RESET)

#define FEED_ON			HAL_GPIO_WritePin(FEED_POWER_GPIO_Port,FEED_POWER_Pin,GPIO_PIN_SET)			//��ιʳ����Դ
#define FEED_OFF		HAL_GPIO_WritePin(FEED_POWER_GPIO_Port,FEED_POWER_Pin,GPIO_PIN_RESET)		//�ر�ιʳ����Դ

#define O2_ON			HAL_GPIO_WritePin(O2_POWER_GPIO_Port,O2_POWER_Pin,GPIO_PIN_SET)				//�������õ�Դ
#define O2_OFF			HAL_GPIO_WritePin(O2_POWER_GPIO_Port,O2_POWER_Pin,GPIO_PIN_RESET)			//�ر������õ�Դ

#define Germicidal_ON	HAL_GPIO_WritePin(Germicidal_POWER_GPIO_Port,Germicidal_POWER_Pin,GPIO_PIN_SET)				//��ɱ���Ƶ�Դ
#define Germicidal_OFF	HAL_GPIO_WritePin(Germicidal_POWER_GPIO_Port,Germicidal_POWER_Pin,GPIO_PIN_RESET)			//�ر�ɱ���Ƶ�Դ



/**************************���?end*********************************/
/**************************����-start*********************************/
#define KEY_REST	HAL_GPIO_ReadPin(KEY_REST_GPIO_Port,KEY_REST_Pin)		//��ǰ���?

#define KEY1		HAL_GPIO_ReadPin(KEY1_GPIO_Port,KEY1_Pin)				//����ñ
#define KEY2		HAL_GPIO_ReadPin(KEY2_GPIO_Port,KEY2_Pin)
#define KEY3		HAL_GPIO_ReadPin(KEY3_GPIO_Port,KEY3_Pin)
#define KEY4		HAL_GPIO_ReadPin(KEY4_GPIO_Port,KEY4_Pin)
#define KEY7		HAL_GPIO_ReadPin(KEY7_GPIO_Port,KEY7_Pin)
#define KEY8		HAL_GPIO_ReadPin(KEY8_GPIO_Port,KEY8_Pin)
#define KEY9		HAL_GPIO_ReadPin(KEY9_GPIO_Port,KEY9_Pin)
#define KEY10		HAL_GPIO_ReadPin(KEY10_GPIO_Port,KEY10_Pin)
#define KEY11		HAL_GPIO_ReadPin(KEY11_GPIO_Port,KEY11_Pin)
#define KEY12		HAL_GPIO_ReadPin(KEY12_GPIO_Port,KEY12_Pin)
#define KEY13		HAL_GPIO_ReadPin(KEY13_GPIO_Port,KEY13_Pin)
#define KEY14		HAL_GPIO_ReadPin(KEY14_GPIO_Port,KEY14_Pin)
#define KEY15		HAL_GPIO_ReadPin(KEY15_GPIO_Port,KEY15_Pin)

#define IN	HAL_GPIO_ReadPin(IN_GPIO_Port,IN_Pin)							//©ˮ

/* �ͻ�����:CGQ1 ˮλ������ȡ��(�˿ͻ���ˮ=1��ȱˮ=0,��ԭ�̼��෴) */
#define CGQ1_INV   1
#if CGQ1_INV
#define CGQ1	(!HAL_GPIO_ReadPin(CGQ1_GPIO_Port,CGQ1_Pin))				//ˮλ(ȡ��)
#else
#define CGQ1	HAL_GPIO_ReadPin(CGQ1_GPIO_Port,CGQ1_Pin)					//ˮλ
#endif
#define CGQ2_INV   1
#if CGQ2_INV
#define CGQ2	(!HAL_GPIO_ReadPin(CGQ2_GPIO_Port,CGQ2_Pin))
#else
#define CGQ2	HAL_GPIO_ReadPin(CGQ2_GPIO_Port,CGQ2_Pin)
#endif
#define CGQ3_INV   1
#if CGQ3_INV
#define CGQ3	(!HAL_GPIO_ReadPin(CGQ3_GPIO_Port,CGQ3_Pin))
#else
#define CGQ3	HAL_GPIO_ReadPin(CGQ3_GPIO_Port,CGQ3_Pin)
#endif
#define CGQ4_INV   1
#if CGQ4_INV
#define CGQ4	(!HAL_GPIO_ReadPin(CGQ4_GPIO_Port,CGQ4_Pin))
#else
#define CGQ4	HAL_GPIO_ReadPin(CGQ4_GPIO_Port,CGQ4_Pin)
#endif
#define CGQ5	HAL_GPIO_ReadPin(CGQ5_GPIO_Port,CGQ5_Pin)
#define CGQ6	HAL_GPIO_ReadPin(CGQ6_GPIO_Port,CGQ6_Pin)
#define CGQ7	HAL_GPIO_ReadPin(CGQ7_GPIO_Port,CGQ7_Pin)
#define CGQ8	HAL_GPIO_ReadPin(CGQ8_GPIO_Port,CGQ8_Pin)
/**************************end*********************************/

void SystemLED_State(uint8_t State);		//

#ifdef __cplusplus
}
#endif

#endif /* __INPUT_OUTPUT_H */

