#ifndef __INPUT_OUTPUT_H
#define __INPUT_OUTPUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "dev_cfg.h"		/* DEV_DC_ROLE_* / DEV_CGQ_ROLE_* */

/* ==========================================================================
 * 运行时可配置的 IO 抽象层 (2026-11)
 *
 * 为什么要多这一层:
 *   以前 "DC1 就是冲洗泵" 是写死在宏里的 —— 换个机型/换个接线就要重新烧固件。
 *   现在业务代码只说"角色"(冲洗泵/强排阀/排污泵...), 具体是第几路 DC 由
 *   配置(dev_cfg.dc_map)决定; 水位传感器的通道和是否取反同理。
 *
 * ★ 电流采样不受影响: DC1_status..DC9_status 报的永远是**物理通道**,
 *   与"这一路现在接的是什么角色"无关(见 docs/cloud_struct_property.md)。
 * ========================================================================== */

/* 按角色驱动 DC 输出(内部查 dc_map; 角色没接口时是空操作) */
/* 角色 -> 物理通道号(0 = 没接, 1..9 = DCx) */
uint8_t io_dc_port(uint8_t role);
void io_dc_write(uint8_t role, uint8_t on);
/* 按角色读 DC 输出的实际电平(用于"冲洗泵还在转吗"这类判断) */
uint8_t io_dc_read(uint8_t role);
/* 物理通道 DC1..DC9 当前是什么角色(0 = 没分配), 用于日志/自检 */
uint8_t io_dc_role_of_port(uint8_t port);

/* 水位传感器: ch = 1..8, 按配置逐路取反 */
uint8_t io_cgq_read(uint8_t ch);
/* 按角色读水位(泵仓/过滤仓/沉淀仓), 通道由 sensor.* 配置决定 */
uint8_t io_cgq_read_role(uint8_t role);
/* 某路水位当前是否取反(自检用) */
uint8_t io_cgq_invert(uint8_t ch);
/* 该角色是否真的接了传感器(通道号非 0). 自动逻辑必须先看它,
 * 否则"没接"会被当成"一直缺水"或"一直有水"从而误动作。 */
uint8_t io_cgq_role_valid(uint8_t role);

/* 三个业务角色的水位(1 = 缺水/无水, 0 = 有水), 语义与旧 CGQ1/CGQ2/CGQ3 一致 */
#define SENSOR_CLEAN_WATER io_cgq_read_role(DEV_CGQ_ROLE_CLEAN_WATER)
#define SENSOR_FILTER     io_cgq_read_role(DEV_CGQ_ROLE_FILTER)
#define SENSOR_SEDIMENT   io_cgq_read_role(DEV_CGQ_ROLE_SEDIMENT)
#define SENSOR_SALT_TANK  io_cgq_read_role(DEV_CGQ_ROLE_SALT_TANK)

/**************************���? start*******************************/

#define DC1_ON		HAL_GPIO_WritePin(OUT1_GPIO_Port,OUT1_Pin,GPIO_PIN_SET)
#define DC1_OFF		HAL_GPIO_WritePin(OUT1_GPIO_Port,OUT1_Pin,GPIO_PIN_RESET)

/* 读取冲洗泵 DC1 实际状态(用于 Once_Rinse 跑时,其他动作排队等待)
 * 返回 1:DC1 处于 HIGH(冲洗泵开)   返回 0:DC1 处于 LOW(冲洗泵关)
 * ★ 2026-11: 冲洗泵接哪一路由配置决定, 这里改成按角色读, 不再写死 OUT1. */
static inline uint8_t is_wash_pump_on(void){
    return io_dc_read(DEV_DC_ROLE_RINSE_PUMP);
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

#define KEY1		HAL_GPIO_ReadPin(KEY1_GPIO_Port,KEY1_Pin)				//����ñ
#define KEY2		HAL_GPIO_ReadPin(KEY2_GPIO_Port,KEY2_Pin)
#define KEY3		HAL_GPIO_ReadPin(KEY3_GPIO_Port,KEY3_Pin)
#define KEY4		HAL_GPIO_ReadPin(KEY4_GPIO_Port,KEY4_Pin)


/* �ͻ�����:CGQ1 ˮλ������ȡ��(�˿ͻ���ˮ=1��ȱˮ=0,��ԭ�̼��෴) */
/* NOTE(2026-11-06): after the inversion below, 1 = NO water, 0 = water present.
 * Waterlevel.c and RinsePump.c rely on this. The old comment said the opposite. */
/* ★ 2026-11: 取反改成**运行时可配**(sensor.cgqN_invert / sensor.cgq_invert_mask).
 *   默认值仍然是 1(取反), 所以默认行为与下面这份历史注释完全一致:
 *   NOTE(2026-11-06): after the inversion below, 1 = NO water, 0 = water present.
 *   Waterlevel.c and RinsePump.c rely on this.
 *   CGQ1..CGQ8 现在一律走 io_cgq_read() —— 通道号和取反都来自配置,
 *   现场换一种浮子(常开/常闭相反)只需要下发一行配置, 不用换固件。 */
#define CGQ1	io_cgq_read(1U)
#define CGQ2	io_cgq_read(2U)
#define CGQ3	io_cgq_read(3U)
#define CGQ4	io_cgq_read(4U)
#define CGQ5	io_cgq_read(5U)
#define CGQ6	io_cgq_read(6U)
#define CGQ7	io_cgq_read(7U)
#define CGQ8	io_cgq_read(8U)
/**************************end*********************************/

void SystemLED_State(uint8_t State);		//

#ifdef __cplusplus
}
#endif

#endif /* __INPUT_OUTPUT_H */

