#ifndef __VOICE_CTRL_H
#define __VOICE_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"

/* 协议帧常量定义 - 8字节定长协议 */
#define VOICE_HEAD1           0xA5
#define VOICE_HEAD2           0xFA
#define VOICE_TAIL            0xFB
#define VOICE_CMD_FROM_VOICE  0x81U   /* 语音模块→主板 */
#define VOICE_CMD_FROM_BOARD  0x82U   /* 主板→语音模块 */

#define VOICE_FRAME_LEN       8
#define VOICE_FRAME_MAX       12
#define VOICE_MQ_MSG_LEN      (1 + VOICE_FRAME_MAX)

/* B2状态帧(12字节) */
#define VOICE_B2_FRAME_LEN    12
#define VOICE_B2_MAGIC        0xB2

#define VOICE_AQU_FLAG_LOW_WATER   0x01

/* ===================== 语音→主板 命令表 ===================== */
/* 水泵控制 */
#define VOICE_CMD_PUMP_ON          0x02U   /* 打开水泵 */
#define VOICE_CMD_PUMP_OFF         0x03U   /* 关闭水泵 */
#define VOICE_CMD_PUMP_UP          0x04U   /* 水泵档位提高 */
#define VOICE_CMD_PUMP_DOWN        0x05U   /* 水泵档位降低 */

/* 灯光控制 */
#define VOICE_CMD_LIGHT_ON         0x06U   /* 打开灯光 */
#define VOICE_CMD_LIGHT_MODE       0x07U   /* 更换灯光模式 */
#define VOICE_CMD_LIGHT_OFF        0x08U   /* 关闭灯光 */

/* 杀菌灯控制 */
#define VOICE_CMD_GERMICIDAL_ON    0x09U   /* 打开杀菌灯 */
#define VOICE_CMD_GERMICIDAL_OFF   0x0AU   /* 关闭杀菌灯 */

/* 自定义通道控制 */
#define VOICE_CMD_CUSTOM5_ON       0x0BU   /* 打开自定义五 */
#define VOICE_CMD_CUSTOM5_OFF      0x0CU   /* 关闭自定义五 */
#define VOICE_CMD_CUSTOM6_ON       0x0DU   /* 打开自定义六 */
#define VOICE_CMD_CUSTOM6_OFF      0x0EU   /* 关闭自定义六 */
#define VOICE_CMD_CUSTOM7_ON       0x0FU   /* 打开自定义七 */
#define VOICE_CMD_CUSTOM7_OFF      0x10U   /* 关闭自定义七 */

/* 换水/清洁控制 */
#define VOICE_CMD_CHANGE_WATER     0x11U   /* 打开换水 */
#define VOICE_CMD_CLEAN            0x12U   /* 打开清洁 */
#define VOICE_CMD_RATIO_CHANGE     0x13U   /* 按比例换水 */
#define VOICE_CMD_OPTIMAL_WATER    0x14U   /* 最优水质 */

/* 换水比例: 10%-100% */
#define VOICE_CMD_RATIO_10         0x15U   /* 10% */
#define VOICE_CMD_RATIO_20         0x16U   /* 20% */
#define VOICE_CMD_RATIO_30         0x17U   /* 30% */
#define VOICE_CMD_RATIO_40         0x18U   /* 40% */
#define VOICE_CMD_RATIO_50         0x19U   /* 50% */
#define VOICE_CMD_RATIO_60         0x1AU   /* 60% */
#define VOICE_CMD_RATIO_70         0x1BU   /* 70% */
#define VOICE_CMD_RATIO_80         0x1CU   /* 80% */
#define VOICE_CMD_RATIO_90         0x1DU   /* 90% */
#define VOICE_CMD_RATIO_100        0x1EU   /* 100% */

/* 对话回复 */
#define VOICE_CMD_YES              0x1FU   /* 是/确认 */
#define VOICE_CMD_NO               0x20U   /* 否/取消 */

/* 查询控制 */
#define VOICE_CMD_QUERY_STATUS     0x39U   /* 查询鱼缸状态 */
#define VOICE_CMD_PAUSE_CHANGE     0x3AU   /* 暂停换水 */
#define VOICE_CMD_PAUSE_CLEAN      0x3BU   /* 暂停清洁 */

/* 温度/PH查询 */
#define VOICE_CMD_QUERY_TEMP       0x60U   /* 水温查询 */
#define VOICE_CMD_QUERY_PH         0x61U   /* PH/酸碱度查询 */

/* 灯光颜色控制 */
#define VOICE_CMD_LIGHT_RED        0x80U   /* 红色灯光 */
#define VOICE_CMD_LIGHT_GREEN      0x81U   /* 绿色灯光 */
#define VOICE_CMD_LIGHT_BLUE       0x82U   /* 蓝色灯光 */
#define VOICE_CMD_LIGHT_YELLOW     0x83U   /* 黄色灯光 */
#define VOICE_CMD_LIGHT_WHITE      0x84U   /* 白色灯光 */
#define VOICE_CMD_LIGHT_ORANGE     0x85U   /* 橙色灯光 */
#define VOICE_CMD_LIGHT_PURPLE     0x86U   /* 紫色灯光 */
#define VOICE_CMD_LIGHT_PINK       0x87U   /* 粉色灯光 */
#define VOICE_CMD_LIGHT_CYAN       0x88U   /* 青色灯光 */
#define VOICE_CMD_LIGHT_BRIGHTER   0x89U   /* 调亮灯光 */
#define VOICE_CMD_LIGHT_DIMMER     0x8AU   /* 调暗灯光 */

/* ===================== 主板→语音 回复命令表 ===================== */
/* 水泵状态回复 */
#define VOICE_REPLY_PUMP_UP_OK     0x21U   /* 水泵档位已提高 */
#define VOICE_REPLY_PUMP_OFF       0x22U   /* 请先打开水泵 */
#define VOICE_REPLY_PUMP_MAX       0x23U   /* 已经是最高档位 */
#define VOICE_REPLY_PUMP_DOWN_OK   0x24U   /* 水泵档位已降低 */
#define VOICE_REPLY_PUMP_MIN       0x25U   /* 已经是最低档位 */

/* 灯光状态回复 */
#define VOICE_REPLY_LIGHT_MODE_OK  0x26U   /* 灯光模式已切换 */
#define VOICE_REPLY_LIGHT_OFF      0x27U   /* 请先打开灯光 */
#define VOICE_REPLY_LIGHT_BRIGHTER 0x89U   /* 灯光已调亮 */
#define VOICE_REPLY_LIGHT_DIMMER   0x8AU   /* 灯光已调暗 */

/* 换水/清洁对话回复 */
#define VOICE_REPLY_CHANGE_MODE    0x30U   /* 请问是按比例换水还是最优水质 */
#define VOICE_REPLY_RATIO_PROMPT   0x31U   /* 请输入换水比例 */
#define VOICE_REPLY_CONNECT_PROMPT 0x32U   /* 请问是否连接上下水管 */
#define VOICE_REPLY_CHANGE_START   0x33U   /* 换水已开始 */
#define VOICE_REPLY_CHANGE_CANCEL  0x34U   /* 换水已取消 */
#define VOICE_REPLY_CLEAN_START    0x35U   /* 清洁已开始 */
#define VOICE_REPLY_CLEAN_CANCEL   0x36U   /* 清洁已取消 */

/* 温度/PH查询回复帧(12字节) */
#define VOICE_REPLY_TEMP_FRAME_LEN 12
#define VOICE_REPLY_TEMP_MAGIC     0xB3
#define VOICE_REPLY_PH_FRAME_LEN   12
#define VOICE_REPLY_PH_MAGIC       0xB4

/* 同步请求(语音模块上电) */
#define VOICE_CMD_POWER_ON_SYNC    0xFEU

/* 临时开关变量：置1后在判定灯光运行时间时，非灯光运行时间段也能运行灯光 */
/* 在灯光运行时间时自动置零，在用户语音命令改变灯光颜色时置1 */
extern uint8_t voice_light_temp_override;

void voice_send_cmd(uint8_t cmd_id);
void voice_send_temp_reply(int8_t temp_c);
void voice_send_ph_reply(uint16_t ph_cent);
void voice_send_aquarium_b2(uint16_t ph_cent, int8_t temp_c, uint8_t filter_h, uint8_t flags);
void voice_aquarium_push_snapshot(void);
int  voice_ctrl_init(void);

/* 小程序同步设备状态到语音模块 */
void voice_sync_device_change(const char *device_key, uint8_t value);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* __VOICE_CTRL_H */