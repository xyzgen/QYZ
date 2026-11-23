/**
 ******************************************************************************
 * @file    io_map.c
 * @brief   角色化 IO 层: 业务只说"冲洗泵/强排阀/过滤仓水位", 具体接第几路由配置决定
 * @note    这一层很薄, 但它是"专属定制"的地基:
 *            - 换机型/换接线 -> 改配置, 不用改业务代码, 更不用重烧
 *            - 电流上报仍然是**物理通道**语义(DC1_status 永远指第 1 路),
 *              与这一路接什么角色无关(见 docs/cloud_struct_property.md)
 *          性能: 每次 GPIO 操作多一次数组查表 + switch. 业务里最密的调用是
 *          状态机 1 Hz / 100 ms 级别, 完全可忽略; 不用函数指针表是为了让
 *          map 文件里每个 DC 口的调用点都还是"看得见的一行 WritePin".
 ******************************************************************************
 */
#include "input_output.h"
#include "dev_cfg.h"
#include "main.h"

/* ==========================================================================
 * DC 输出
 * ========================================================================== */
static uint8_t io_dc_port(uint8_t role)
{
	const struct Dev_cfg *cfg = dev_cfg();

	if (role >= DEV_DC_ROLE_COUNT) {
		return 0U;
	}
	return cfg->dc_map[role];
}

void io_dc_write(uint8_t role, uint8_t on)
{
	GPIO_PinState level = (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

	switch (io_dc_port(role)) {
	case 1U:
		HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, level);
		break;
	case 2U:
		HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, level);
		break;
	case 3U:
		HAL_GPIO_WritePin(OUT3_GPIO_Port, OUT3_Pin, level);
		break;
	case 4U:
		HAL_GPIO_WritePin(OUT4_GPIO_Port, OUT4_Pin, level);
		break;
	case 5U:
		HAL_GPIO_WritePin(OUT5_GPIO_Port, OUT5_Pin, level);
		break;
	case 6U:
		HAL_GPIO_WritePin(OUT6_GPIO_Port, OUT6_Pin, level);
		break;
	case 7U:
		HAL_GPIO_WritePin(OUT7_GPIO_Port, OUT7_Pin, level);
		break;
	case 8U:
		HAL_GPIO_WritePin(OUT8_GPIO_Port, OUT8_Pin, level);
		break;
	case 9U:
		/* 第 9 路是杀菌灯: 物理上是独立的 Germicidal_POWER 引脚,
		 * 不是 OUTx. 老代码里 Germicidal.c 自己写这个脚, 现在也走角色层,
		 * 这样"杀菌灯换一路 DC"只要改配置。 */
		HAL_GPIO_WritePin(Germicidal_POWER_GPIO_Port, Germicidal_POWER_Pin, level);
		break;
	default:
		/* 角色没分配通道(0): 空操作.
		 * 这是"这台机器没有这个器件"的表达方式 —— 换水/反冲洗里那些
		 * 用不到的执行器直接静默不动, 不需要再裁代码。 */
		break;
	}
}

uint8_t io_dc_read(uint8_t role)
{
	switch (io_dc_port(role)) {
	case 1U: return (HAL_GPIO_ReadPin(OUT1_GPIO_Port, OUT1_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 2U: return (HAL_GPIO_ReadPin(OUT2_GPIO_Port, OUT2_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 3U: return (HAL_GPIO_ReadPin(OUT3_GPIO_Port, OUT3_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 4U: return (HAL_GPIO_ReadPin(OUT4_GPIO_Port, OUT4_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 5U: return (HAL_GPIO_ReadPin(OUT5_GPIO_Port, OUT5_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 6U: return (HAL_GPIO_ReadPin(OUT6_GPIO_Port, OUT6_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 7U: return (HAL_GPIO_ReadPin(OUT7_GPIO_Port, OUT7_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 8U: return (HAL_GPIO_ReadPin(OUT8_GPIO_Port, OUT8_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	case 9U: return (HAL_GPIO_ReadPin(Germicidal_POWER_GPIO_Port, Germicidal_POWER_Pin) == GPIO_PIN_SET) ? 1U : 0U;
	default: return 0U;
	}
}

uint8_t io_dc_role_of_port(uint8_t port)
{
	const struct Dev_cfg *cfg = dev_cfg();
	uint8_t role;

	if ((port < 1U) || (port > DEV_DC_PORT_MAX)) {
		return 0U;
	}
	for (role = 1U; role < DEV_DC_ROLE_COUNT; role++) {
		if (cfg->dc_map[role] == port) {
			return role;
		}
	}
	return 0U;
}

/* ==========================================================================
 * 水位传感器
 * ========================================================================== */
uint8_t io_cgq_invert(uint8_t ch)
{
	if ((ch < 1U) || (ch > 8U)) {
		return 0U;
	}
	return (uint8_t)((dev_cfg()->cgq_inv_mask >> (ch - 1U)) & 0x1U);
}

uint8_t io_cgq_read(uint8_t ch)
{
	uint8_t raw;

	switch (ch) {
	case 1U: raw = (HAL_GPIO_ReadPin(CGQ1_GPIO_Port, CGQ1_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 2U: raw = (HAL_GPIO_ReadPin(CGQ2_GPIO_Port, CGQ2_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 3U: raw = (HAL_GPIO_ReadPin(CGQ3_GPIO_Port, CGQ3_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 4U: raw = (HAL_GPIO_ReadPin(CGQ4_GPIO_Port, CGQ4_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 5U: raw = (HAL_GPIO_ReadPin(CGQ5_GPIO_Port, CGQ5_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 6U: raw = (HAL_GPIO_ReadPin(CGQ6_GPIO_Port, CGQ6_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 7U: raw = (HAL_GPIO_ReadPin(CGQ7_GPIO_Port, CGQ7_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	case 8U: raw = (HAL_GPIO_ReadPin(CGQ8_GPIO_Port, CGQ8_Pin) == GPIO_PIN_SET) ? 1U : 0U; break;
	default: return 0U;
	}
	/* 取反后语义(与 2026-11-06 定下的老约定一致): 1 = 缺水/无水位, 0 = 有水 */
	return (io_cgq_invert(ch) != 0U) ? (uint8_t)(raw ^ 1U) : raw;
}

uint8_t io_cgq_read_role(uint8_t role)
{
	uint8_t ch;

	if (role >= DEV_CGQ_ROLE_COUNT) {
		return 0U;
	}
	ch = dev_cfg()->cgq_map[role];
	if (ch == 0U) {
		/* 角色没接传感器: 返回 0(= 有水/正常).
		 * 自动逻辑必须同时看 io_cgq_role_valid(), 否则"没接"会被当成
		 * "一直有水"或"一直缺水"从而误动作. */
		return 0U;
	}
	return io_cgq_read(ch);
}

uint8_t io_cgq_role_valid(uint8_t role)
{
	if (role >= DEV_CGQ_ROLE_COUNT) {
		return 0U;
	}
	return (dev_cfg()->cgq_map[role] != 0U) ? 1U : 0U;
}
