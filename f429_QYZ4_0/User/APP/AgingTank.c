/**
 * @file    AgingTank.c
 * @brief   困水仓(aging tank)控制
 *
 * 设备与角色(全部由 DeviceConfig 配置口号, 默认 0 = 不接):
 *   A 困水泵      io.aging_pump
 *   B 困水阀      io.aging_valve          (困水仓循环阀, 与主缸补水阀互斥)
 *   C 困水仓补水阀 io.aging_refill_valve
 *   D 困水仓水位   sensor.aging_tank
 *
 * 行为(1 秒一拍):
 *   aging_pump = 0 -> A/B/C 全关, 不补(客户自己关的, 不替他做决定)
 *   aging_pump = 1 -> A 常转
 *                     B = 泵转 && 主缸补水阀没开(补水时中断循环, 水被泵去主缸)
 *                     C: D 缺水持续 10 s -> 开 + 上报 aging_refill=1
 *                        D 有水持续 10 s -> 关 + 上报 aging_refill=0
 *                     C 与主缸补水阀**不互斥**(要边灌边抽, 否则水不够了得重新困水)
 *
 * 上报: aging_refill(变化时), aging_of_water(缺水秒数, 周期上报)
 */
#include "main.h"
#include "rtthread.h"
#include <stdio.h>
#include "aiot_mqtt_data.h"
#include "input_output.h"
#include "dev_cfg.h"

#define AGING_STACK_SIZE     512
#define AGING_PRIORITY       20
/* 防抖时长改成可配(默认 10s/10s), 见 times.aging_refill_* */
#define AGING_REPORT_S       60U    /* aging_of_water 上报周期 */

static rt_thread_t s_aging_tid = RT_NULL;
static uint16_t    s_open_sec = 0U;
static uint16_t    s_low_sec  = 0U;
static uint16_t    s_high_sec = 0U;
static uint16_t    s_report_cnt = 0U;
static uint8_t     s_refill_latched = 0U;	/* 超时保护: 锁存到 D 恢复有水才允许再补 */

static void AgingTank_tick(void)
{
	uint8_t pump;
	uint8_t tank_ok;
	uint8_t level;
	uint8_t refilling;
	uint8_t want_refill;
	char buf[48];

	pump    = (aliot_data.aging_pump != 0U) ? 1U : 0U;
	tank_ok = io_cgq_role_valid(DEV_CGQ_ROLE_AGING_TANK);
	level   = (tank_ok != 0U) ? io_cgq_read_role(DEV_CGQ_ROLE_AGING_TANK) : 0U;	/* 1 = 缺水 */

	/* A 困水泵: 总闸开就一直转(无定时策略) */
	io_dc_write(DEV_DC_ROLE_AGING_PUMP, pump);

	/* B 困水阀(循环阀): 泵转 && 主缸没在补水 -> 开; 主缸补水时关掉, 水改去主缸 */
	refilling = io_dc_read(DEV_DC_ROLE_REFILL_VALVE);
	io_dc_write(DEV_DC_ROLE_AGING_VALVE,
				((pump != 0U) && (refilling == 0U)) ? 1U : 0U);

	/* C 困水仓补水阀: 迟滞 10 s / 10 s; 总闸关 = 全关, 不动 */
	want_refill = aliot_data.aging_refill;
	if ((pump != 0U) && (tank_ok != 0U)) {
		if (level != 0U) {
			if (s_low_sec < 0xFFFFU) { s_low_sec++; }
			s_high_sec = 0U;
		} else {
			if (s_high_sec < 0xFFFFU) { s_high_sec++; }
			s_low_sec = 0U;
		}
		if ((want_refill == 0U) && (s_refill_latched == 0U) &&
			(s_low_sec >= dev_cfg()->aging_refill_low_confirm_sec)) {
			want_refill = 1U;
			s_open_sec   = 0U;
		}
		if ((want_refill != 0U) && (s_high_sec >= dev_cfg()->aging_refill_high_confirm_sec)) {
			want_refill = 0U;
		}
		/* 超时保护: C 开太久就关掉并锁存, 等 D 恢复有水再解锁, 防止一直灌 */
		if (want_refill != 0U) {
			if (s_open_sec < 0xFFFFU) { s_open_sec++; }
			if (s_open_sec >= dev_cfg()->aging_refill_max_run_sec) {
				want_refill = 0U;
				s_refill_latched = 1U;
				rt_kprintf("[AGING] refill timeout (%us), valve C closed until level recovers\r\n",
						   (unsigned)dev_cfg()->aging_refill_max_run_sec);
			}
		}
		if (level == 0U) {
			s_refill_latched = 0U;			/* 有水了 -> 解锁 */
		}
	} else {
		want_refill = 0U;
		s_low_sec   = 0U;
		s_high_sec  = 0U;
		s_open_sec  = 0U;
		s_refill_latched = 0U;
	}
	io_dc_write(DEV_DC_ROLE_AGING_REFILL_VALVE, want_refill);

	/* 不带负载测试时, 靠这一行看 A/B/C 到底有没有按预期动(只在变化时打) */
	{
		static uint8_t last_a = 0xFFU, last_b = 0xFFU, last_c = 0xFFU;

		if ((pump != last_a) || (((pump != 0U) && (refilling == 0U)) ? 1U : 0U) != last_b ||
			(want_refill != last_c)) {
			rt_kprintf("[AGING] A(pump)=%u B(circ)=%u C(refill)=%u level=%u\r\n",
					   (unsigned)pump,
					   (unsigned)(((pump != 0U) && (refilling == 0U)) ? 1U : 0U),
					   (unsigned)want_refill, (unsigned)level);
			last_a = pump;
			last_b = ((pump != 0U) && (refilling == 0U)) ? 1U : 0U;
			last_c = want_refill;
		}
	}

	if (want_refill != aliot_data.aging_refill) {
		aliot_data.aging_refill = want_refill;
		rt_kprintf("[AGING] refill %s\r\n",
				   (want_refill != 0U) ? "start (valve C open)" : "done (valve C closed)");
		Aliyun_Property_Reported((want_refill != 0U) ? "{\"aging_refill\":1}"
													 : "{\"aging_refill\":0}");
	}

	/* aging_of_water: 缺水累计秒数(有水即清零) */
	if ((tank_ok != 0U) && (level != 0U)) {
		if (aliot_data.aging_of_water < 0xFFFFU) { aliot_data.aging_of_water++; }
	} else {
		aliot_data.aging_of_water = 0U;
	}

	if (++s_report_cnt >= AGING_REPORT_S) {
		s_report_cnt = 0U;
		if (tank_ok != 0U) {
			snprintf(buf, sizeof(buf), "{\"aging_of_water\":%u}",
					 (unsigned)aliot_data.aging_of_water);
			Aliyun_Property_Reported(buf);
		}
	}
}

static void AgingTank_entry(void *parameter)
{
	(void)parameter;
	rt_thread_mdelay(500);			/* 等 io 层和配置加载完 */
	for (;;) {
		AgingTank_tick();
		rt_thread_mdelay(1000);
	}
}

int AgingTank_init(void)
{
	s_aging_tid = rt_thread_create("AgingTank", &AgingTank_entry, RT_NULL,
								   AGING_STACK_SIZE, AGING_PRIORITY, 10U);
	if (s_aging_tid != RT_NULL) {
		rt_thread_startup(s_aging_tid);
		return RT_EOK;
	}
	rt_kprintf("[AGING] thread create failed\r\n");
	return -RT_ERROR;
}

INIT_APP_EXPORT(AgingTank_init);
