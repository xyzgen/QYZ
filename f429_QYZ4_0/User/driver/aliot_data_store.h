/**
 ******************************************************************************
 * @file    aliot_data_store.h
 * @brief   aliot_data 的 Flash 存取布局与迁移判定逻辑(纯逻辑, 头文件内联实现)
 * @note    背景: struct Aliot_data 之前发生过字段追加(272 -> 296 字节), 而旧固件
 *          写进 Flash 的记录是按 272 步进排布的。新固件如果还用 sizeof 步进去扫,
 *          读出来的是错位拼接的垃圾, 开机又被 save_aiot_data 写回 Flash 固化,
 *          days_mask / time_param 变成随机值 -> 加热棒/杀菌灯随机时刻动作.
 *          这里用"区域版本头 + 每条记录 CRC"解决:
 *            - 记录区最前面放 Aliot_store_header(magic + version + record_size)
 *            - 头不匹配(首升级/版本变更/记录长度变更) => 整区作废, 走默认值
 *            - 头匹配 => 从最新槽往回找第一条 CRC 通过的记录
 *          每条记录带 4 字节 CRC 是必须的: 写 Flash 掉电会留下"半条记录",
 *          它看起来是"非空槽", 如果直接当最新记录, 用户的策略会被这条残记录
 *          静默吞掉(sanitize 把时间窗归零 -> 设备不动作, 但用户以为设成功了).
 *          CRC 让读路径能识别半写记录并回退到上一条完整记录.
 *          本文件只依赖 stdint/string.h, 不依赖 RT-Thread/HAL, 所以可以在主机侧
 *          (x86 gcc)直接编译做单元测试 —— 迁移逻辑是最容易出错的地方, 必须被自动化
 *          验证, 而不是靠人眼看.
 ******************************************************************************
 */
#ifndef __ALIOT_DATA_STORE_H
#define __ALIOT_DATA_STORE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <string.h>
#include "aliot_data_types.h"

/* "QEZ4" */
#define ALIOT_STORE_MAGIC             0x51445A34UL
/* 记录区格式版本: 记录布局(字段增删/顺序/槽结构)变化时必须 +1.
 * v2: 每槽增加 4 字节 CRC(半写记录检测) */
#define ALIOT_STORE_VERSION           2U
/* 找不到有效记录 */
#define ALIOT_STORE_NOT_FOUND         0xFFFFFFFFUL
/* 每槽额外开销: 4 字节 CRC */
#define ALIOT_STORE_SLOT_OVERHEAD     4U
/* 单条记录上限(写完读回校验用的缓冲), struct Aliot_data 当前 104 字节 */
#define ALIOT_STORE_MAX_RECORD_SIZE   512U
/* 12bit 分钟字段的合法上限: 一天 1440 分钟(00:00 ~ 23:59) */
#define ALIOT_STORE_MINUTE_MAX        1439U
/* days_mask 合法上限: Week[8] 只用 bit0-6, bit7 永远匹配不上任何一天 */
#define ALIOT_STORE_DAYS_MASK_MAX     0x7FU

struct Aliot_store_header {
	uint32_t magic;       /* ALIOT_STORE_MAGIC */
	uint16_t version;     /* ALIOT_STORE_VERSION */
	uint16_t record_size; /* sizeof(struct Aliot_data) */
	uint32_t record_count;/* 已写入记录数(预留) */
	uint32_t reserved;    /* 预留, 保持头部 16 字节对齐 */
};

/* 读取回调: 从记录区的 offset 处读 len 字节, 成功返回 1 */
typedef uint8_t (*aliot_store_read_fn)(void *ctx, uint32_t offset, uint8_t *buf, uint32_t len);

/* CRC32(反射式, 多项式 0xEDB88320), 不用查表: 一条记录 100 多字节,
 * 算一次几十微秒, 完全够用 */
static inline uint32_t aliot_crc32(const uint8_t *data, uint32_t len, uint32_t crc)
{
	uint32_t i;
	int bit;

	crc = ~crc;
	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++) {
			if (crc & 1U) {
				crc = (crc >> 1) ^ 0xEDB88320UL;
			} else {
				crc >>= 1;
			}
		}
	}
	return ~crc;
}

/* 版本头是否与当前固件匹配. record_size 也一起校验:
 * 就算有人改了结构体却忘了改 version, 长度不同也能被挡住 */
static inline uint8_t aliot_store_header_valid(const struct Aliot_store_header *header, uint16_t expect_record_size)
{
	if (header == 0) {
		return 0U;
	}
	if (header->magic != ALIOT_STORE_MAGIC) {
		return 0U;
	}
	if (header->version != (uint16_t)ALIOT_STORE_VERSION) {
		return 0U;
	}
	if (header->record_size != expect_record_size) {
		return 0U;
	}
	return 1U;
}

static inline void aliot_store_make_header(struct Aliot_store_header *header, uint16_t record_size)
{
	if (header == 0) {
		return;
	}
	memset(header, 0, sizeof(*header));
	header->magic = ALIOT_STORE_MAGIC;
	header->version = (uint16_t)ALIOT_STORE_VERSION;
	header->record_size = record_size;
	header->record_count = 0U;
	header->reserved = 0U;
}

/* 一个槽位 = 4 字节 CRC + 记录本体 */
static inline uint32_t aliot_store_slot_size(uint16_t record_size)
{
	return (uint32_t)record_size + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD;
}

/* 记录区能放下多少条记录 */
static inline uint32_t aliot_store_max_records(uint32_t area_size, uint16_t record_size)
{
	if (record_size == 0U) {
		return 0U;
	}
	return area_size / aliot_store_slot_size(record_size);
}

/* 槽位 CRC. 把头的 version/record_size 一起算进去:
 * 头或记录长度一变, 所有旧槽的 CRC 全部失效, 不会出现"旧记录被当成新记录" */
static inline uint32_t aliot_store_slot_crc(const struct Aliot_store_header *header,
											const uint8_t *payload, uint16_t record_size)
{
	uint32_t crc;
	uint8_t meta[4];

	meta[0] = (uint8_t)(header->version & 0xFFU);
	meta[1] = (uint8_t)((header->version >> 8) & 0xFFU);
	meta[2] = (uint8_t)(header->record_size & 0xFFU);
	meta[3] = (uint8_t)((header->record_size >> 8) & 0xFFU);
	crc = aliot_crc32(meta, sizeof(meta), 0xFFFFFFFFU);
	crc = aliot_crc32(payload, (uint32_t)record_size, crc);
	return crc;
}

/* 槽位是否为空(整条都是 0xFF). 只看 CRC 那 4 字节即可:
 * 写了一半的记录 CRC 字段不是 0xFF, 会被当成"占用但损坏"处理 */
static inline uint8_t aliot_store_slot_erased(const uint8_t *probe, uint32_t probe_size)
{
	uint32_t i;

	if (probe == 0) {
		return 1U;
	}
	for (i = 0; i < probe_size; i++) {
		if (probe[i] != 0xFFU) {
			return 0U;
		}
	}
	return 1U;
}

/* 找最后一条 CRC 通过的记录.
 * 记录是追加写的, 所以从最新槽往回找: 遇到空槽说明后面都是空的;
 * 遇到 CRC 不过的槽 = 写 Flash 掉电留下的半条记录, 跳过继续往回找.
 * 找到就把记录本体拷到 payload_out, 返回它在记录区里的偏移;
 * 全部都不合格则返回 ALIOT_STORE_NOT_FOUND(走默认值). */
static inline uint32_t aliot_store_find_latest_valid(aliot_store_read_fn read_fn, void *ctx,
													 uint32_t area_size, uint16_t record_size,
													 const struct Aliot_store_header *header,
													 uint8_t *payload_out)
{
	uint8_t probe[ALIOT_STORE_SLOT_OVERHEAD];
	uint32_t slot_size = aliot_store_slot_size(record_size);
	uint32_t max_records, i, offset;
	uint32_t stored_crc;
	uint32_t expect_crc;

	if (read_fn == 0 || record_size == 0U || header == 0 || payload_out == 0) {
		return ALIOT_STORE_NOT_FOUND;
	}
	max_records = aliot_store_max_records(area_size, record_size);
	for (i = max_records; i > 0U; i--) {
		offset = (i - 1U) * slot_size;
		if (read_fn(ctx, offset, probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD) == 0U) {
			continue;
		}
		if (aliot_store_slot_erased(probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD) != 0U) {
			continue;	/* 空槽: 追加环是从 0 往上填的, 空槽在高索引, 继续往下找 */
		}
		if (read_fn(ctx, offset + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD,
					payload_out, (uint32_t)record_size) == 0U) {
			continue;
		}
		stored_crc = (uint32_t)probe[0]
				   | ((uint32_t)probe[1] << 8)
				   | ((uint32_t)probe[2] << 16)
				   | ((uint32_t)probe[3] << 24);
		expect_crc = aliot_store_slot_crc(header, payload_out, record_size);
		if (stored_crc == expect_crc) {
			return offset;
		}
		/* CRC 不过 = 半写记录, 继续往回找上一条完整的 */
	}
	return ALIOT_STORE_NOT_FOUND;
}

/* 时间字段里的 12bit 分钟是否越界.
 * 关键: 结束分钟 > 1439 时, 分钟版执行器 current>=start && current<=end 会恒真
 * (= 全天开). 例如 0x0FFFF000 = 起始 0 + 结束 4095 -> 一次异常下发就能把
 * 加热棒设成全天开. 所以解析层必须拒, Flash 脏数据也必须归零. */
static inline uint8_t aliot_time_param_out_of_range(uint32_t time_param)
{
	if ((time_param & 0xfffU) > ALIOT_STORE_MINUTE_MAX) {
		return 1U;
	}
	if (((time_param >> 12) & 0xfffU) > ALIOT_STORE_MINUTE_MAX) {
		return 1U;
	}
	return 0U;
}

/* 时间字段越界(脏数据, 例如 0x0FFFF000 的结束分钟 4095)一律归零:
 * 归零后起始==结束, 执行层判定为不在范围内.
 * 注意: 0 本身不是"越界"(它是"未设置"的初值), 保持不动. */
#define ALIOT_STORE_SANITIZE_TP(v)                                    \
	do {                                                                \
		if (aliot_time_param_out_of_range((v)) != 0U) {                 \
			(v) = 0U;                                                   \
		}                                                              \
	} while (0)

/* days_mask 只用 bit0-6, bit7 永远匹配不上任何一天.
 * 钳到 0x7F 让"Flash 里的现值"和"新下发会存的值"一致
 * (旧固件 valueint 截断会存成 44 这种值, 跟新行为对不上) */
#define ALIOT_STORE_SANITIZE_DAYS(v)                                  \
	do {                                                                \
		if ((v) > ALIOT_STORE_DAYS_MASK_MAX) {                          \
			(v) = ALIOT_STORE_DAYS_MASK_MAX;                            \
		}                                                              \
	} while (0)

/* 调度模块兜底: 分钟越界(脏数据)归零; start>end 也归零.
 * 归零后 start==end, 执行层按"空窗口"跳过 -> 与"非法下发被拒"的结论一致.
 * flags 只保留 bit0(开关) + bit1-3(档位), bit4-7 是预留位, 脏数据要清掉. */
static inline void aliot_store_sanitize_module(SchedModule *m)
{
	uint8_t i;

	if (m == 0) {
		return;
	}
	if (m->days_mask > ALIOT_STORE_DAYS_MASK_MAX) {
		m->days_mask = ALIOT_STORE_DAYS_MASK_MAX;
	}
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		if (m->start_min[i] > ALIOT_STORE_MINUTE_MAX) {
			m->start_min[i] = 0U;
		}
		if (m->end_min[i] > ALIOT_STORE_MINUTE_MAX) {
			m->end_min[i] = 0U;
		}
		if (m->start_min[i] > m->end_min[i]) {
			m->start_min[i] = 0U;
			m->end_min[i] = 0U;
		}
	}
	m->flags = (uint8_t)(m->flags & 0x0FU);
}

/* 浮点是否非法(Inf / NaN).
 * 用位比较而不是 x != x: 后者依赖浮点 NaN 语义, 编译器在开启快速数学或做
 * 常量折叠时可能直接优化成恒假, 兜底就悄悄失效了.
 * 0xFFFFFFFF 的位型(旧记录里的填充值)正好是 NaN, 会被这里拦下. */
static inline uint8_t aliot_float_is_invalid(float value)
{
	uint32_t bits;

	memcpy(&bits, &value, sizeof(bits));
	return ((bits & 0x7FFFFFFFU) >= 0x7F800000U) ? 1U : 0U;
}

/* 读不到有效记录(整区作废/空区)时使用的干净默认值 */
static inline void aliot_data_apply_defaults(struct Aliot_data *data)
{
	if (data == 0) {
		return;
	}
	memset(data, 0, sizeof(*data));
	/* 追加字段用 0 表示"不启用": 执行器本身还有 >0 的范围校验
	 * (WaterTiming.c: TargetTemperature>0 && <=50, TargetDO>0 && <=30) */
}

/* 读到记录之后的兜底: 老记录里追加字段是 0xFFFFFFFF, 不处理的话
 * Targetnitrite 会是 NaN, TargetDO/TargetTemperature 会是 -1 */
static inline void aliot_data_sanitize(struct Aliot_data *data)
{
	if (data == 0) {
		return;
	}
	if (data->TargetDO == -1) {
		data->TargetDO = 0;
	}
	if (data->TargetTemperature == -1) {
		data->TargetTemperature = 0;
	}
	if (aliot_float_is_invalid(data->Targetnitrite) != 0U) {
		data->Targetnitrite = 0.0f;	/* NaN / Inf */
	}
	if (data->Targetsalinity == -1) {
		data->Targetsalinity = 0;
	}
	if (data->Once_Rinse == 0xFFU) {
		data->Once_Rinse = 0;
	}
	aliot_store_sanitize_module(&data->Germicidal);
	aliot_store_sanitize_module(&data->Temp5);
	aliot_store_sanitize_module(&data->Temp6);
	aliot_store_sanitize_module(&data->Feed);
	aliot_store_sanitize_module(&data->CirculationPump);
	aliot_store_sanitize_module(&data->WavePump);
}

#ifdef __cplusplus
}
#endif

#endif /* __ALIOT_DATA_STORE_H */
