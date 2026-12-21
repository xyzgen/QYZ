/**
 ******************************************************************************
 * @file    dev_cfg_store.c
 * @brief   设备配置的落地层: Flash 存取 / 云端下发解析 / 回执 / 本地命令
 * @note    分层的理由:
 *            dev_cfg.c   = 纯逻辑(默认值/校验/编解码), 主机侧可单测
 *            本文件      = 与 RT-Thread / Flash / cJSON 打交道
 *          这样"最容易写错的部分(校验与编解码)"能被自动化测试覆盖,
 *          而这里只剩下"搬运"。
 *
 *          ★ 落盘语义(与策略数据一致):
 *            1) 所有修改先发生在**局部副本**上;
 *            2) 落盘成功才切换到生效配置并回执;
 *            3) 落盘失败 -> 一个字节都没生效 -> 不回执(云端超时会重试),
 *               绝不出现"云端显示已设置, 设备却按旧值跑"的假成功。
 ******************************************************************************
 */
#include "dev_cfg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rtthread.h"
#include "cJSON.h"
#include "aiot_mqtt_data.h"
#include "RinsePump.h"		/* g_action_lock: 动作执行中不许改接线 */

/* 回读缓冲: 只装"与默认不同"的项, 一般几十字节.
 * 1280 = 最坏情况(78 项全定制)再把每个引号转义后的量, 留一点余量;
 * 真装不下时 dev_cfg_build_json 返回 -1, 回一条 truncated 让 App 知道要分批读。 */
#define DEV_CFG_READ_MAX  1280U

#define DBG_TAG "dev.cfg"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/* ==========================================================================
 * 双缓冲: 读侧拿到的永远是一份完整配置
 *   - 写侧先把新配置写进"另一槽", 再用一次指针(下标)赋值切过去;
 *   - 读侧只读 s_cfg_slot[s_cfg_index], 不会读到"改了一半"的配置
 *     (时间参数被拆成两个字节写的时候尤其重要)。
 * ========================================================================== */
static struct Dev_cfg s_cfg_slot[2];
static uint8_t s_cfg_index = 0U;
static uint8_t s_cfg_inited = 0U;

/* 落盘用的临时区: 448 字节, 不放在线程栈上(解析线程栈只有 4 KB) */
static struct Aliot_data s_cfg_persist;
static uint8_t s_cfg_persist_busy = 0U;

static int dev_cfg_reset(void);		/* 定义在下面, 回读/命令都会用到 */

static void dev_cfg_publish(const struct Dev_cfg *cfg)
{
	uint8_t next = (uint8_t)(s_cfg_index ^ 1U);

	s_cfg_slot[next] = *cfg;
	s_cfg_index = next;
}

void dev_cfg_boot_init(void)
{
	if (s_cfg_inited != 0U) {
		return;
	}
	dev_cfg_load_defaults(&s_cfg_slot[0]);
	/* 默认值里 profile 已经是本固件编译的机型 */
	dev_cfg_sanitize(&s_cfg_slot[0]);
	s_cfg_index = 0U;
	s_cfg_inited = 1U;
}

const struct Dev_cfg *dev_cfg(void)
{
	if (s_cfg_inited == 0U) {
		/* 开机早期(INIT_BOARD_EXPORT 之前)就被业务代码读到也不会拿到全 0:
		 * 这里就地铺一遍出厂默认值。它是幂等的, 且只可能发生在单线程阶段。 */
		dev_cfg_boot_init();
	}
	return &s_cfg_slot[s_cfg_index];
}



/* ==========================================================================
 * Flash 存取
 * ========================================================================== */

/* 把配置写进当前策略记录并落盘.
 * 配置和策略**同一条记录**, 所以: 配置改了不会把策略弄丢, 策略改了也不会
 * 把配置弄丢 —— 一次 CRC 覆盖两者, 掉电不会出现"配置和策略各写一半". */
static rt_err_t dev_cfg_persist(const struct Dev_cfg *cfg)
{
	int encoded;
	rt_err_t result;

	if (s_cfg_persist_busy != 0U) {
		return -RT_EBUSY;
	}
	s_cfg_persist_busy = 1U;

	s_cfg_persist = aliot_data;		/* 策略部分原样带过去 */
	memset(s_cfg_persist.dev_cfg_blob, 0, DEV_CFG_BLOB_SIZE);
	encoded = dev_cfg_encode(cfg, s_cfg_persist.dev_cfg_blob, (uint16_t)DEV_CFG_BLOB_SIZE);
	if (encoded < 0) {
		rt_kprintf("[CFG] encode failed (%d): too many customized items for %u bytes\r\n",
				   encoded, (unsigned)DEV_CFG_BLOB_SIZE);
		s_cfg_persist_busy = 0U;
		return -RT_ERROR;
	}
	result = aliot_data_save_now(&s_cfg_persist);
	if (result == RT_EOK) {
		aliot_data = s_cfg_persist;
		rt_kprintf("[CFG] persisted: %d bytes of TLV, rev=%u\r\n",
				   encoded, (unsigned)cfg->rev);
	} else {
		rt_kprintf("[CFG] persist FAILED, nothing applied\r\n");
	}
	s_cfg_persist_busy = 0U;
	return result;
}

/* 开机: 把 aliot_data 里那条 blob 解出来变成生效配置.
 * blob 无效(老设备/整区刚被擦) -> 出厂默认, 行为与升级前完全一致. */
void dev_cfg_load_from_aliot(void)
{
	struct Dev_cfg decoded;
	uint8_t status;

	status = dev_cfg_decode(aliot_data.dev_cfg_blob, (uint16_t)DEV_CFG_BLOB_SIZE, &decoded);
	if (status == 0U) {
		dev_cfg_load_defaults(&decoded);
		(void)dev_cfg_sanitize(&decoded);
		rt_kprintf("[CFG] no stored device config -> factory default (%s)\r\n",
				   dev_cfg_profile_name(decoded.profile));
	} else {
		uint16_t fixed = dev_cfg_sanitize(&decoded);

		if (fixed != 0U) {
			rt_kprintf("[CFG] WARNING: stored config had %u out-of-range item(s), clamped\r\n",
					   (unsigned)fixed);
		}
		rt_kprintf("[CFG] loaded: rev=%u, %u item(s) differ from default\r\n",
				   (unsigned)decoded.rev, (unsigned)dev_cfg_custom_count(&decoded));
	}
	dev_cfg_publish(&decoded);
}

/* ==========================================================================
 * 下发解析
 * ========================================================================== */
struct dev_cfg_report {
	uint16_t applied;		/* 认识并写进去的项 */
	uint16_t changed;		/* 值真的变了的项 */
	uint16_t clamped;		/* 超出范围被钳位的项 */
	uint16_t rejected;		/* 不认识/被拒绝的项 */
	uint16_t fixed;			/* 交叉校验修正的项(如两个角色抢同一个 DC 口, 后者被置 0) */
	char     first_error[40];
};

static void dev_cfg_report_error(struct dev_cfg_report *rep, const char *key, const char *why)
{
	if (rep == 0) {
		return;
	}
	rep->rejected++;
	rt_kprintf("[CFG]   %s -> rejected: %s\r\n", key, why);
	if (rep->first_error[0] == '\0') {
		snprintf(rep->first_error, sizeof(rep->first_error), "%s:%s", key, why);
	}
}

/* 把 JSON 叶子转成数字. 返回 0 = 成功. */
static int dev_cfg_json_value(cJSON *leaf, const struct Dev_cfg_item *item, uint32_t *out)
{
	if (cJSON_IsNumber(leaf)) {
		double v = leaf->valuedouble;

		if (v < 0.0) {
			*out = 0U;			/* 负数按 0 处理, 随后被钳到 min */
			return 1;			/* 1 = 被钳位过 */
		}
		if (v > 4294967295.0) {
			*out = 0xFFFFFFFFUL;
			return 1;
		}
		*out = (uint32_t)v;
		return 0;
	}
	if (cJSON_IsBool(leaf)) {
		*out = cJSON_IsTrue(leaf) ? 1U : 0U;
		return 0;
	}
	if (cJSON_IsString(leaf)) {
		const char *s = leaf->valuestring;

		if (dev_cfg_item_value(item, s, out) == 0) {
			return 0;
		}
		/* 字符串 "0"/"1"/"60" 也收: 有些前端只会发字符串 */
		*out = (uint32_t)strtoul(s, 0, 0);
		return 0;
	}
	return -1;
}

static void dev_cfg_apply_one(const char *path, cJSON *leaf, struct Dev_cfg *cand,
							  struct dev_cfg_report *rep, uint8_t local)
{
	const struct Dev_cfg_item *item;
	uint32_t value;
	uint32_t before;
	uint32_t after;
	uint32_t wanted;
	int clamp_flag;

	item = dev_cfg_find_item(path);
	if (item == 0) {
		dev_cfg_report_error(rep, path, "unknown");
		return;
	}
	if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
		dev_cfg_report_error(rep, path, "readonly");
		return;
	}
	if (((item->flags & DEV_CFG_F_FACTORY) != 0U) && (local == 0U)) {
		dev_cfg_report_error(rep, path, "factory-only");
		return;
	}
	clamp_flag = dev_cfg_json_value(leaf, item, &value);
	if (clamp_flag < 0) {
		dev_cfg_report_error(rep, path, "bad-type");
		return;
	}
	before = dev_cfg_item_get(cand, item);
	wanted = value;
	(void)dev_cfg_item_set(cand, item, value);
	after = dev_cfg_item_get(cand, item);
	if (after != wanted) {
		rep->clamped++;		/* 送进来的和真正生效的不一样 = 被钳过 */
	}
	if (after != before) {
		rep->changed++;
	}
	rep->applied++;

	/* ★ 逐项打印(2026-11-24 现场反馈加的): 只有一句
	 *   "[CFG] apply: ok=2 chg=0 ..." 时, 现场根本看不出"到底哪两个键、值是多少、
	 *   为什么没变". 这里每个出现过的键都打一行, 三种情况分开:
	 *     变了     -> key: 旧 -> 新
	 *     被钳位   -> key: 旧 -> 生效值 (clamped from 请求值)
	 *     没变     -> key = 值 (unchanged)   ← chg=0 的原因就在这
	 *   profile 打名字(fresh_embedded/...), 打数字没法看。 */
	if (item->id == 0x0001U) {
		rt_kprintf("[CFG]   profile: %s -> %s%s\r\n",
				   dev_cfg_profile_name((uint8_t)before),
				   dev_cfg_profile_name((uint8_t)after),
				   (after == before) ? "  (unchanged)" : "");
	} else if (after != wanted) {
		rt_kprintf("[CFG]   %s: %lu -> %lu  (clamped from %lu)\r\n",
				   path, (unsigned long)before, (unsigned long)after, (unsigned long)wanted);
	} else if (after != before) {
		rt_kprintf("[CFG]   %s: %lu -> %lu\r\n",
				   path, (unsigned long)before, (unsigned long)after);
	} else {
		rt_kprintf("[CFG]   %s = %lu  (unchanged)\r\n", path, (unsigned long)after);
	}
}

/* 递归展开 JSON. 支持任意层级(最多 3 层), 叶子按 "组.键" 匹配配置项,
 * 也接受不带分组的短名字。 */
static void dev_cfg_walk(cJSON *obj, const char *prefix, struct Dev_cfg *cand,
						 struct dev_cfg_report *rep, uint8_t local, uint8_t depth)
{
	cJSON *child;
	char path[56];

	if ((obj == 0) || (depth > 3U) || !cJSON_IsObject(obj)) {
		return;
	}
	for (child = obj->child; child != 0; child = child->next) {
		if (child->string == 0) {
			continue;
		}
		if ((prefix != 0) && (prefix[0] != '\0')) {
			snprintf(path, sizeof(path), "%s.%s", prefix, child->string);
		} else {
			snprintf(path, sizeof(path), "%s", child->string);
		}
		if (cJSON_IsObject(child)) {
			dev_cfg_walk(child, path, cand, rep, local, (uint8_t)(depth + 1U));
		} else {
			dev_cfg_apply_one(path, child, cand, rep, local);
		}
	}
}

/* 这一路下发是否动了接线/传感器/机型(执行中不允许改) */
static uint8_t dev_cfg_is_hardware_path(const char *path)
{
	return (strncmp(path, "io.", 3U) == 0)
		|| (strncmp(path, "sensor.", 7U) == 0)
		|| (strcmp(path, "profile") == 0);
}

static uint8_t dev_cfg_payload_touches_hardware(cJSON *obj, uint8_t depth)
{
	cJSON *child;
	char path[56];

	if ((obj == 0) || (depth > 3U) || !cJSON_IsObject(obj)) {
		return 0U;
	}
	for (child = obj->child; child != 0; child = child->next) {
		if (child->string == 0) {
			continue;
		}
		snprintf(path, sizeof(path), "%s", child->string);
		if (cJSON_IsObject(child)) {
			/* 组名 + 子项: "io.wash_pump" 之类的整体判断 */
			if (dev_cfg_is_hardware_path(path)) {
				return 1U;
			}
			if (dev_cfg_payload_touches_hardware(child, (uint8_t)(depth + 1U)) != 0U) {
				return 1U;
			}
		} else if (dev_cfg_is_hardware_path(path)) {
			return 1U;
		} else {
			const struct Dev_cfg_item *item = dev_cfg_find_item(path);

			if ((item != 0) && ((item->flags & DEV_CFG_F_DANGER) != 0U)) {
				return 1U;
			}
		}
	}
	return 0U;
}

/* 组装回执. 用**字符串**属性而不是结构体属性:
 * 阿里云物模型里结构体属性的每个子字段都要先建好, 否则整条上报被拒(5092);
 * 一个 string 属性最省事, 云端建一个 `DeviceConfig`(string, 读写) 即可。 */
#define DEV_CFG_ACK_MAX 1400U    /* 状态串 + 生效配置(转义后) */
#define DEV_CFG_ACK_BODY  900U     /* 配置 JSON 原样缓冲 */

static void dev_cfg_ack(const struct Dev_cfg *cfg, const struct dev_cfg_report *rep,
						const char *status, char *buf, uint16_t len)
{
	const char *err = (rep->first_error[0] != '\0') ? rep->first_error : "-";
	static char body[DEV_CFG_ACK_BODY];
	int n, m;
	uint16_t pos, i;

	/* 状态串: 保留 rev/ok/chg/... 便于排错, 末尾**拼上当前生效配置**,
	 * 这样云端 DeviceConfig 的值既是回执也是配置(一处即可看到结果)。 */
	n = snprintf(buf, len, "{\"DeviceConfig\":\"%s rev=%u ok=%u chg=%u rej=%u clamp=%u fix=%u err=%s",
				 status, (unsigned)cfg->rev, (unsigned)rep->applied, (unsigned)rep->changed,
				 (unsigned)rep->rejected, (unsigned)rep->clamped, (unsigned)rep->fixed, err);
	if (n < 0) {
		return;
	}
	pos = ((uint16_t)n < len) ? (uint16_t)n : (uint16_t)(len - 1U);

	m = dev_cfg_build_json(cfg, body, (uint16_t)sizeof(body));
	if ((m > 0) && ((uint32_t)pos + 3U + (uint32_t)m < (uint32_t)len)) {
		buf[pos++] = ' ';
		buf[pos++] = '|';
		buf[pos++] = ' ';
		for (i = 0U; i < (uint16_t)m; i++) {
			if (body[i] == '\"') {
				buf[pos++] = '\\';
			}
			buf[pos++] = body[i];
		}
		buf[pos++] = '\"';
		buf[pos++] = '}';
		buf[pos] = '\0';
		return;
	}
	if ((uint32_t)pos + 2U < (uint32_t)len) {
		buf[pos++] = '\"';
		buf[pos++] = '}';
		buf[pos] = '\0';
	}
}


/* 核心: 解析 -> 候选 -> 校验 -> 落盘 -> 生效 -> 回执.
 * 返回 0 = 已生效(或值本来就没变), <0 = 失败(一个字节都没改). */
static int dev_cfg_apply_object(cJSON *obj, uint8_t local)
{
	struct Dev_cfg cand;
	struct dev_cfg_report rep;
	const struct Dev_cfg *cur = dev_cfg();
	static char ack[DEV_CFG_ACK_MAX];

	memset(&rep, 0, sizeof(rep));
	cand = *cur;

	/* 动作执行中不许改接线/机型: 一个阀门正开着的时候把它那一路重新映射,
	 * 就等于"关不掉了". 等动作跑完再下发即可。 */
	if ((dev_cfg_payload_touches_hardware(obj, 0U) != 0U) && (g_action_lock != 0U)) {
		rt_kprintf("[CFG] REJECTED: action in progress (g_action_lock=1), retry when idle\r\n");
		dev_cfg_ack(cur, &rep, "busy", ack, (uint16_t)sizeof(ack));
		if (cur->ack_enable != 0U) {
			Aliyun_Property_Reported(ack);
		}
		return -1;
	}

	dev_cfg_walk(obj, "", &cand, &rep, local, 0U);

	if ((rep.applied == 0U) && (rep.rejected != 0U)) {
		rt_kprintf("[CFG] nothing recognized (%u rejected), first=%s\r\n",
				   (unsigned)rep.rejected, rep.first_error);
		dev_cfg_ack(cur, &rep, "err", ack, (uint16_t)sizeof(ack));
		if (cur->ack_enable != 0U) {
			Aliyun_Property_Reported(ack);
		}
		return -1;
	}

	rep.fixed = dev_cfg_sanitize(&cand);
	if (rep.fixed != 0U) {
		rt_kprintf("[CFG] sanitized %u cross-field problem(s)\r\n", (unsigned)rep.fixed);
	}

	/* 单机型固件不允许把机型切到另一个分支: 那些状态机根本没编进来,
	 * 切过去只会"配置说自己是魔方, 跑的还是淡水预埋的时序" —— 比拒绝更危险。 */
	if (cand.profile != dev_cfg_build_profile()) {
		rt_kprintf("[CFG] profile '%s' rejected: this firmware is built for '%s'."
				   " Rebuild with SYS_TYPE_MULTI to switch at runtime.\r\n",
				   dev_cfg_profile_name(cand.profile),
				   dev_cfg_profile_name(dev_cfg_build_profile()));
		dev_cfg_report_error(&rep, "profile", "wrong-build");
		dev_cfg_ack(cur, &rep, "err", ack, (uint16_t)sizeof(ack));
		if (cur->ack_enable != 0U) {
			Aliyun_Property_Reported(ack);
		}
		return -1;
	}

	rt_kprintf("[CFG] apply: ok=%u chg=%u rej=%u clamp=%u fix=%u\r\n",
			   (unsigned)rep.applied, (unsigned)rep.changed, (unsigned)rep.rejected,
			   (unsigned)rep.clamped, (unsigned)rep.fixed);

	if ((rep.changed == 0U) && (rep.fixed == 0U)) {
		/* 值没变: 不写 Flash(省一次擦除周期), 但仍回执告诉云端"已经是这个值" */
		rt_kprintf("[CFG] nothing changed -> no flash write (all values already match)\r\n");
		dev_cfg_ack(cur, &rep, "ok", ack, (uint16_t)sizeof(ack));
		if (cur->ack_enable != 0U) {
			Aliyun_Property_Reported(ack);
		}
		return 0;
	}

	cand.magic = DEV_CFG_MAGIC;
	cand.layout = DEV_CFG_LAYOUT;
	cand.rev = (uint16_t)(cur->rev + 1U);

	if (dev_cfg_persist(&cand) != RT_EOK) {
		/* 不回执: 云端会超时重试, 比拿到假成功强(与策略下发的处理一致) */
		return -1;
	}
	dev_cfg_publish(&cand);
	rt_kprintf("[CFG] applied: rev=%u profile=%s dc[w=%u f=%u s=%u b=%u r=%u bw=%u]\r\n",
			   (unsigned)cand.rev, dev_cfg_profile_name(cand.profile),
			   (unsigned)cand.dc_map[DEV_DC_ROLE_RINSE_PUMP],
			   (unsigned)cand.dc_map[DEV_DC_ROLE_DRAINAGE_VALVE],
			   (unsigned)cand.dc_map[DEV_DC_ROLE_DRAINAGE_PUMP],
			   (unsigned)cand.dc_map[DEV_DC_ROLE_BACKWATER_VALVE],
			   (unsigned)cand.dc_map[DEV_DC_ROLE_REFILL_VALVE],
			   (unsigned)cand.dc_map[DEV_DC_ROLE_FORCE_VALVE]);

	dev_cfg_ack(&cand, &rep, "ok", ack, (uint16_t)sizeof(ack));
	if (cand.ack_enable != 0U) {
		Aliyun_Property_Reported(ack);
	}
	return 0;
}

/* 回读: 把"这台机器被改过什么"回给 App.
 *   {"DeviceConfig":{"read":1}}   -> {"DeviceConfig":"{\"rev\":..,\"profile\":..,\"custom\":{..}}"}
 * 注意外层仍然是 string 属性, 里面才是 JSON: 这样云端只需要建一个 string 属性,
 * 不用把 70 多个配置项逐个建成物模型字段。 */
/* 联网后主动上报一次当前配置; {"read":1} 也复用它(格式完全一致) */
void dev_cfg_report_now(void)
{
	const struct Dev_cfg *cfg = dev_cfg();
	/* 静态缓冲: 1.5 KB 放在解析线程(4 KB 栈)上太奢侈, 而且这条路径只有
	 * 解析线程和 shell 会走, 不存在并发。 */
	static char body[DEV_CFG_READ_MAX];
	static char payload[DEV_CFG_READ_MAX + 32U];
	int len;

	len = dev_cfg_build_json(cfg, body, (uint16_t)sizeof(body));
	if (len < 0) {
		rt_kprintf("[CFG] read: %u custom item(s), too many to fit the reply buffer\r\n",
				   (unsigned)dev_cfg_custom_count(cfg));
		/* 截断也要回一个, 否则 App 一直转圈 */
		snprintf(payload, sizeof(payload),
				 "{\"DeviceConfig\":\"truncated rev=%u custom=%u\"}",
				 (unsigned)cfg->rev, (unsigned)dev_cfg_custom_count(cfg));
		Aliyun_Property_Reported(payload);
		return;
	}
	/* 内层 JSON 里的双引号要转义才能塞进 JSON 字符串 */
	{
		uint16_t i;
		uint16_t out = 0U;

		out = (uint16_t)snprintf(payload, sizeof(payload), "{\"DeviceConfig\":\"");
		for (i = 0U; (i < (uint16_t)len) && ((out + 3U) < (uint16_t)sizeof(payload)); i++) {
			if (body[i] == '"') {
				payload[out++] = '\\';
			}
			payload[out++] = body[i];
		}
		snprintf(payload + out, sizeof(payload) - out, "\"}");
	}
	rt_kprintf("[CFG] report: %d bytes\r\n", len);
	Aliyun_Property_Reported(payload);
}

int dev_cfg_handle_property(struct cJSON *value, uint8_t local)
{
	cJSON *inner = 0;
	cJSON *op;
	int result;

	if (value == 0) {
		return -1;
	}
	if (cJSON_IsString(value) && (value->valuestring != 0)) {
		/* 云端把 DeviceConfig 定义成 string 时, 里面装的是 JSON 文本 */
		inner = cJSON_Parse(value->valuestring);
		if (inner == 0) {
			rt_kprintf("[CFG] payload is a string but not valid JSON\r\n");
			return -1;
		}
		result = dev_cfg_handle_property(inner, local);
		cJSON_Delete(inner);
		return result;
	}
	if (!cJSON_IsObject(value)) {
		rt_kprintf("[CFG] payload must be an object or a JSON string\r\n");
		return -1;
	}

	/* 三个"命令"型请求, 不是配置项 */
	op = cJSON_GetObjectItem(value, "read");
	if ((op != 0) && cJSON_IsNumber(op) && (op->valueint != 0)) {
		dev_cfg_report_now();
		return 0;
	}
	op = cJSON_GetObjectItem(value, "reset");
	if ((op != 0) && cJSON_IsNumber(op) && (op->valueint != 0)) {
		return dev_cfg_reset();
	}
	return dev_cfg_apply_object(value, local);
}

/* ==========================================================================
 * 回读: 只输出"与出厂默认不同"的项
 *   绝大多数设备是空字符串; 现场要的就是"这台机器被改过什么".
 * ========================================================================== */
uint16_t dev_cfg_custom_count(const struct Dev_cfg *cfg)
{
	uint16_t i;
	uint16_t count = 0U;

	if (cfg == 0) {
		return 0U;
	}
	for (i = 0U; i < dev_cfg_item_count; i++) {
		const struct Dev_cfg_item *item = &dev_cfg_items[i];

		if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
			continue;
		}
		if (dev_cfg_item_get(cfg, item) != dev_cfg_default_of(item)) {
			count++;
		}
	}
	return count;
}

int dev_cfg_build_json(const struct Dev_cfg *cfg, char *buf, uint16_t len)
{
	uint16_t used = 0U;
	uint16_t i;
	int w;
	char cur[8] = "";			/* 当前打开的组名("" = 顶层) */
	uint8_t group_open = 0U;
	uint8_t first_in_group = 1U;
	uint8_t has_any = 0U;

	if ((cfg == 0) || (buf == 0) || (len < 4U)) {
		return -1;
	}
	w = snprintf(buf, len, "{\"rev\":%u,\"profile\":\"%s\",\"custom\":{",
				 (unsigned)cfg->rev, dev_cfg_profile_name(cfg->profile));
	if ((w < 0) || ((uint16_t)w >= len)) {
		return -1;
	}
	used = (uint16_t)w;

	/* 按 "组.键" 分组输出: custom.io / custom.sensor / custom.times ...,
	 * 和下发的格式一致, 也更好读。表里没有点的键(ack_enable/feat_mask)平铺。 */
	for (i = 0U; i < dev_cfg_item_count; i++) {
		const struct Dev_cfg_item *item = &dev_cfg_items[i];
		uint32_t value;
		const char *dot;
		const char *leaf;
		char grp[8];

		if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
			continue;
		}
		value = dev_cfg_item_get(cfg, item);
		if (value == dev_cfg_default_of(item)) {
			continue;
		}

		dot = strchr(item->key, '.');
		if (dot != 0) {
			uint16_t glen = (uint16_t)(dot - item->key);
			if (glen >= sizeof(grp)) {
				glen = (uint16_t)(sizeof(grp) - 1U);
			}
			memcpy(grp, item->key, glen);
			grp[glen] = '\0';
			leaf = dot + 1;
		} else {
			grp[0] = '\0';
			leaf = item->key;
		}

		if (strcmp(grp, cur) != 0) {
			if (group_open != 0U) {
				w = snprintf(buf + used, (size_t)(len - used), "}");
				if ((w < 0) || ((uint16_t)(used + w) >= len)) {
					return -1;
				}
				used = (uint16_t)(used + w);
				group_open = 0U;
			}
			if (grp[0] != '\0') {
				w = snprintf(buf + used, (size_t)(len - used), "%s\"%s\":{",
							 (has_any != 0U) ? "," : "", grp);
				if ((w < 0) || ((uint16_t)(used + w) >= len)) {
					return -1;
				}
				used = (uint16_t)(used + w);
				group_open = 1U;
			} else if (has_any != 0U) {
				w = snprintf(buf + used, (size_t)(len - used), ",");
				if ((w < 0) || ((uint16_t)(used + w) >= len)) {
					return -1;
				}
				used = (uint16_t)(used + w);
			}
			(void)strncpy(cur, grp, sizeof(cur) - 1U);
			cur[sizeof(cur) - 1U] = '\0';
			first_in_group = 1U;
			has_any = 1U;
		}

		w = snprintf(buf + used, (size_t)(len - used), "%s\"%s\":%u",
					 (first_in_group != 0U) ? "" : ",", leaf, (unsigned)value);
		if ((w < 0) || ((uint16_t)(used + w) >= len)) {
			return -1;
		}
		used = (uint16_t)(used + w);
		first_in_group = 0U;
		has_any = 1U;		/* 关键: 顶层(无点)键也要算"已有内容", 否则下个组会少一个逗号 */
	}

	if (group_open != 0U) {
		w = snprintf(buf + used, (size_t)(len - used), "}");
		if ((w < 0) || ((uint16_t)(used + w) >= len)) {
			return -1;
		}
		used = (uint16_t)(used + w);
	}
	w = snprintf(buf + used, (size_t)(len - used), "}}");
	if ((w < 0) || ((uint16_t)(used + w) >= len)) {
		return -1;
	}
	return (int)(used + (uint16_t)w);
}

/* ==========================================================================
 * 本地命令(产线 / 调试用)
 *   cfg                 看状态
 *   cfg get <key>       读一项
 *   cfg set <key>=<val> 改一项(本地允许改 factory-only 的项)
 *   cfg reset           恢复出厂默认
 *   cfg save            强制把当前配置重写一遍
 * ========================================================================== */
static void cfg_print_status(void)
{
	const struct Dev_cfg *cfg = dev_cfg();

	rt_kprintf("profile : %s (built for %s)\r\n",
			   dev_cfg_profile_name(cfg->profile),
			   dev_cfg_profile_name(dev_cfg_build_profile()));
	rt_kprintf("rev     : %u\r\n", (unsigned)cfg->rev);
	rt_kprintf("custom  : %u item(s) differ from default\r\n",
			   (unsigned)dev_cfg_custom_count(cfg));
	rt_kprintf("feat    : 0x%04X\r\n", (unsigned)cfg->feat_mask);
	rt_kprintf("dc map  : wash=%u filter=%u sewage=%u backwater=%u refill=%u backwash=%u temp6=%u temp5=%u germ=%u\r\n",
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_RINSE_PUMP],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_DRAINAGE_VALVE],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_DRAINAGE_PUMP],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_BACKWATER_VALVE],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_REFILL_VALVE],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_FORCE_VALVE],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_TEMP6],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_TEMP5],
			   (unsigned)cfg->dc_map[DEV_DC_ROLE_GERMICIDAL]);
	rt_kprintf("sensors : clean=CGQ%u filter=CGQ%u sediment=CGQ%u salt=CGQ%u invert=0x%02X\r\n",
			   (unsigned)cfg->cgq_map[DEV_CGQ_ROLE_CLEAN_WATER],
			   (unsigned)cfg->cgq_map[DEV_CGQ_ROLE_FILTER],
			   (unsigned)cfg->cgq_map[DEV_CGQ_ROLE_SEDIMENT],
			   (unsigned)cfg->cgq_map[DEV_CGQ_ROLE_SALT_TANK],
			   (unsigned)cfg->cgq_inv_mask);
	rt_kprintf("runtime : aging_pump=%u aging_refill=%u aging_of_water=%u smart_force=%u WorkMode=%u\r\n",
			   (unsigned)aliot_data.aging_pump, (unsigned)aliot_data.aging_refill,
			   (unsigned)aliot_data.aging_of_water, (unsigned)aliot_data.smart_force,
			   (unsigned)aliot_data.WorkMode);
	rt_kprintf("times   : rinse=%us backwash_int=%us sewage_wait=%us tail_m=%us tail_a=%us\r\n",
			   (unsigned)cfg->rinse_pump_sec, (unsigned)cfg->backwash_interval_sec,
			   (unsigned)cfg->backwash_sewage_wait_sec,
			   (unsigned)cfg->backwash_tail_manual_sec,
			   (unsigned)cfg->backwash_tail_auto_sec);
	rt_kprintf("          auto_rinse_int=%us change_valve_wait=%us pulse=%u/%u/%us final=%us\r\n",
			   (unsigned)cfg->auto_rinse_interval_sec, (unsigned)cfg->change_valve_wait_sec,
			   (unsigned)cfg->change_pulse_start_sec, (unsigned)cfg->change_pulse_period_sec,
			   (unsigned)cfg->change_pulse_on_sec, (unsigned)cfg->change_final_rinse_sec);
}

static int dev_cfg_local_set(const char *key_value)
{
	struct Dev_cfg cand;
	struct dev_cfg_report rep;
	const struct Dev_cfg *cur = dev_cfg();
	const char *eq;
	char key[48];
	uint32_t value;
	const struct Dev_cfg_item *item;
	int rc;

	if (key_value == 0) {
		return -1;
	}
	eq = strchr(key_value, '=');
	if (eq == 0) {
		rt_kprintf("usage: cfg set <key>=<value>\r\n");
		return -1;
	}
	if ((uint16_t)(eq - key_value) >= (uint16_t)sizeof(key)) {
		return -1;
	}
	memcpy(key, key_value, (size_t)(eq - key_value));
	key[eq - key_value] = '\0';
	value = (uint32_t)strtoul(eq + 1, 0, 0);

	item = dev_cfg_find_item(key);
	if (item == 0) {
		rt_kprintf("unknown key '%s'\r\n", key);
		return -1;
	}
	memset(&rep, 0, sizeof(rep));
	cand = *cur;
	(void)dev_cfg_item_set(&cand, item, value);
	if (dev_cfg_sanitize(&cand) != 0U) {
		rt_kprintf("value adjusted by cross-field rules\r\n");
	}
	cand.rev = (uint16_t)(cur->rev + 1U);
	rc = (int)dev_cfg_persist(&cand);
	if (rc == 0) {
		dev_cfg_publish(&cand);
		rt_kprintf("%s = %u (rev=%u)\r\n", key, (unsigned)dev_cfg_item_get(&cand, item),
				   (unsigned)cand.rev);
	}
	return rc;
}

static int dev_cfg_reset(void)
{
	struct Dev_cfg def;
	const struct Dev_cfg *cur = dev_cfg();

	dev_cfg_load_defaults(&def);
	def.rev = (uint16_t)(cur->rev + 1U);
	if (dev_cfg_persist(&def) != RT_EOK) {
		return -1;
	}
	dev_cfg_publish(&def);
	rt_kprintf("device config reset to factory default\r\n");
	return 0;
}

static int cfg_cmd(int argc, char **argv)
{
	if ((argc < 2) || (strcmp(argv[1], "show") == 0)) {
		cfg_print_status();
		return 0;
	}
	if (strcmp(argv[1], "get") == 0) {
		const struct Dev_cfg_item *item;

		if (argc < 3) {
			rt_kprintf("usage: cfg get <key>\r\n");
			return -1;
		}
		item = dev_cfg_find_item(argv[2]);
		if (item == 0) {
			rt_kprintf("unknown key '%s'\r\n", argv[2]);
			return -1;
		}
		rt_kprintf("%s = %u (default %u, range %u..%u)\r\n", item->key,
				   (unsigned)dev_cfg_item_get(dev_cfg(), item),
				   (unsigned)dev_cfg_default_of(item),
				   (unsigned)item->min, (unsigned)item->max);
		return 0;
	}
	if (strcmp(argv[1], "set") == 0) {
		if (argc < 3) {
			rt_kprintf("usage: cfg set <key>=<value>\r\n");
			return -1;
		}
		return dev_cfg_local_set(argv[2]);
	}
	if (strcmp(argv[1], "reset") == 0) {
		return dev_cfg_reset();
	}
	if (strcmp(argv[1], "dump") == 0) {
		uint16_t i;

		for (i = 0U; i < dev_cfg_item_count; i++) {
			const struct Dev_cfg_item *item = &dev_cfg_items[i];

			rt_kprintf("%-38s %5u  (def %u)\r\n", item->key,
					   (unsigned)dev_cfg_item_get(dev_cfg(), item),
					   (unsigned)dev_cfg_default_of(item));
		}
		return 0;
	}
	rt_kprintf("usage: cfg [show|dump|get|set|reset]\r\n");
	return -1;
}

MSH_CMD_EXPORT_ALIAS(cfg_cmd, cfg, device config: show/dump/get/set/reset);
