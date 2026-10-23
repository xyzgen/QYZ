/* ==========================================================================
 * [DEPRECATED / 未参与 V4 编译] 本文件不在 f429_flsh4_0.uvprojx 里, 不会编进固件.
 * WH-BLE105 模组在新板上是 BOM=no 不贴片, 蓝牙已改由 ESP32-S3 承担.
 * 仅作迁移参考.
 * ==========================================================================
 */

/* WH-BLE105 蓝牙模块驱动 —— QYZ4.0 新板移植
 *
 * 接线与极性说明见同目录 wh-ble105.h 的完整硬件依据表.
 * 新旧板引脚定义一致(旧板 U9 -> 新板 U7), 因此原 wh-ble105.c 的时序可直接沿用,
 * 但重新实现接收链路: 旧实现依赖 rt_mq 在 ISR 里发消息, 且自带一份与
 * json_analysis.c 重复的属性解析; 新实现改为
 *   ISR -> 环形缓冲 -> 工作线程 -> 文本/JSON 解析
 * 且 JSON 属性设置复用现有物模型解析 (aiot_mqtt_receive), 不再重复实现.
 */
#include "wh-ble105.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "rtthread.h"
#include "rthw.h"
#include "usart.h"
#include "aiot_mqtt_data.h"
#include "json_analysis.h"
#include "rtc_ctrl.h"

/* BLE 配网成功后是否自动重启.
 * 旧板 wifi 由 STM32 自己连接, 改完 SSID 必须重启才生效;
 * QYZ4.0 的 Wi-Fi 由 ESP32-S3 网关负责, STM32 侧重启并不能让新 SSID 生效,
 * 因此默认不自动重启, 只保存并打印, 由上位机决定何时重启. */
#ifndef WH_BLE_PROVISION_AUTO_REBOOT
#define WH_BLE_PROVISION_AUTO_REBOOT 0
#endif

#define WH_BLE_PROTO_BUF       1024U

char MAC_DATA[20] = {0};

static uint8_t wh_ble_rx_buffer[WH_BLE_RX_CHUNK];
static uint8_t wh_ble_rx_ring[WH_BLE_RX_RING_SIZE];
static volatile uint16_t wh_ble_rx_head;
static volatile uint16_t wh_ble_rx_tail;
static volatile uint8_t wh_ble_rx_overflow;

static char wh_ble_line[WH_BLE_LINE_MAX];
static uint16_t wh_ble_line_len;
static int32_t wh_ble_brace_depth;
static char wh_ble_text[WH_BLE_TEXT_MAX];
static uint16_t wh_ble_text_len;
static rt_tick_t wh_ble_text_tick;

static uint8_t wh_ble_online;
static rt_mutex_t wh_ble_tx_mutex;

/* AT 等待: 工作线程在等待响应时仍需继续解析接收, 因此期望串由同一线程比对. */
static const char *wh_ble_expect;
static uint8_t wh_ble_expect_hit;

/* ------------------------------------------------------------------ */
/* 环形缓冲 (ISR 写 / 线程读)                                          */
/* ------------------------------------------------------------------ */
static void wh_ble_ring_push(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    if (wh_ble_rx_overflow != 0U) {
        return;
    }
    for (index = 0U; index < length; index++) {
        uint16_t next = (uint16_t)((wh_ble_rx_head + 1U) & (WH_BLE_RX_RING_SIZE - 1U));
        if (next == wh_ble_rx_tail) {
            /* 溢出时丢弃整帧, 由上层重新同步, 不在 ISR 里调用 RT-Thread IPC */
            wh_ble_rx_overflow = 1U;
            return;
        }
        wh_ble_rx_ring[wh_ble_rx_head] = data[index];
        wh_ble_rx_head = next;
    }
}

static int wh_ble_ring_pop(uint8_t *value)
{
    int result = 0;
    rt_base_t level = rt_hw_interrupt_disable();

    if (wh_ble_rx_overflow != 0U) {
        /* 丢帧后重新同步: 清空缓冲并复位行解析状态 */
        wh_ble_rx_tail = wh_ble_rx_head;
        wh_ble_rx_overflow = 0U;
        wh_ble_line_len = 0U;
        wh_ble_brace_depth = 0;
        wh_ble_text_len = 0U;
    } else if (wh_ble_rx_tail != wh_ble_rx_head) {
        *value = wh_ble_rx_ring[wh_ble_rx_tail];
        wh_ble_rx_tail = (uint16_t)((wh_ble_rx_tail + 1U) & (WH_BLE_RX_RING_SIZE - 1U));
        result = 1;
    }
    rt_hw_interrupt_enable(level);
    return result;
}

/* ------------------------------------------------------------------ */
/* 文本字段提取                                                        */
/* ------------------------------------------------------------------ */
/* 取 "KEY:xxx" 中 xxx 的值, 到行尾为止. 成功返回长度, 失败返回 -1. */
static int wh_ble_field(const char *text, const char *key, char *out, uint16_t out_size)
{
    const char *p;
    uint16_t len = 0U;

    if (out_size == 0U) {
        return -1;
    }
    p = strstr(text, key);
    if (p == RT_NULL) {
        out[0] = '\0';
        return -1;
    }
    p += strlen(key);
    while (*p != '\0' && *p != '\n' && *p != '\r' &&
           len < (uint16_t)(out_size - 1U)) {
        out[len++] = *p++;
    }
    out[len] = '\0';
    while (len > 0U && (out[len - 1U] == ' ' || out[len - 1U] == '\t')) {
        out[--len] = '\0';
    }
    return (int)len;
}

/* ------------------------------------------------------------------ */
/* JSON 物模型转发                                                     */
/* ------------------------------------------------------------------ */
/* 手机 APP 通过蓝牙下发的属性设置是裸 params 对象;
 * 复用现有 json_analysis.c 的解析需要标准物模型信封, 这里做一次包装.
 * 若 APP 已经发了带 "params" 的完整信封则原样转发. */
static void wh_ble_forward_json(const char *json, uint16_t length)
{
    char envelope[WH_BLE_PROTO_BUF];
    int written;

    if (length == 0U || length >= sizeof(envelope)) {
        return;
    }
    if (strstr(json, "\"params\"") != RT_NULL) {
        written = snprintf(envelope, sizeof(envelope), "%s", json);
    } else {
        written = snprintf(envelope, sizeof(envelope),
                           "{\"id\":\"ble\",\"version\":\"1.0\","
                           "\"method\":\"thing.service.property.set\",\"params\":%s}",
                           json);
    }
    if (written > 0 && written < (int)sizeof(envelope)) {
        if (json_analysis_ready == 0U) {
            /* 物模型解析线程尚未初始化, 丢弃本次转发, 避免对未初始化事件对象操作 */
            rt_kprintf("[BLE] property set dropped: parser not ready\r\n");
            return;
        }
        aiot_mqtt_receive("/thing/service/property/set",
                          (const uint8_t *)envelope, (uint16_t)written);
        rt_kprintf("[BLE] property set forwarded (%d bytes)\r\n", written);
    }
}

/* ------------------------------------------------------------------ */
/* 文本块扫描: MAC / 配网 / 对时                                        */
/* ------------------------------------------------------------------ */
/* 配网下发格式 (与旧固件一致):
 *   SSID:xxx / PASS:xxx / PRODUCT_KEY:xxx / DEVICE_NAME:xxx / DEVICE_SECRET:xxx / END
 * SSID、PASS、DEVICE_NAME 为必需项; PRODUCT_KEY、DEVICE_SECRET 有则写入;
 * END 是旧格式的结束标记, 但考虑到 APP 可能分片下发且不带 END,
 * 由 require_end 决定是否强制要求 END (空闲 flush 时不要求).
 */
static int wh_ble_apply_provision(void)
{
    char value[64];
    int applied = 0;

    if (strstr(wh_ble_text, "SSID:") == RT_NULL ||
        strstr(wh_ble_text, "PASS:") == RT_NULL ||
        strstr(wh_ble_text, "DEVICE_NAME:") == RT_NULL) {
        return 0;
    }

    if (wh_ble_field(wh_ble_text, "SSID:", value, sizeof(value)) > 0) {
        memset(user_data.WIFI_SSID, 0, sizeof(user_data.WIFI_SSID));
        strncpy(user_data.WIFI_SSID, value, sizeof(user_data.WIFI_SSID) - 1U);
        applied = 1;
    }
    if (wh_ble_field(wh_ble_text, "PASS:", value, sizeof(value)) > 0) {
        memset(user_data.WIFI_PASSWORD, 0, sizeof(user_data.WIFI_PASSWORD));
        strncpy(user_data.WIFI_PASSWORD, value, sizeof(user_data.WIFI_PASSWORD) - 1U);
        applied = 1;
    }
    if (wh_ble_field(wh_ble_text, "DEVICE_NAME:", value, sizeof(value)) > 0) {
        memset(user_data.EXAMPLE_DEVICE_NAME, 0, sizeof(user_data.EXAMPLE_DEVICE_NAME));
        strncpy(user_data.EXAMPLE_DEVICE_NAME, value,
                sizeof(user_data.EXAMPLE_DEVICE_NAME) - 1U);
        applied = 1;
    }
    if (wh_ble_field(wh_ble_text, "PRODUCT_KEY:", value, sizeof(value)) > 0) {
        memset(user_data.EXAMPLE_PRODUCT_KEY, 0, sizeof(user_data.EXAMPLE_PRODUCT_KEY));
        strncpy(user_data.EXAMPLE_PRODUCT_KEY, value,
                sizeof(user_data.EXAMPLE_PRODUCT_KEY) - 1U);
        applied = 1;
    }
    if (wh_ble_field(wh_ble_text, "DEVICE_SECRET:", value, sizeof(value)) > 0) {
        memset(user_data.EXAMPLE_DEVICE_SECRET, 0, sizeof(user_data.EXAMPLE_DEVICE_SECRET));
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */
        strncpy(user_data.EXAMPLE_DEVICE_SECRET, value,
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */
                sizeof(user_data.EXAMPLE_DEVICE_SECRET) - 1U);
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */
        applied = 1;
    }

    if (applied == 0) {
        return 0;
    }
    save_connect_data(&user_data);
    read_connect_data(&user_data);
    rt_kprintf("[BLE] provisioning saved: ssid=%s device=%s\r\n",
               user_data.WIFI_SSID, user_data.EXAMPLE_DEVICE_NAME);
    rt_kprintf("[BLE] note: Wi-Fi lives in the ESP32-S3 gateway, "
               "STM32 restart is not required\r\n");
#if WH_BLE_PROVISION_AUTO_REBOOT
    HAL_NVIC_SystemReset();
#endif
    wh_ble_text_len = 0U;
    wh_ble_text[0] = '\0';
    return 1;
}

static void wh_ble_scan_text(int require_end)
{
    char value[64];
    const char *colon;

    /* 1. MAC: AT 响应 "+MAC:xxxxxxxxxxxx" */
    colon = strstr(wh_ble_text, "+MAC:");
    if (colon != RT_NULL) {
        const char *p = colon + 5;
        uint16_t len = 0U;
        while (len < 12U && p[len] != '\0' && p[len] != '\n' && p[len] != '\r') {
            len++;
        }
        if (len > 0U) {
            memcpy(MAC_DATA, p, len);
            MAC_DATA[len] = '\0';
        }
    }

    /* 2. 配网 */
    if (require_end != 0 && strstr(wh_ble_text, "END") == RT_NULL) {
        /* 尚未收到结束标记, 先不处理 */
    } else if (wh_ble_apply_provision() != 0) {
        return;
    }

    /* 3. 对时: Year/Mon/Day/Hour/Min/Sec */
    if (strstr(wh_ble_text, "Year:") != RT_NULL &&
        strstr(wh_ble_text, "Mon:") != RT_NULL &&
        strstr(wh_ble_text, "Day:") != RT_NULL &&
        strstr(wh_ble_text, "Hour:") != RT_NULL &&
        strstr(wh_ble_text, "Min:") != RT_NULL &&
        strstr(wh_ble_text, "Sec:") != RT_NULL) {

        int year = 0, mon = 0, day = 0, hour = 0, min = 0, sec = 0;

        wh_ble_field(wh_ble_text, "Year:", value, sizeof(value));
        year = atoi(value);
        wh_ble_field(wh_ble_text, "Mon:", value, sizeof(value));
        mon = atoi(value);
        wh_ble_field(wh_ble_text, "Day:", value, sizeof(value));
        day = atoi(value);
        wh_ble_field(wh_ble_text, "Hour:", value, sizeof(value));
        hour = atoi(value);
        wh_ble_field(wh_ble_text, "Min:", value, sizeof(value));
        min = atoi(value);
        wh_ble_field(wh_ble_text, "Sec:", value, sizeof(value));
        sec = atoi(value);

        if (year >= 2000 && year < 2100 && mon >= 1 && mon <= 12 &&
            day >= 1 && day <= 31 && hour <= 23 && min <= 59 && sec <= 59) {
            RTC_ctrl.RTC_SetDate((uint8_t)(year - 2000), (uint8_t)mon, (uint8_t)day);
            RTC_ctrl.RTC_SetTime((uint8_t)hour, (uint8_t)min, (uint8_t)sec);
            rt_kprintf("[BLE] RTC set %d-%02d-%02d %02d:%02d:%02d\r\n",
                       year, mon, day, hour, min, sec);
        } else {
            rt_kprintf("[BLE] RTC payload out of range, ignored\r\n");
        }
        wh_ble_text_len = 0U;
        wh_ble_text[0] = '\0';
    }
}

/* ------------------------------------------------------------------ */
/* 字节解析: 一行文本 / 一个完整 JSON 对象                             */
/* ------------------------------------------------------------------ */
static void wh_ble_handle_line(void)
{
    wh_ble_line[wh_ble_line_len] = '\0';

    if (wh_ble_brace_depth == 0 && wh_ble_line_len > 0U) {
        /* 文本行: 追加到文本块后统一扫描 */
        if (wh_ble_text_len + wh_ble_line_len + 1U < WH_BLE_TEXT_MAX) {
            memcpy(&wh_ble_text[wh_ble_text_len], wh_ble_line, wh_ble_line_len);
            wh_ble_text_len = (uint16_t)(wh_ble_text_len + wh_ble_line_len);
            wh_ble_text[wh_ble_text_len++] = '\n';
            wh_ble_text[wh_ble_text_len] = '\0';
            wh_ble_text_tick = rt_tick_get();
        } else {
            wh_ble_text_len = 0U;
            wh_ble_text[0] = '\0';
        }
        wh_ble_scan_text(1);
    }

    if (wh_ble_expect != RT_NULL && strstr(wh_ble_line, wh_ble_expect) != RT_NULL) {
        wh_ble_expect_hit = 1U;
    }

    wh_ble_line_len = 0U;
    wh_ble_brace_depth = 0;
}

static void wh_ble_feed_byte(uint8_t value)
{
    if (value == '\r' || value == '\n') {
        if (wh_ble_brace_depth == 0) {
            wh_ble_handle_line();
        }
        return;
    }

    if (wh_ble_line_len + 1U >= WH_BLE_LINE_MAX) {
        /* 行过长, 丢弃并重新同步 */
        wh_ble_line_len = 0U;
        wh_ble_brace_depth = 0;
        return;
    }

    wh_ble_line[wh_ble_line_len++] = (char)value;

    if (value == '{') {
        wh_ble_brace_depth++;
    } else if (value == '}') {
        if (wh_ble_brace_depth > 0) {
            wh_ble_brace_depth--;
            if (wh_ble_brace_depth == 0) {
                /* 完整的 JSON 对象 */
                wh_ble_line[wh_ble_line_len] = '\0';
                wh_ble_forward_json(wh_ble_line, wh_ble_line_len);
                wh_ble_line_len = 0U;
            }
        }
    }
}

/* 从环形缓冲取数据喂给解析器. timeout_ms > 0 时最多等待这么久.
 * 注意: 超时判断必须用"增量比较", 不能拿 rt_tick_get() 与一个绝对 tick 值比较,
 *       因为系统运行一段时间后 rt_tick_get() 远大于任何毫秒级 tick 常量. */
static void wh_ble_pump(uint32_t timeout_ms)
{
    rt_tick_t start;
    uint8_t value;

    start = rt_tick_get();
    while (1) {
        while (wh_ble_ring_pop(&value)) {
            wh_ble_feed_byte(value);
        }
        if (timeout_ms == 0U) {
            return;
        }
        if ((rt_tick_t)(rt_tick_get() - start) >= rt_tick_from_millisecond(timeout_ms)) {
            return;
        }
        rt_thread_mdelay(2U);
    }
}

/* ------------------------------------------------------------------ */
/* AT 指令                                                             */
/* ------------------------------------------------------------------ */
int wh_ble105_send(const char *data, uint16_t length)
{
    HAL_StatusTypeDef status;

    if (data == RT_NULL || length == 0U) {
        return -RT_ERROR;
    }
    if (wh_ble_tx_mutex != RT_NULL &&
        rt_mutex_take(wh_ble_tx_mutex, RT_WAITING_FOREVER) != RT_EOK) {
        return -RT_ERROR;
    }
    status = HAL_UART_Transmit(&huart3, (uint8_t *)data, length, 2000U);
    if (wh_ble_tx_mutex != RT_NULL) {
        rt_mutex_release(wh_ble_tx_mutex);
    }
    return (status == HAL_OK) ? RT_EOK : -RT_ERROR;
}

/* 发送 AT 指令并等待包含 expect 的响应. 成功返回 0, 超时返回 -1. */
static int wh_ble_at(const char *command, const char *expect, uint32_t timeout_ms)
{
    wh_ble_expect = expect;
    wh_ble_expect_hit = 0U;

    if (wh_ble105_send(command, (uint16_t)strlen(command)) != RT_EOK) {
        wh_ble_expect = RT_NULL;
        return -1;
    }

    {
        rt_tick_t start = rt_tick_get();
        while ((rt_tick_t)(rt_tick_get() - start) < rt_tick_from_millisecond(timeout_ms)) {
            wh_ble_pump(10U);
            if (wh_ble_expect_hit != 0U) {
                wh_ble_expect = RT_NULL;
                return 0;
            }
        }
    }
    wh_ble_expect = RT_NULL;
    return -1;
}

/* 硬件时序: 复位 -> 释放 nReload -> 拉低 nWake 保持模块唤醒
 * (极性见 wh-ble105.h: MCU 高 = 模块脚低) */
static void wh_ble_hw_init(void)
{
    HAL_GPIO_WritePin(BL_RESET_GPIO_Port, BL_RESET_Pin, GPIO_PIN_SET);
    rt_thread_mdelay(100);
    HAL_GPIO_WritePin(BL_RESET_GPIO_Port, BL_RESET_Pin, GPIO_PIN_RESET);
    rt_thread_mdelay(100);

    HAL_GPIO_WritePin(BL_RELOAD_GPIO_Port, BL_RELOAD_Pin, GPIO_PIN_RESET);
    rt_thread_mdelay(100);

    HAL_GPIO_WritePin(BL_WAKE_GPIO_Port, BL_WAKE_Pin, GPIO_PIN_SET);
    rt_thread_mdelay(100);
}

/* AT 握手: 读 MAC -> 命名 -> 保存并复位模块 */
static int wh_ble_handshake(void)
{
    char command[64];

    if (wh_ble_at("AT+MAC?\r\n", "+MAC:", WH_BLE_AT_TIMEOUT_MS) != 0) {
        return -1;
    }
    if (MAC_DATA[0] == '\0') {
        return -1;
    }
    snprintf(command, sizeof(command), "AT+NAME=Fish_%s\r\n", MAC_DATA);
    (void)wh_ble105_send(command, (uint16_t)strlen(command));
    rt_thread_mdelay(100);
    (void)wh_ble105_send("AT+Z\r\n", 5U);
    rt_thread_mdelay(1000);
    return 0;
}

/* 空闲 flush: APP 分片下发且不带 END 时, 静默 1 s 后按"不要求 END"再处理一次 */
static void wh_ble_text_flush(void)
{
    if (wh_ble_text_len == 0U) {
        return;
    }
    if ((rt_tick_t)(rt_tick_get() - wh_ble_text_tick) < rt_tick_from_millisecond(1000U)) {
        return;
    }
    wh_ble_scan_text(0);
    if (wh_ble_text_len > 0U) {
        /* 没有可处理的块, 清空避免无限堆积 */
        wh_ble_text_len = 0U;
        wh_ble_text[0] = '\0';
    }
}

/* ------------------------------------------------------------------ */
/* 线程                                                               */
/* ------------------------------------------------------------------ */
static void wh_ble_thread(void *parameter)
{
    (void)parameter;

    wh_ble_hw_init();
    rt_thread_mdelay(500);

    while (1) {
        if (wh_ble_online == 0U) {
            if (wh_ble_handshake() == 0) {
                wh_ble_online = 1U;
                rt_kprintf("[BLE] module online, MAC=%s\r\n", MAC_DATA);
            } else {
                /* 新板 U7 默认不贴片, 探测失败属正常情况, 静默重试 */
                rt_thread_mdelay(WH_BLE_RETRY_MS);
                continue;
            }
        }
        wh_ble_pump(100U);
        wh_ble_text_flush();
    }
}

void wh_ble105_start(void)
{
    rt_thread_t thread;

    if (wh_ble_tx_mutex != RT_NULL) {
        return;
    }
    wh_ble_rx_head = 0U;
    wh_ble_rx_tail = 0U;
    wh_ble_rx_overflow = 0U;
    wh_ble_line_len = 0U;
    wh_ble_text_len = 0U;
    wh_ble_text_tick = rt_tick_get();
    wh_ble_brace_depth = 0;
    wh_ble_online = 0U;

    wh_ble_tx_mutex = rt_mutex_create("ble_tx", RT_IPC_FLAG_FIFO);
    if (wh_ble_tx_mutex == RT_NULL) {
        rt_kprintf("[BLE] mutex allocation failed\r\n");
        return;
    }
    if (HAL_UARTEx_ReceiveToIdle_IT(&huart3, wh_ble_rx_buffer,
                                    sizeof(wh_ble_rx_buffer)) != HAL_OK) {
        rt_mutex_delete(wh_ble_tx_mutex);
        wh_ble_tx_mutex = RT_NULL;
        rt_kprintf("[BLE] UART receive start failed\r\n");
        return;
    }
    thread = rt_thread_create("WH_BLE", wh_ble_thread, RT_NULL,
                              WH_BLE_THREAD_STACK, WH_BLE_THREAD_PRIO,
                              WH_BLE_TIMESLICE);
    if (thread == RT_NULL) {
        (void)HAL_UART_AbortReceive(&huart3);
        rt_mutex_delete(wh_ble_tx_mutex);
        wh_ble_tx_mutex = RT_NULL;
        rt_kprintf("[BLE] thread creation failed\r\n");
        return;
    }
    rt_thread_startup(thread);
}

void wh_ble_uart_rx_event(uint16_t size)
{
    if (wh_ble_tx_mutex == RT_NULL) {
        /* 模块未启动 (或启动失败), 不接管 USART3 */
        return;
    }
    if (size > sizeof(wh_ble_rx_buffer)) {
        size = sizeof(wh_ble_rx_buffer);
    }
    if (size > 0U) {
        wh_ble_ring_push(wh_ble_rx_buffer, size);
    }
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart3, wh_ble_rx_buffer,
                                      sizeof(wh_ble_rx_buffer));
}

void wh_ble_uart_error(void)
{
    if (wh_ble_tx_mutex == RT_NULL) {
        return;
    }
    wh_ble_rx_overflow = 1U;
    (void)HAL_UART_AbortReceive(&huart3);
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart3, wh_ble_rx_buffer,
                                      sizeof(wh_ble_rx_buffer));
}

uint8_t wh_ble105_is_online(void)
{
    return wh_ble_online;
}
