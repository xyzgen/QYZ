#include "net_work.h"

#include <stdio.h>
#include <string.h>

#include "rtthread.h"
#include "aiot_mqtt_data.h"
#include "esp32_s3_link.h"
#include "input_output.h"
#include "OTA.h"

#define NET_EVENT_MQTT_CONNECTED    (1U << 0)
#define NET_EVENT_MQTT_DISCONNECTED (1U << 1)
#define NET_EVENT_MQTT_ERROR        (1U << 2)

uint8_t connect_status = 0;
uint8_t accepted_flag = 0;

static rt_event_t net_event;
static uint8_t mqtt_connected;
static volatile uint8_t latest_link_state;

static void net_work_link_event(uint8_t event_code)
{
    rt_uint32_t event = 0U;

    if (event_code == ESP32_S3_LINK_MQTT_CONNECTED) {
        latest_link_state = event_code;
        event = NET_EVENT_MQTT_CONNECTED;
    } else if (event_code == ESP32_S3_LINK_MQTT_DISCONNECTED) {
        latest_link_state = event_code;
        /* ★ 这里原来写的是 NET_EVENT_MQTT_CONNECTED(2026-10-30 修正):
         *   "断开"被当成"连上"发出去, 靠 latest_link_state 兜底才没出大乱子,
         *   但下面 NET_EVENT_MQTT_DISCONNECTED 那个分支永远是死代码. */
        event = NET_EVENT_MQTT_DISCONNECTED;
    } else if (event_code == ESP32_S3_LINK_MQTT_ERROR) {
        event = NET_EVENT_MQTT_ERROR;
        /* ★ 错误事件也必须清 connect_status(2026-10-29): 以前只打日志不清标志位,
         *   STM32 以为还连着 -> 报文照发 -> ESP32 那边已经断了 -> 全部石沉大海,
         *   现场却"看不到任何异常". */
        connect_status = 0U;
        mqtt_connected = 0U;
    }
    if (event != 0U && net_event != RT_NULL) {
        (void)rt_event_send(net_event, event);
    }
}

void net_work_request_reconnect(void)
{
    connect_status = 0U;
    accepted_flag = 0U;
    mqtt_connected = 0U;
    if (esp32_s3_link_request_reconnect() != RT_EOK) {
        rt_kprintf("ESP32-S3 reconnect request was not sent\r\n");
    }
}

void net_work_request_wifi_scan(void)
{
    /* ESP32-S3 provisioning is intentionally outside the STM32 binary protocol. */
    rt_kprintf("Wi-Fi scan is not available from the STM32 application\r\n");
}

static void net_work_on_connected(void)
{
    static rt_tick_t last_resubscribe = 0U;
    rt_tick_t now;

    if (mqtt_connected == 0U) {
        mqtt_connected = 1U;
        connect_status = 1U;
        accepted_flag = 0U;
        SystemLED_State(3U);

        Aliyun_version_Reported(CURRENT_VERSIONS);
        /* 联网后主动把当前配置报一次: 离线期间配置可能被改过, 连上就把真值刷回云端 */
        dev_cfg_report_now();
        Aliyun_Subscribe_OTA();
        Aliyun_GET_NTP();
        rt_kprintf("ESP32-S3 MQTT connected\r\n");
        last_resubscribe = rt_tick_get();
        return;
    }
    /* ★ 已经连上了, 但**订阅必须能自愈**(2026-10-30):
     *   云端下行只靠"STM32 发 0x11 -> ESP32 订阅"这一条路, 而它的触发点
     *   只有一次(下面 mqtt_connected 0->1 那一次). 那一帧 MQTT 事件只要丢一次
     *   (或者 net_work 线程还没起来 / ESP32->STM32 回程抖动),
     *   订阅就**永远**建不起来 -> 云端下发永远收不到, 而日志上一点异常都没有.
     *   ESP32 每 5 秒就发一次 connected 事件, 这里按 30 秒节流重订阅(幂等,
     *   重复订阅同一个 topic 无害). */
    now = rt_tick_get();
    if ((rt_tick_t)(now - last_resubscribe) >= 30U * RT_TICK_PER_SECOND) {
        last_resubscribe = now;
        Aliyun_Subscribe_Downlink();
    }
}

static void net_work_on_disconnected(uint8_t is_error)
{
    if (mqtt_connected == 0U && connect_status == 0U) {
        return;
    }
    mqtt_connected = 0U;
    connect_status = 0U;
    accepted_flag = 0U;
    SystemLED_State(4U);
    rt_kprintf(is_error != 0U ? "ESP32-S3 MQTT error\r\n" : "ESP32-S3 MQTT disconnected\r\n");
}

static void net_work_entry(void *parameter)
{
    rt_uint32_t events;
    uint8_t idle_seconds = 0U;
    rt_tick_t last_status_poll = rt_tick_get();
    rt_tick_t last_status_print = rt_tick_get();
    esp32_s3_link_stats_t link_stats;
    (void)parameter;

    SystemLED_State(1U);
    (void)esp32_s3_link_request_status();
    while (1) {
        if (rt_event_recv(net_event, NET_EVENT_MQTT_CONNECTED |
                           NET_EVENT_MQTT_DISCONNECTED | NET_EVENT_MQTT_ERROR,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          RT_TICK_PER_SECOND, &events) == RT_EOK) {
            if ((events & NET_EVENT_MQTT_CONNECTED) != 0U) {
                if (latest_link_state == ESP32_S3_LINK_MQTT_CONNECTED) {
                    net_work_on_connected();
                } else {
                    net_work_on_disconnected(0U);
                }
                idle_seconds = 0U;
            }
            if ((events & NET_EVENT_MQTT_DISCONNECTED) != 0U) {
                net_work_on_disconnected(0U);
            }
            if ((events & NET_EVENT_MQTT_ERROR) != 0U) {
                rt_kprintf("ESP32-S3 rejected a transport/MQTT operation\r\n");
            }
        }

        if ((rt_tick_t)(rt_tick_get() - last_status_poll) >= 5U * RT_TICK_PER_SECOND) {
            /* ★ HELLO 是心跳, 发不出去必须出声(2026-10-30): 以前返回值被 (void) 丢掉,
             *   HAL 发送失败(HAL_BUSY / HAL_TIMEOUT)时现场完全无感 ——
             *   而这条心跳正是"STM32 -> ESP32"方向的唯一证据. */
            static uint32_t hello_fail_count = 0U;
            if (esp32_s3_link_request_status() != RT_EOK) {
                hello_fail_count++;
                if ((hello_fail_count == 1U) || ((hello_fail_count % 12U) == 0U)) {
                    rt_kprintf("[LINK] HELLO heartbeat send FAILED (%u)\r\n",
                               (unsigned)hello_fail_count);
                }
            }
            last_status_poll = rt_tick_get();
        }

        /* ★ 30 秒一次的链路状态心跳(2026-10-29/30): 这行是现场判断
         *   "STM32 和 ESP32 到底通没通" 的唯一可靠依据.
        *   mqtt=0 -> 链路或 MQTT 会话断了 -> 所有上报被丢弃.
        * ★ 2026-10-30: 把链路层的全部判据并进这一行. 以前链路的 30 秒心跳
        *   在**链路没起来的时候根本不会出现** —— 而那恰恰是最难查的时候.
        *   st: 0=未尝试 1=正在尝试 2=互斥量失败(堆没就绪) 3=UART7接收失败
        *       4=线程创建失败 5=就绪 */
        if ((rt_tick_t)(rt_tick_get() - last_status_print) >= 30U * RT_TICK_PER_SECOND) {
            last_status_print = rt_tick_get();
            esp32_s3_link_get_stats(&link_stats);
            rt_kprintf("[LINK] status: mqtt=%u accepted=%u link=%u st=%u rx_bytes=%u rx=%u bad=%u tx_ok=%u tx_fail=%u uart_err=%u\r\n",
                       (unsigned)connect_status, (unsigned)accepted_flag,
                       (unsigned)link_stats.running, (unsigned)link_stats.start_state,
                       (unsigned)link_stats.rx_bytes, (unsigned)link_stats.rx_frames,
                       (unsigned)link_stats.rx_bad, (unsigned)link_stats.tx_ok,
                       (unsigned)link_stats.tx_fail, (unsigned)link_stats.uart_err);
            /* ★ 自愈(2026-10-30): 链路没起来就重试一次. 根因(BSP 里堆晚于 board 初始化)
            *   已经修好, 这一步是保险 —— 万一将来又在堆就绪之前启动了链路,
            *   它能自己爬起来, 而不是像 2026-10-29 那样永久死掉、零证据. */
            if (esp32_s3_link_is_ready() == 0U) {
                rt_kprintf("[LINK] link NOT ready (st=%u) - retry start\r\n",
                           (unsigned)link_stats.start_state);
                esp32_s3_link_start();
            }
        }

        if (connect_status != 0U) {
            if (accepted_flag != 0U) {
                accepted_flag = 0U;
                idle_seconds = 0U;
            } else if (idle_seconds < 255U) {
                idle_seconds++;
            }
            if (idle_seconds == 30U) {
                Aliyun_GET_NTP();
                idle_seconds = 0U;
            }
        }
    }
}

int net_work_init(void)
{
    rt_thread_t thread;

    net_event = rt_event_create("net_evt", RT_IPC_FLAG_FIFO);
    if (net_event == RT_NULL) {
        rt_kprintf("create network event failed\r\n");
        return -RT_ERROR;
    }
    esp32_s3_link_set_message_handler(aiot_mqtt_receive);
    esp32_s3_link_set_event_handler(net_work_link_event);
    /* ★ 链路在 **APP 级**启动(2026-10-30): board 级启动的线程永远不会被调度
     *   (rt_thread_priority_table[] 在 rt_system_scheduler_init() 里才初始化,
     *    board 级 startup 的线程会被 rt_list_init 抹掉 —— 实机 st=5 而 link=0).
     *   必须在回调注册**之后**启动, 否则首帧可能早于回调注册. */
    (void)esp32_s3_link_start();
    thread = rt_thread_create("NET_WORK", net_work_entry, RT_NULL,
                              NET_WORK_STACK_SIZE, NET_WORK_PRIORITY,
                              NET_WORK_TIMESLICE);
    if (thread == RT_NULL) {
        rt_kprintf("create network thread failed\r\n");
        return -RT_ERROR;
    }
    rt_thread_startup(thread);
    return RT_EOK;
}

INIT_APP_EXPORT(net_work_init);
