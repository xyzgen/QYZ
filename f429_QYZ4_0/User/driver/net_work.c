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
        event = NET_EVENT_MQTT_CONNECTED;
    } else if (event_code == ESP32_S3_LINK_MQTT_ERROR) {
        event = NET_EVENT_MQTT_ERROR;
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
    if (mqtt_connected != 0U) {
        return;
    }
    mqtt_connected = 1U;
    connect_status = 1U;
    accepted_flag = 0U;
    SystemLED_State(3U);

    Aliyun_version_Reported(CURRENT_VERSIONS);
    Aliyun_Subscribe_OTA();
    Aliyun_GET_NTP();
    rt_kprintf("ESP32-S3 MQTT connected\r\n");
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
            (void)esp32_s3_link_request_status();
            last_status_poll = rt_tick_get();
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
