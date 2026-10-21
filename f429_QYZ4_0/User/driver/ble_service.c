/* STM32 侧的蓝牙业务处理 —— 见 ble_service.h 的架构说明.
 *
 * 关键点: 手机的属性设置 JSON 不再单独实现一套解析, 而是包装成标准物模型信封后
 * 转交 json_analysis.c, 与 MQTT 下发的属性设置走完全相同的代码路径.
 */
#include "ble_service.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "aiot_mqtt_data.h"
#include "json_analysis.h"
#include "rtc_ctrl.h"
#include "esp32_s3_link.h"

#define BLE_SERVICE_ENVELOPE_MAX   2048U
#define BLE_SERVICE_TEXT_MAX       1024U
#define BLE_PROPERTY_SET_TOPIC     "/thing/service/property/set"

static uint8_t ble_connected;
static uint8_t wifi_connected;

/* ------------------------------------------------------------------ */
/* 手机对时: Year:2026-10-20 ... (与旧 BLE 格式一致)                   */
/* ------------------------------------------------------------------ */
static int ble_field(const char *text, const char *key, char *out, uint16_t out_size)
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
    return (int)len;
}

static void ble_apply_rtc(const char *text)
{
    char value[32];
    int year = 0, mon = 0, day = 0, hour = 0, min = 0, sec = 0;

    if (strstr(text, "Year:") == RT_NULL || strstr(text, "Mon:") == RT_NULL ||
        strstr(text, "Day:") == RT_NULL || strstr(text, "Hour:") == RT_NULL ||
        strstr(text, "Min:") == RT_NULL || strstr(text, "Sec:") == RT_NULL) {
        return;
    }
    ble_field(text, "Year:", value, sizeof(value));
    year = atoi(value);
    ble_field(text, "Mon:", value, sizeof(value));
    mon = atoi(value);
    ble_field(text, "Day:", value, sizeof(value));
    day = atoi(value);
    ble_field(text, "Hour:", value, sizeof(value));
    hour = atoi(value);
    ble_field(text, "Min:", value, sizeof(value));
    min = atoi(value);
    ble_field(text, "Sec:", value, sizeof(value));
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
}

/* ------------------------------------------------------------------ */
/* 手机下发的物模型属性设置                                            */
/* ------------------------------------------------------------------ */
static void ble_apply_property_set(const char *json, uint16_t length)
{
    char envelope[BLE_SERVICE_ENVELOPE_MAX];
    int written;

    if (length == 0U || length >= sizeof(envelope)) {
        rt_kprintf("[BLE] property payload too long (%u)\r\n", (unsigned)length);
        return;
    }
    if (json_analysis_ready == 0U) {
        rt_kprintf("[BLE] property set dropped: parser not ready\r\n");
        return;
    }
    if (strstr(json, "\"params\"") != RT_NULL) {
        /* APP 已经发了完整信封, 原样转发 */
        written = snprintf(envelope, sizeof(envelope), "%s", json);
    } else {
        /* 裸 params 对象, 包成标准物模型信封 */
        written = snprintf(envelope, sizeof(envelope),
                           "{\"id\":\"ble\",\"version\":\"1.0\","
                           "\"method\":\"thing.service.property.set\",\"params\":%s}",
                           json);
    }
    if (written <= 0 || written >= (int)sizeof(envelope)) {
        rt_kprintf("[BLE] property envelope overflow\r\n");
        return;
    }
    aiot_mqtt_receive(BLE_PROPERTY_SET_TOPIC, (const uint8_t *)envelope,
                      (uint16_t)written);
    rt_kprintf("[BLE] property set forwarded (%d bytes)\r\n", written);
}

/* ------------------------------------------------------------------ */
/* ESP32 -> STM32 回调                                                 */
/* ------------------------------------------------------------------ */
static void ble_on_data(const uint8_t *data, uint16_t length)
{
    char text[BLE_SERVICE_TEXT_MAX];

    if (data == RT_NULL || length == 0U) {
        return;
    }
    if (length >= sizeof(text)) {
        length = (uint16_t)(sizeof(text) - 1U);
    }
    memcpy(text, data, length);
    text[length] = '\0';

    if (text[0] == '{') {
        ble_apply_property_set(text, length);
        return;
    }
    if (strstr(text, "Year:") != RT_NULL) {
        ble_apply_rtc(text);
        return;
    }
    /* 其余文本(SSID/PASS/云端三元组等)由 ESP32-S3 自己处理连网, 这里不重复解析 */
    rt_kprintf("[BLE] payload ignored: %.32s\r\n", text);
}

static void ble_on_cloud_config(const uint8_t *json, uint16_t length)
{
    cJSON *root;
    cJSON *item;
    char buffer[BLE_SERVICE_TEXT_MAX];

    if (json == RT_NULL || length == 0U || length >= sizeof(buffer)) {
        rt_kprintf("[BLE] cloud config rejected (length %u)\r\n", (unsigned)length);
        return;
    }
    memcpy(buffer, json, length);
    buffer[length] = '\0';

    root = cJSON_Parse(buffer);
    if (root == RT_NULL) {
        rt_kprintf("[BLE] cloud config is not valid JSON\r\n");
        return;
    }

    item = cJSON_GetObjectItem(root, "device_name");
    if (item != RT_NULL && cJSON_IsString(item) && item->valuestring != RT_NULL) {
        memset(user_data.EXAMPLE_DEVICE_NAME, 0, sizeof(user_data.EXAMPLE_DEVICE_NAME));
        strncpy(user_data.EXAMPLE_DEVICE_NAME, item->valuestring,
                sizeof(user_data.EXAMPLE_DEVICE_NAME) - 1U);
    }
    item = cJSON_GetObjectItem(root, "product_key");
    if (item != RT_NULL && cJSON_IsString(item) && item->valuestring != RT_NULL) {
        memset(user_data.EXAMPLE_PRODUCT_KEY, 0, sizeof(user_data.EXAMPLE_PRODUCT_KEY));
        strncpy(user_data.EXAMPLE_PRODUCT_KEY, item->valuestring,
                sizeof(user_data.EXAMPLE_PRODUCT_KEY) - 1U);
    }
    item = cJSON_GetObjectItem(root, "device_secret");
    if (item != RT_NULL && cJSON_IsString(item) && item->valuestring != RT_NULL) {
        memset(user_data.EXAMPLE_DEVICE_SECRET, 0, sizeof(user_data.EXAMPLE_DEVICE_SECRET));
        strncpy(user_data.EXAMPLE_DEVICE_SECRET, item->valuestring,
                sizeof(user_data.EXAMPLE_DEVICE_SECRET) - 1U);
    }
    cJSON_Delete(root);

    save_connect_data(&user_data);
    read_connect_data(&user_data);
    rt_kprintf("[BLE] cloud config saved: device=%s product_key=%s\r\n",
               user_data.EXAMPLE_DEVICE_NAME, user_data.EXAMPLE_PRODUCT_KEY);
}

static void ble_on_status(uint8_t which, uint8_t status)
{
    if (which == 0U) {
        ble_connected = (status != 0U) ? 1U : 0U;
        rt_kprintf("[BLE] phone %s\r\n", ble_connected ? "connected" : "disconnected");
    } else {
        wifi_connected = (status != 0U) ? 1U : 0U;
        rt_kprintf("[BLE] gateway WiFi %s\r\n", wifi_connected ? "connected" : "disconnected");
    }
}

/* ------------------------------------------------------------------ */
/* 初始化                                                               */
/* ------------------------------------------------------------------ */
int ble_service_init(void)
{
    esp32_s3_link_set_ble_data_handler(ble_on_data);
    esp32_s3_link_set_cloud_config_handler(ble_on_cloud_config);
    esp32_s3_link_set_status_handler(ble_on_status);
    ble_connected = 0U;
    wifi_connected = 0U;
    rt_kprintf("[BLE] service registered (BLE is served by the ESP32-S3 gateway)\r\n");
    return RT_EOK;
}

uint8_t ble_service_is_connected(void)
{
    return ble_connected;
}

uint8_t ble_service_wifi_connected(void)
{
    return wifi_connected;
}
