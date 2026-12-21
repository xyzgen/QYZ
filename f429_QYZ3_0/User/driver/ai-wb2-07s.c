/**
 * @file  ai-wb2-07s.c
 * @brief Ai-WB2-07S WiFi + BLE combo module driver
 *        Replaces ESP-07S (WiFi) + WH-BLE105 (BLE)
 *        Uses single UART (huart4) for both WiFi and BLE functions
 */
#include "./ai-wb2-07s.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rtthread.h"
#include "aiot_mqtt_sign.h"
#include "aiot_mqtt_data.h"
#include "json_analysis.h"
#include "rtc_ctrl.h"
#include "net_work.h"
#include "voice_ctrl.h"
#include "uart_rx_pool.h"

/* ======================= Global variables ======================= */
UART_HandleTypeDef *ai_wb2_uart = &huart4;
uint8_t ai_wb2_rx_buff[AI_WB2_RX_BUF_SIZE];

struct rt_event ai_wb2_read_event;
rt_mq_t AI_WB2_DATA_MQ;

char MAC_DATA[20] = {0};

/* ==================== Internal state / config =================== */
static uint8_t  AI_WB2_ACK = 0;           /* waiting-for-response flag */
static char     ai_wb2_resp_match[50];     /* expected response keyword */
static struct rt_mutex at_mutex;           /* 互斥锁：保证同一时间只有一个线程操作AT通道 */

#define MQTT_HOSTURL  "%s.iot-as-mqtt.cn-shanghai.aliyuncs.com"
#define MQTT_PORT     "1883"

/* =============== WiFi scan result storage ======================== */
static wifi_scan_result_t g_scan_results[MAX_SCAN_RESULTS];
static uint8_t g_scan_count = 0;

/* Last WiFi connection error reason for BLE notification */
static const char *g_wifi_error_reason = NULL;

/** Get the last WiFi connection error reason */
const char *ai_wb2_get_wifi_error_reason(void)
{
    return g_wifi_error_reason;
}

/* Flag to track if header has been seen */
static uint8_t g_scan_header_seen = 0;

/**
 * Parse +WSCAN response lines and store results (incremental).
 * Called multiple times as data arrives in chunks.
 * Call with reset=true when starting a new scan.
 */
static void parse_wifi_scan_results(const char *response)
{
    const char *pos = response;

    /* Process ALL lines in the response */
    while (pos != NULL && g_scan_count < MAX_SCAN_RESULTS) {
        /* Find next +WSCAN: or data line start */
        const char *line_start = strstr(pos, "+WSCAN:");
        if (line_start) {
            pos = line_start + 7;  /* skip "+WSCAN:" */
        } else {
            /* No +WSCAN: found, try to find start of data line */
            pos = strstr(pos, "\r\n");
            if (pos) pos += 2;
            if (!pos || (*pos < '0' || *pos > '9')) break;
            line_start = pos;
        }

        /* Skip leading whitespace */
        while (*pos == ' ' || *pos == '\t') pos++;

        /* Check if this is the header line */
        if (strncmp(pos, "index", 5) == 0) {
            g_scan_header_seen = 1;
            g_scan_count = 0;
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }

        /* Skip if header not seen yet */
        if (!g_scan_header_seen) {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }

        /* Parse index number */
        if (*pos < '0' || *pos > '9') {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }

        /* Skip index number */
        while (*pos >= '0' && *pos <= '9') pos++;

        /* Handle separator */
        if (*pos == ' ') pos++;
        if (*pos == ',') pos++;

        /* Parse: SSID,CH,SECURITY,RSSI,BSSID */
        const char *ssid_start = pos;
        const char *comma1 = strchr(pos, ',');
        const char *comma2;
        const char *comma3;
        const char *comma4;
        const char *line_end;
        int ssid_len;
        int sec_len;
        int bssid_len;

        if (!comma1) {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }

        ssid_len = comma1 - ssid_start;
        if (ssid_len <= 0 || ssid_len >= 33) {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }

        memset(g_scan_results[g_scan_count].ssid, 0, 33);
        memcpy(g_scan_results[g_scan_count].ssid, ssid_start, ssid_len);

        /* Channel */
        g_scan_results[g_scan_count].channel = (uint8_t)atoi(comma1 + 1);

        /* Security */
        comma2 = strchr(comma1 + 1, ',');
        if (!comma2) {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }
        comma3 = strchr(comma2 + 1, ',');
        if (!comma3) {
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
            continue;
        }
        sec_len = comma3 - (comma2 + 1);
        if (sec_len >= 20) sec_len = 19;
        memset(g_scan_results[g_scan_count].security, 0, 20);
        memcpy(g_scan_results[g_scan_count].security, comma2 + 1, sec_len);

        /* RSSI */
        g_scan_results[g_scan_count].rssi = (int8_t)atoi(comma3 + 1);

        /* BSSID */
        comma4 = strchr(comma3 + 1, ',');
        if (comma4) {
            line_end = strchr(comma4 + 1, '\r');
            if (!line_end) line_end = strchr(comma4 + 1, '\n');
            if (!line_end) line_end = comma4 + 1 + strlen(comma4 + 1);
            bssid_len = line_end - (comma4 + 1);
            if (bssid_len >= 18) bssid_len = 17;
            memset(g_scan_results[g_scan_count].bssid, 0, 18);
            memcpy(g_scan_results[g_scan_count].bssid, comma4 + 1, bssid_len);
        }

        /* rt_kprintf("  [%d] %s (CH:%d, RSSI:%d, SEC:%s)\r\n",
                   g_scan_count + 1, g_scan_results[g_scan_count].ssid,
                   g_scan_results[g_scan_count].channel,
                   g_scan_results[g_scan_count].rssi,
                   g_scan_results[g_scan_count].security); */

        g_scan_count++;

        /* Move to next line */
        if (comma4) {
            pos = comma4;
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
        } else {
            pos = comma3;
            while (*pos && *pos != '\r' && *pos != '\n') pos++;
        }
    }
}

static uint32_t utf8_next_char(const unsigned char **text)
{
    const unsigned char *p = *text;
    uint32_t code;

    if (*p < 0x80) {
        code = *p++;
    } else if (p[1] && (p[0] & 0xE0) == 0xC0 && (p[1] & 0xC0) == 0x80) {
        code = ((uint32_t)(p[0] & 0x1F) << 6) | (p[1] & 0x3F);
        p += 2;
    } else if (p[1] && p[2] && (p[0] & 0xF0) == 0xE0 &&
               (p[1] & 0xC0) == 0x80 && (p[2] & 0xC0) == 0x80) {
        code = ((uint32_t)(p[0] & 0x0F) << 12) |
               ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F);
        p += 3;
    } else if (p[1] && p[2] && p[3] && (p[0] & 0xF8) == 0xF0 &&
               (p[1] & 0xC0) == 0x80 && (p[2] & 0xC0) == 0x80 &&
               (p[3] & 0xC0) == 0x80) {
        code = ((uint32_t)(p[0] & 0x07) << 18) |
               ((uint32_t)(p[1] & 0x3F) << 12) |
               ((uint32_t)(p[2] & 0x3F) << 6) | (p[3] & 0x3F);
        p += 4;
    } else {
        code = *p++;
    }

    *text = p;
    return code;
}

static int normalize_ssid(const char *ssid, uint32_t *output, int max_count)
{
    const unsigned char *p = (const unsigned char *)ssid;
    int count = 0;

    while (*p && count < max_count) {
        uint32_t code = utf8_next_char(&p);

        /* Treat common separators as optional and equivalent. */
        if (code == '-' || code == '_' || code == ' ' || code == '\t' ||
            code == 0x2010 || code == 0x2011 || code == 0x2013 ||
            code == 0x2014 || code == 0xFF0D || code == 0x3000) {
            continue;
        }
        if (code >= 'A' && code <= 'Z') {
            code += 'a' - 'A';
        } else if (code >= 0xFF21 && code <= 0xFF3A) {
            code = 'a' + (code - 0xFF21);
        } else if (code >= 0xFF41 && code <= 0xFF5A) {
            code = 'a' + (code - 0xFF41);
        } else if (code >= 0xFF10 && code <= 0xFF19) {
            code = '0' + (code - 0xFF10);
        }
        output[count++] = code;
    }
    return count;
}

/**
 * Calculate normalized Damerau-Levenshtein similarity (0-100).
 * It ignores case and common separators, and tolerates insertions,
 * deletions, substitutions and adjacent transpositions.
 */
int ssid_similarity(const char *ssid1, const char *ssid2)
{
    uint32_t text1[33], text2[33];
    uint8_t row0[34], row1[34], row2[34];
    int len1, len2, i, j, max_len;

    if (!ssid1 || !ssid2) return 0;
    len1 = normalize_ssid(ssid1, text1, 32);
    len2 = normalize_ssid(ssid2, text2, 32);
    if (len1 == 0 || len2 == 0) return 0;

    for (j = 0; j <= len2; j++) row1[j] = (uint8_t)j;
    memset(row0, 0, sizeof(row0));

    for (i = 1; i <= len1; i++) {
        row2[0] = (uint8_t)i;
        for (j = 1; j <= len2; j++) {
            uint8_t deletion = (uint8_t)(row1[j] + 1);
            uint8_t insertion = (uint8_t)(row2[j - 1] + 1);
            uint8_t substitution = (uint8_t)(row1[j - 1] +
                                    (text1[i - 1] == text2[j - 1] ? 0 : 1));
            uint8_t value = deletion < insertion ? deletion : insertion;
            if (substitution < value) value = substitution;

            if (i > 1 && j > 1 && text1[i - 1] == text2[j - 2] &&
                text1[i - 2] == text2[j - 1] && row0[j - 2] + 1 < value) {
                value = (uint8_t)(row0[j - 2] + 1);
            }
            row2[j] = value;
        }
        memcpy(row0, row1, sizeof(row0));
        memcpy(row1, row2, sizeof(row1));
    }

    max_len = len1 > len2 ? len1 : len2;
    return ((max_len - row1[len2]) * 100) / max_len;
}

/**
 * Find the best matching SSID from scan results.
 * Returns the index of the best match, or -1 if no good match found.
 * A match is considered "good" if it meets min_similarity.
 */
static int find_best_matching_ssid(const char *target_ssid, int min_similarity)
{
    int best_idx = -1;
    int best_score = min_similarity - 1;
    int i;

    for (i = 0; i < g_scan_count; i++) {
        int score = ssid_similarity(target_ssid, g_scan_results[i].ssid);
        rt_kprintf("SSID '%s' similarity: %d%% (RSSI: %d)\r\n",
                   g_scan_results[i].ssid, score, g_scan_results[i].rssi);

        if (score > best_score) {
            best_score = score;
            best_idx = i;
        } else if (score == best_score && best_idx >= 0) {
            /* Same similarity, prefer stronger signal */
            if (g_scan_results[i].rssi > g_scan_results[best_idx].rssi) {
                best_idx = i;
            }
        }
    }

    if (best_idx >= 0) {
        rt_kprintf("Best match: '%s' (similarity: %d%%, RSSI: %d)\r\n",
                   g_scan_results[best_idx].ssid, best_score,
                   g_scan_results[best_idx].rssi);
    }

    return best_idx;
}

/* =============== Low-level AT command helpers ==================== */

/** Send AT string without waiting for response */
static void send_at_cmd_nowait(const char *cmd)
{
    //rt_kprintf("[TX] %s", cmd);
    HAL_UART_Transmit(ai_wb2_uart, (uint8_t *)cmd,
                      (uint16_t)strlen(cmd), AI_WB2_TX_TIMEOUT_MS);
}

/**
 * Send AT command and wait for the expected keyword in the response.
 * Returns 1 on match, 0 on timeout.
 */
static uint8_t send_at_cmd(const char *cmd, const char *expect,
                           rt_uint32_t timeout)
{
    rt_err_t result;

    rt_thread_mdelay(50);
    /* clear any stale event */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);

    AI_WB2_ACK = 1;
    rt_thread_mdelay(100);

    memset(ai_wb2_resp_match, '\0', sizeof(ai_wb2_resp_match));
    strncpy(ai_wb2_resp_match, expect,
            sizeof(ai_wb2_resp_match) - 1);

    //rt_kprintf("[TX] %s", cmd);
    HAL_UART_Transmit(ai_wb2_uart, (uint8_t *)cmd,
                      (uint16_t)strlen(cmd), AI_WB2_TX_TIMEOUT_MS);

    rt_thread_mdelay(50);
    result = rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                           RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                           timeout, NULL);
    if (result != RT_EOK) {
        AI_WB2_ACK = 0;
        return 0;
    }
    return 1;
}

/**
 * Wait for an unsolicited notification (no command sent).
 * Useful for waiting for "+EVENT:MQTT_CONNECT" after AT+MQTT.
 */
static uint8_t wait_at_notify(const char *expect, rt_uint32_t timeout)
{
    rt_err_t result;

    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);

    AI_WB2_ACK = 1;
    memset(ai_wb2_resp_match, '\0', sizeof(ai_wb2_resp_match));
    strncpy(ai_wb2_resp_match, expect,
            sizeof(ai_wb2_resp_match) - 1);

    result = rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                           RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                           timeout, NULL);
    if (result != RT_EOK) {
        AI_WB2_ACK = 0;
        return 0;
    }
    return 1;
}

/* =================== String utility (from esp7s.c) =============== */

/**
 * Escape quotes and commas in a string by prepending backslash.
 * Buffer must have room for expansion.
 */
static void addSlashBeforeChars(char *input)
{
    uint32_t length = strlen(input);
    char *result = (char *)rt_malloc(2 * length + 1);
    if (result == NULL) {
        rt_kprintf("addSlashBeforeChars: alloc failed\n");
        return;
    }
    uint32_t j = 0;
    for (uint32_t i = 0; i < length; i++) {
        if (input[i] == '"' || input[i] == ',') {
            result[j++] = '\\';
        }
        result[j++] = input[i];
    }
    result[j] = '\0';
    strcpy(input, result);
    rt_free(result);
}

/* ============== BLE data helpers (from wh-ble105.c) ============== */

static int Get_AP_Data_Time(uint8_t *DataAddr, int len)
{
    char buf[12];
    if (len > (int)sizeof(buf) - 1) len = (int)sizeof(buf) - 1;
    for (int i = 0; i < len; i++) {
        buf[i] = DataAddr[i];
    }
    buf[len] = '\0';
    return atoi(buf);
}

/** Parse time/strategy data from wh-ble105 ProcessStrategy */
static void ProcessStrategy(char *pStr, char *Process_str)
{
    char *str_tmp;
    char *str_tmp2 = pStr;

    if (strstr(Process_str, "LED1Strategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.LED1.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.LED1.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.LED1.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.LED1.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.LED1.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.LED1.days_mask);
    }
    if (strstr(Process_str, "LED2Strategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.LED2.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.LED2.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.LED2.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.LED2.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.LED2.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.LED2.days_mask);
    }
    if (strstr(Process_str, "GermicidallampStrategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.Germicidal.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.Germicidal.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.Germicidal.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.Germicidal.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.Germicidal.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.Germicidal.days_mask);
    }
    if (strstr(Process_str, "FeedStrategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&g_feed.Feed.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&g_feed.Feed.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&g_feed.Feed.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&g_feed.Feed.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&g_feed.Feed.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&g_feed.Feed.days_mask);
    }
    if (strstr(Process_str, "Temp5Strategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.Temp5.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.Temp5.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.Temp5.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.Temp5.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.Temp5.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.Temp5.days_mask);
    }
    if (strstr(Process_str, "Temp6Strategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.Temp6.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.Temp6.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.Temp6.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.Temp6.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.Temp6.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.Temp6.days_mask);
    }
    if (strstr(Process_str, "CirculationPumpStrategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.CirculationPump.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.CirculationPump.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.CirculationPump.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.CirculationPump.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.CirculationPump.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.CirculationPump.days_mask);
    }
    if (strstr(Process_str, "WavePumpStrategy")) {
        if ((str_tmp = strstr(str_tmp2, "time_param_1\":")))
            sscanf(str_tmp, "time_param_1\":%d,", (int *)&aliot_data.WavePump.time_param_1);
        if ((str_tmp = strstr(str_tmp2, "time_param_2\":")))
            sscanf(str_tmp, "time_param_2\":%d,", (int *)&aliot_data.WavePump.time_param_2);
        if ((str_tmp = strstr(str_tmp2, "time_param_3\":")))
            sscanf(str_tmp, "time_param_3\":%d,", (int *)&aliot_data.WavePump.time_param_3);
        if ((str_tmp = strstr(str_tmp2, "time_param_4\":")))
            sscanf(str_tmp, "time_param_4\":%d,", (int *)&aliot_data.WavePump.time_param_4);
        if ((str_tmp = strstr(str_tmp2, "time_param_5\":")))
            sscanf(str_tmp, "time_param_5\":%d,", (int *)&aliot_data.WavePump.time_param_5);
        if ((str_tmp = strstr(str_tmp2, "\"days_mask\":")))
            sscanf(str_tmp, "\"days_mask\":%d,", (int *)&aliot_data.WavePump.days_mask);
    }
}

/* ============ BLE data processing (from wh_ble_entry) ============ */

/**
 * Process data received via BLE from the phone app.
 * Handles: time sync, WiFi/Aliyun config, device controls.
 */
static void process_ble_data(char *data_P)
{
    /* Scan in NET_WORK; blocking here would prevent scan responses being read. */
    if (strstr(data_P, "WIFI_SCAN")) {
        net_work_request_wifi_scan();
    }

    /* ---- Time synchronisation from phone ---- */
    if (strstr(data_P, "Year:")) {
        uint8_t *Year_data  = (uint8_t *)(uint32_t)strstr(data_P, "Year:");
        uint8_t *Mon_data   = (uint8_t *)(uint32_t)strstr(data_P, "Mon:");
        uint8_t *Day_data   = (uint8_t *)(uint32_t)strstr(data_P, "Day:");
        uint8_t *Hour_data  = (uint8_t *)(uint32_t)strstr(data_P, "Hour:");
        uint8_t *Min_data   = (uint8_t *)(uint32_t)strstr(data_P, "Min:");
        uint8_t *Sec_data   = (uint8_t *)(uint32_t)strstr(data_P, "Sec:");
        if (Year_data && Mon_data && Day_data && Hour_data && Min_data && Sec_data) {
            int Year = Get_AP_Data_Time(Year_data + 5, 4);
            int Mon  = Get_AP_Data_Time(Mon_data  + 4, 2);
            int Day  = Get_AP_Data_Time(Day_data  + 4, 2);
            int Hour = Get_AP_Data_Time(Hour_data + 5, 2);
            int Min  = Get_AP_Data_Time(Min_data  + 4, 2);
            int Sec  = Get_AP_Data_Time(Sec_data  + 4, 2);
            RTC_ctrl.RTC_SetDate(Year - 2000, Mon, Day);
            RTC_ctrl.RTC_SetTime(Hour, Min, Sec);
            rt_kprintf("\r\n%d-%d-%d,%d:%d:%d\r\n", Year, Mon, Day, Hour, Min, Sec);
        }
    }

    /* ---- WiFi + Aliyun credentials from phone ---- */
    if (strstr(data_P, "SSID:") && strstr(data_P, "PASS:") &&
        strstr(data_P, "PRODUCT_KEY:") && strstr(data_P, "DEVICE_NAME:") &&
        strstr(data_P, "DEVICE_SECRET:") && strstr(data_P, "END")) {
        char ssidlen, passlen, pk_len, dn_len, ds_len;
        ssidlen = strstr(data_P, "PASS:") - strstr(data_P, "SSID:") - 5;
        passlen = strstr(data_P, "PRODUCT_KEY:") - strstr(data_P, "PASS:") - 5;
        pk_len  = strstr(data_P, "DEVICE_NAME:") - strstr(data_P, "PRODUCT_KEY:") - 12;
        dn_len  = strstr(data_P, "DEVICE_SECRET:") - strstr(data_P, "DEVICE_NAME:") - 12;
        ds_len  = strstr(data_P, "END") - strstr(data_P, "DEVICE_SECRET:") - 14;

        memset(user_data.WIFI_SSID, 0, sizeof(user_data.WIFI_SSID));
        memset(user_data.WIFI_PASSWORD, 0, sizeof(user_data.WIFI_PASSWORD));
        memset(user_data.EXAMPLE_PRODUCT_KEY, 0, sizeof(user_data.EXAMPLE_PRODUCT_KEY));
        memset(user_data.EXAMPLE_DEVICE_NAME, 0, sizeof(user_data.EXAMPLE_DEVICE_NAME));
        memset(user_data.EXAMPLE_DEVICE_SECRET, 0, sizeof(user_data.EXAMPLE_DEVICE_SECRET));

        memcpy(user_data.WIFI_SSID,
               strstr(data_P, "SSID:") + 5, ssidlen);
        memcpy(user_data.WIFI_PASSWORD,
               strstr(data_P, "PASS:") + 5, passlen);
        memcpy(user_data.EXAMPLE_PRODUCT_KEY,
               strstr(data_P, "PRODUCT_KEY:") + 12, pk_len);
        memcpy(user_data.EXAMPLE_DEVICE_NAME,
               strstr(data_P, "DEVICE_NAME:") + 12, dn_len);
        memcpy(user_data.EXAMPLE_DEVICE_SECRET,
               strstr(data_P, "DEVICE_SECRET:") + 14, ds_len);

        save_connect_data(&user_data);
        read_connect_data(&user_data);

        rt_kprintf("\r\nWIFI_SSID : %s\r\n", user_data.WIFI_SSID);
        rt_kprintf("WIFI_PASSWORD : %s\r\n", user_data.WIFI_PASSWORD);
        rt_kprintf("EXAMPLE_PRODUCT_KEY : %s\r\n", user_data.EXAMPLE_PRODUCT_KEY);
        rt_kprintf("EXAMPLE_DEVICE_NAME : %s\r\n", user_data.EXAMPLE_DEVICE_NAME);
        rt_kprintf("EXAMPLE_DEVICE_SECRET : %s\r\n", user_data.EXAMPLE_DEVICE_SECRET);
				ai_wb2_ble_send_response();
        net_work_request_reconnect();
				net_work_request_wifi_scan();
    }

    /* ---- Device-control commands from phone (same format as before) ---- */
    if (strstr(data_P, "\"LED1\":")) {
        aliot_data.LED1.LED1 = strstr(data_P, "\"LED1\":1") ? 1 : 0;
        voice_sync_device_change("LED1", aliot_data.LED1.LED1);
    }
    if (strstr(data_P, "\"LED1Strategy\":")) {
        char *p = strstr(data_P, "\"LED1Strategy\":") + strlen("\"LED1Strategy\":");
        ProcessStrategy(p, "LED1Strategy");
    }
    if (strstr(data_P, "\"LED2\":")) {
        aliot_data.LED2.LED2 = strstr(data_P, "\"LED2\":1") ? 1 : 0;
        voice_sync_device_change("LED2", aliot_data.LED2.LED2);
    }
    if (strstr(data_P, "\"LED2Strategy\":")) {
        char *p = strstr(data_P, "\"LED2Strategy\":") + strlen("\"LED2Strategy\":");
        ProcessStrategy(p, "LED2Strategy");
    }
    if (strstr(data_P, "\"pwm_light_coordinate\":")) {
        char *p = strstr(data_P, "\"pwm_light_coordinate\":");
        sscanf(p, "\"pwm_light_coordinate\":%d,", (int *)&aliot_data.LED2.pwm_light_coordinate);
        voice_sync_device_change("pwm_light_coordinate", 1);
    }
    if (strstr(data_P, "\"pwm_light_data\":")) {
        char *p = strstr(data_P, "\"pwm_light_data\":");
        sscanf(p, "\"pwm_light_data\":%d,", (int *)&aliot_data.LED2.pwm_light_data);
        voice_sync_device_change("pwm_light_coordinate", 1);
    }
    if (strstr(data_P, "\"Germicidal_lamp\":")) {
        aliot_data.Germicidal.Germicidal_lamp = strstr(data_P, "\"Germicidal_lamp\":1") ? 1 : 0;
        voice_sync_device_change("Germicidal", aliot_data.Germicidal.Germicidal_lamp);
    }
    if (strstr(data_P, "\"GermicidallampStrategy\":")) {
        char *p = strstr(data_P, "\"GermicidallampStrategy\":") + strlen("\"GermicidallampStrategy\":");
        ProcessStrategy(p, "GermicidallampStrategy");
    }
		if (strstr(data_P, "\"Feed\":")) {
        g_feed.Feed.Feed = strstr(data_P, "\"Feed\":1") ? 1 : 0;
    }
    if (strstr(data_P, "\"FeedStrategy\":")) {
        char *p = strstr(data_P, "\"FeedStrategy\":") + strlen("\"FeedStrategy\":");
        ProcessStrategy(p, "FeedStrategy");
    }
    if (strstr(data_P, "\"Temp5\":")) {
        aliot_data.Temp5.Temp5 = strstr(data_P, "\"Temp5\":1") ? 1 : 0;
        voice_sync_device_change("Temp5", aliot_data.Temp5.Temp5);
    }
    if (strstr(data_P, "\"Temp5Strategy\":")) {
        char *p = strstr(data_P, "\"Temp5Strategy\":") + strlen("\"Temp5Strategy\":");
        ProcessStrategy(p, "Temp5Strategy");
    }
    if (strstr(data_P, "\"Temp6\":")) {
        aliot_data.Temp6.Temp6 = strstr(data_P, "\"Temp6\":1") ? 1 : 0;
        voice_sync_device_change("Temp6", aliot_data.Temp6.Temp6);
    }
    if (strstr(data_P, "\"Temp6Strategy\":")) {
        char *p = strstr(data_P, "\"Temp6Strategy\":") + strlen("\"Temp6Strategy\":");
        ProcessStrategy(p, "Temp6Strategy");
    }
    if (strstr(data_P, "\"One_Rinse_Time\":")) {
        char *p = strstr(data_P, "\"One_Rinse_Time\":");
        sscanf(p, "\"One_Rinse_Time\":%d,", (int *)&aliot_data.Rinse.One_Rinse_Time);
    }
    if (strstr(data_P, "\"interval_Time\":")) {
        char *p = strstr(data_P, "\"interval_Time\":");
        sscanf(p, "\"interval_Time\":%d,", (int *)&aliot_data.Rinse.interval_Time);
    }
    if (strstr(data_P, "\"Rinse_Time\":")) {
        /* 排除 One_Rinse_Time 的子串干扰：One_Rinse_Time 中 Rinse_Time 前是 '_'，独立字段前是 '"' */
        char *p = strstr(data_P, "\"Rinse_Time\":");
        if (p == data_P || *(p - 1) != '_') {
            sscanf(p, "\"Rinse_Time\":%d,", (int *)&aliot_data.Rinse.Rinse_Time);
        }
    }
    if (strstr(data_P, "\"Once_Rinse\":")) {
        char *p = strstr(data_P, "\"Once_Rinse\":");
        uint8_t v = 0;
        sscanf(p, "\"Once_Rinse\":%d,", (int *)&v);
        aliot_data.Once_Rinse = v;
        Aliyun_Property_Reported("{\"Once_Rinse\":0}");
    }
    if (strstr(data_P, "\"One_Change_Water_Time\":")) {
        char *p = strstr(data_P, "\"One_Change_Water_Time\":");
        sscanf(p, "\"One_Change_Water_Time\":%d,", (int *)&aliot_data.Change_Water.One_Change_Water_Time);
    }
    if (strstr(data_P, "\"Pump_gear\":")) {
        char *p = strstr(data_P, "\"Pump_gear\":");
        sscanf(p, "\"Pump_gear\":%d,", (int *)&aliot_data.CirculationPump.Pump_gear);
    }
    if (strstr(data_P, "\"wave_gear\":")) {
        char *p = strstr(data_P, "\"wave_gear\":");
        sscanf(p, "\"wave_gear\":%d,", (int *)&aliot_data.WavePump.wave_gear);
    }
    if (strstr(data_P, "\"CirculationPump\":")) {
        aliot_data.CirculationPump.CirculationPump = strstr(data_P, "\"CirculationPump\":1") ? 1 : 0;
        voice_sync_device_change("CirculationPump", aliot_data.CirculationPump.CirculationPump);
    }
    if (strstr(data_P, "\"CirculationPumpStrategy\":")) {
        char *p = strstr(data_P, "\"CirculationPumpStrategy\":") + strlen("\"CirculationPumpStrategy\":");
        ProcessStrategy(p, "CirculationPumpStrategy");
    }
    if (strstr(data_P, "\"Lack_water\":")) {
        aliot_data.Lack_water = strstr(data_P, "\"Lack_water\":1") ? 1 : 0;
    }
    if (strstr(data_P, "\"WavePump\":")) {
        aliot_data.WavePump.WavePump = strstr(data_P, "\"WavePump\":1") ? 1 : 0;
        voice_sync_device_change("WavePump", aliot_data.WavePump.WavePump);
    }
    if (strstr(data_P, "\"WavePumpStrategy\":")) {
        char *p = strstr(data_P, "\"WavePumpStrategy\":") + strlen("\"WavePumpStrategy\":");
        ProcessStrategy(p, "WavePumpStrategy");
    }
    if (strstr(data_P, "\"Filter_water\":")) {
        aliot_data.Filter_water = strstr(data_P, "\"Filter_water\":1") ? 1 : 0;
    }
    if (strstr(data_P, "\"ChangeWater\":")) {
        aliot_data.Change_Water.ChangeWater = strstr(data_P, "\"ChangeWater\":1") ? 1 : 0;
        voice_sync_device_change("ChangeWater", aliot_data.Change_Water.ChangeWater);
    }
    if (strstr(data_P, "\"RinsePump\":")) {
        aliot_data.Rinse.RinsePump = strstr(data_P, "\"RinsePump\":1") ? 1 : 0;
        voice_sync_device_change("RinsePump", aliot_data.Rinse.RinsePump);
    }
    /* 排污控制 */
    if (strstr(data_P, "\"DrainageCmd\":")) {
        char *p = strstr(data_P, "\"DrainageCmd\":");
        sscanf(p, "\"DrainageCmd\":%d,", (int *)&aliot_data.DrainageCmd);
    }
    if (strstr(data_P, "\"WorkMode\":")) {
        char *p = strstr(data_P, "\"WorkMode\":");
        uint8_t wm = 0;
        sscanf(p, "\"WorkMode\":%d,", (int *)&wm);
        if (wm <= 3) {
            aliot_data.WorkMode = wm;
            char reply[50] = {'\0'};
            snprintf(reply, sizeof(reply), "{\"WorkMode\":%d}", aliot_data.WorkMode);
            Aliyun_Property_Reported(reply);
            rt_kprintf("WorkMode = %d (BLE set)\r\n", aliot_data.WorkMode);
        }
    }
}

/* =================== Main receive thread ======================== */

static void ai_wb2_entry(void *parameter)
{
    uint32_t  data[2];
    rt_err_t  result;
    void     *data_P;

    /* Enable UART idle-line interrupt receive */
    __HAL_UART_ENABLE_IT(ai_wb2_uart, UART_IT_IDLE);
    HAL_UARTEx_ReceiveToIdle_IT(ai_wb2_uart, ai_wb2_rx_buff,
                                sizeof(ai_wb2_rx_buff));

    /* Module enable (active-high) */
    HAL_GPIO_WritePin(ESP_EN_GPIO_Port, ESP_EN_Pin, GPIO_PIN_SET);
    rt_thread_delay(100);

    while (1) {
        rt_thread_delay(10);
        result = rt_mq_recv(AI_WB2_DATA_MQ, data, 8, RT_WAITING_FOREVER);
        if (result != RT_EOK) continue;

        data_P = (void *)data[0];

        /* Parse scan rows before ACK handling; DONE may share the last packet. */
        if (strstr((char *)data_P, "+WSCAN:")) {
            parse_wifi_scan_results((char *)data_P);
        } else if (g_scan_header_seen) {
            char fake_buf[AI_WB2_RX_BUF_SIZE];
            snprintf(fake_buf, sizeof(fake_buf), "+WSCAN:%s", (char *)data_P);
            parse_wifi_scan_results(fake_buf);
        }

        /* 打印模块发回的所有数据 - 用于诊断BLE连接断网问题 */
        //rt_kprintf("[RX] %s\r\n", (char *)data_P);

        /* ---------- AT command ACK path ---------- */
        if (AI_WB2_ACK == 1) {
            if (strstr(data_P, ai_wb2_resp_match) != NULL) {
                AI_WB2_ACK = 0;

                /* Extract BLE MAC if the response contains it */
                if (strstr((char *)data_P, "+BLEMAC:")) {
                    char *colon = strstr((char *)data_P, "+BLEMAC:");
                    if (colon) {
                        colon += strlen("+BLEMAC:");
                        /* Copy up to 12 hex chars */
                        int cnt = 0;
                        for (int i = 0; colon[i] && cnt < 12; i++) {
                            char c = colon[i];
                            if ((c >= '0' && c <= '9') ||
                                (c >= 'a' && c <= 'f') ||
                                (c >= 'A' && c <= 'F')) {
                                MAC_DATA[cnt++] = c;
                            }
                        }
                        MAC_DATA[cnt] = '\0';
                        rt_kprintf("BLE MAC: %s\n", MAC_DATA);
                    }
                }

                rt_event_send(&ai_wb2_read_event, EVENT_AI_WB2_READ);
            } else {
                /* 
                 * 等待AT响应期间，处理MQTT订阅消息、BLE数据和WIFI扫描结果
                 * BLE数据格式: +DATA:<长度>,<实际数据>
                 */
                char *mqtt_pos = strstr(data_P, "+EVENT:MQTT_SUB,");
                if (mqtt_pos) {
                    parseMqttMessage(mqtt_pos);
                }
                /* MQTT断线事件即使在等待期间也处理 */
                if (strstr(data_P, "+EVENT:MQTT_DISCONNECT")) {
                    rt_kprintf("MQTT disconnected!\r\n");
                    extern uint8_t connect_status;
                    connect_status = 0;
                }
                /* BLE数据(+DATA格式)在等待AT响应期间也处理 */
                {
                    char *ble_data = NULL;
                    char *data_pos = strstr(data_P, "+DATA:");
                    if (data_pos) {
                        /* 新格式: +DATA:<长度>,<实际数据> */
                        char *comma = strchr(data_pos + 6, ',');
                        if (comma) {
                            ble_data = comma + 1;
                        }
                    }
                    if (ble_data) {
                        if (strstr(ble_data, "Year:") || strstr(ble_data, "SSID:") ||
                            strstr(ble_data, "\"LED") ||
                            strstr(ble_data, "\"Temp") || strstr(ble_data, "\"Germicidal") ||
                            strstr(ble_data, "\"Pump_gear") || strstr(ble_data, "\"wave_gear") ||
                            strstr(ble_data, "\"CirculationPump") || strstr(ble_data, "\"WavePump") ||
                            strstr(ble_data, "\"WorkMode") || strstr(ble_data, "\"ChangeWater") ||
                            strstr(ble_data, "\"RinsePump") || strstr(ble_data, "\"Filter_water") ||
                            strstr(ble_data, "\"Lack_water") || strstr(ble_data, "\"One_")	||
                            strstr(ble_data, "\"DrainageCmd") || strstr(ble_data, "WIFI_SCAN")
												) {
                            rt_kprintf("BLE data (during AT wait): %s\r\n", ble_data);
                            process_ble_data(ble_data);
                        }
                    }
                }
            }
        } else {
            /* ---------- Unsolicited data ---------- */

            /* MQTT subscribed message (from Aliyun cloud) */
            {
                char *mqtt_pos = strstr(data_P, "+EVENT:MQTT_SUB,");
                if (mqtt_pos) {
                    parseMqttMessage(mqtt_pos);
                }
            }

            /* MQTT断线事件 → 通知net_work重连 */
            if (strstr(data_P, "+EVENT:MQTT_DISCONNECT")) {
                rt_kprintf("MQTT disconnected!\r\n");
                extern uint8_t connect_status;
                connect_status = 0;
            }

            /*
             * BLE data from phone
             * 新格式: +DATA:<长度>,<实际数据>
             * 旧格式: 直接透传的数据
             * 只处理看起来像BLE app命令的数据
             */
            {
                char *ble_data = NULL;
                char *data_pos = strstr(data_P, "+DATA:");
                
                if (data_pos) {
                    /* 新格式: +DATA:<长度>,<实际数据> */
                    char *comma = strchr(data_pos + 6, ',');
                    if (comma) {
                        ble_data = comma + 1;
                        rt_kprintf("BLE data (+DATA format): %s\r\n", ble_data);
                    }
                } else if (!strstr(data_P, "+MQTT") &&
                           !strstr(data_P, "+BLE") &&
                           !strstr(data_P, "+EVENT") &&
                           !strstr(data_P, "OK") &&
                           !strstr(data_P, "ERROR")) {
                    /* 旧格式: 直接透传的数据（无AT前缀） */
                    ble_data = data_P;
                }
                
                if (ble_data) {
                    /* Check for at least one known BLE command pattern */
                    if (strstr(ble_data, "Year:") || strstr(ble_data, "SSID:") ||
                        strstr(ble_data, "\"LED") ||
                        strstr(ble_data, "\"Temp") || strstr(ble_data, "\"Germicidal") ||
                        strstr(ble_data, "\"Pump_gear") || strstr(ble_data, "\"wave_gear") ||
                        strstr(ble_data, "\"CirculationPump") || strstr(ble_data, "\"WavePump") ||
                        strstr(ble_data, "\"WorkMode") || strstr(ble_data, "\"ChangeWater") ||
                        strstr(ble_data, "\"RinsePump") || strstr(ble_data, "\"Filter_water") ||
                        strstr(ble_data, "\"Lack_water") || strstr(ble_data, "\"One_") ||
                        strstr(ble_data, "\"Drainage") || strstr(ble_data, "WIFI_SCAN")) {
                        process_ble_data(ble_data);
                    }
                }
            }
        }
        uart_rx_pool_put(data_P);	//归还接收池块(中断里分配, 线程里归还)
    }
}

/* ======================== WiFi Init ============================== */

uint8_t ai_wb2_wifi_init(void)
{
    char cmd[128];
    uint8_t result = 0;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    /* 清空待处理事件 */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);
    rt_thread_delay(100);

    /* 不发 AT+RST，避免清除BLE广播配置 */

    /* 断开之前的WiFi连接（如果有） */
    send_at_cmd("AT+WDISCONNECT\r\n", "OK", 1000);
    rt_thread_mdelay(200);

    /* Basic AT check */
    if (send_at_cmd("ATE0\r\n", "OK", 1000)) {
        result++;
        rt_thread_mdelay(200);

        /* Station mode */
        send_at_cmd_nowait("AT+WMODE=1,0\r\n");
        rt_thread_mdelay(200);

        /* Connect to WiFi */
        snprintf(cmd, sizeof(cmd),
                 "AT+WJAP=\"%s\",\"%s\"\r\n",
                 user_data.WIFI_SSID, user_data.WIFI_PASSWORD);
        if (send_at_cmd(cmd, "OK", 10000)) {
            result++;
        }
    }
    rt_kprintf("\r\nai_wb2_wifi_init = %d\r\n", result);

    rt_mutex_release(&at_mutex);
    return result;
}

/* ======================== WiFi Scan ============================== */

/**
 * Scan for available WiFi networks.
 * @param results Pointer to array of wifi_scan_result_t to store results
 * @param max_count Maximum number of results to return
 * @return Number of networks found, 0 on failure
 */
uint8_t ai_wb2_wifi_scan(wifi_scan_result_t *results, uint8_t max_count)
{
    uint8_t count = 0;
    rt_err_t scan_result;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    /* Clear any stale events */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);

    /* Clear previous scan results */
    memset(g_scan_results, 0, sizeof(g_scan_results));
    g_scan_count = 0;
    g_scan_header_seen = 0;

    /* Send scan command and wait for response */
    AI_WB2_ACK = 1;
    rt_thread_mdelay(100);
    memset(ai_wb2_resp_match, '\0', sizeof(ai_wb2_resp_match));
    strncpy(ai_wb2_resp_match, "+EVENT:WIFI_SCAN_DONE", sizeof(ai_wb2_resp_match) - 1);

    rt_kprintf("[TX] AT+WSCAN\r\n");
    HAL_UART_Transmit(ai_wb2_uart, (uint8_t *)"AT+WSCAN\r\n", 10, AI_WB2_TX_TIMEOUT_MS);

    /* Return as soon as the module reports that all scan rows were received. */
    scan_result = rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                                RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                                rt_tick_from_millisecond(15000), NULL);
    AI_WB2_ACK = 0;
    g_scan_header_seen = 0;

    if (scan_result == RT_EOK) {
        rt_kprintf("WiFi scan done, rows=%u\r\n", g_scan_count);
    } else {
        rt_kprintf("WiFi scan timeout, partial rows=%u\r\n", g_scan_count);
    }

    /* Copy results to caller's buffer */
    if (max_count > g_scan_count) {
        max_count = g_scan_count;
    }
    if (results && max_count > 0) {
        memcpy(results, g_scan_results, max_count * sizeof(wifi_scan_result_t));
    }
    count = g_scan_count;

    //rt_kprintf("WiFi scan complete: %d networks found\r\n", count);

    rt_mutex_release(&at_mutex);
    return count;
}

/**
 * Try to connect to WiFi with fallback to similar SSID.
 * First tries the exact SSID, if it fails, scans for similar networks.
 * @param ssid Target SSID name
 * @param password WiFi password
 * @return 2 on success, 0 on failure
 */
uint8_t ai_wb2_wifi_connect_with_fallback(const char *ssid, const char *password)
{
    char cmd[256];
    uint8_t result = 0;
    int best_match_idx = -1;

    /* Reset error reason */
    g_wifi_error_reason = NULL;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    /* Clear any stale events */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);
    rt_thread_mdelay(100);

    /* Disconnect previous connection if any */
    send_at_cmd("AT+WDISCONNECT\r\n", "OK", 1000);
    rt_thread_mdelay(200);

    /* Basic AT check */
    if (!send_at_cmd("ATE0\r\n", "OK", 1000)) {
        rt_kprintf("AT command check failed\r\n");
        g_wifi_error_reason = "module_error";
        rt_mutex_release(&at_mutex);
        ai_wb2_ble_send_wifi_error("module_error");
        return 0;
    }
    rt_thread_mdelay(200);

    /* Set station mode */
    send_at_cmd_nowait("AT+WMODE=1,0\r\n");
    rt_thread_mdelay(200);

    /* Try to connect to the specified SSID (reduced timeout: 8s) */
    rt_kprintf("Trying to connect to: %s\r\n", ssid);
    snprintf(cmd, sizeof(cmd), "AT+WJAP=\"%s\",\"%s\"\r\n", ssid, password);

    if (send_at_cmd(cmd, "OK", 8000)) {
        rt_kprintf("Connected to: %s\r\n", ssid);
        g_wifi_error_reason = NULL;
        rt_mutex_release(&at_mutex);
        return 2;  /* Success */
    }

    /* Connection failed - try to find similar SSID */
    rt_kprintf("Failed to connect to '%s', scanning for similar networks...\r\n", ssid);

    /* Set error reason - SSID not found or password wrong */
    g_wifi_error_reason = "ssid_not_found";

    /* Clear scan results flag before scan */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 0, NULL);
    memset(g_scan_results, 0, sizeof(g_scan_results));
    g_scan_count = 0;
    g_scan_header_seen = 0;

    /* Send scan command - wait for WIFI_SCAN_DONE event */
    AI_WB2_ACK = 1;
    memset(ai_wb2_resp_match, '\0', sizeof(ai_wb2_resp_match));
    strncpy(ai_wb2_resp_match, "+EVENT:WIFI_SCAN_DONE", sizeof(ai_wb2_resp_match) - 1);

    rt_kprintf("[TX] AT+WSCAN\r\n");
    HAL_UART_Transmit(ai_wb2_uart, (uint8_t *)"AT+WSCAN\r\n", 10, AI_WB2_TX_TIMEOUT_MS);

    /* Wait for WIFI_SCAN_DONE event (max 30 seconds) */
    rt_event_recv(&ai_wb2_read_event, EVENT_AI_WB2_READ,
                  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 30000, NULL);
    AI_WB2_ACK = 0;
    g_scan_header_seen = 0;

    rt_kprintf("Scan completed, found %d networks\r\n", g_scan_count);

    /* Print all found networks for debugging - commented out */
    /*
    {
        int i;
        for (i = 0; i < g_scan_count; i++) {
            rt_kprintf("  [%d] %s (CH:%d, RSSI:%d, SEC:%s)\r\n",
                       i + 1, g_scan_results[i].ssid,
                       g_scan_results[i].channel,
                       g_scan_results[i].rssi,
                       g_scan_results[i].security);
        }
    }
    */

    /* 70% tolerates small edits without selecting a common-prefix network. */
    best_match_idx = find_best_matching_ssid(ssid, 70);

    if (best_match_idx >= 0) {
        rt_kprintf("Attempting to connect to similar network: %s\r\n",
                   g_scan_results[best_match_idx].ssid);

        /* Try to connect to the similar network with same password */
        snprintf(cmd, sizeof(cmd), "AT+WJAP=\"%s\",\"%s\"\r\n",
                 g_scan_results[best_match_idx].ssid, password);

        if (send_at_cmd(cmd, "OK", 8000)) {
            rt_kprintf("Connected to similar network: %s (was looking for: %s)\r\n",
                       g_scan_results[best_match_idx].ssid, ssid);
            
            /* Save the correct SSID to flash for next boot */
            memset(user_data.WIFI_SSID, 0, sizeof(user_data.WIFI_SSID));
            memcpy(user_data.WIFI_SSID, g_scan_results[best_match_idx].ssid,
                   strlen(g_scan_results[best_match_idx].ssid));
            save_connect_data(&user_data);
            rt_kprintf("Saved correct SSID to flash: %s\r\n", user_data.WIFI_SSID);
            
            g_wifi_error_reason = NULL;  /* Clear error on success */
            result = 2;  /* Success */
        } else {
            rt_kprintf("Failed to connect to similar network: %s\r\n",
                       g_scan_results[best_match_idx].ssid);
            g_wifi_error_reason = "password_error";
        }
    } else {
        rt_kprintf("No similar WiFi network found for: %s\r\n", ssid);
        g_wifi_error_reason = "ssid_not_found";
    }

    rt_mutex_release(&at_mutex);

    /* BLE sending takes at_mutex itself, so notify only after releasing it. */
    if (g_wifi_error_reason != NULL) {
        ai_wb2_ble_send_wifi_error(g_wifi_error_reason);
    }
    return result;
}

/* ======================== MQTT Init ============================== */

uint8_t ai_wb2_mqtt_init(void)
{
    char cmd[300] = {0};
    char clientId[150] = {0};
    char username[65]  = {0};
    char password[65]  = {0};
    char hosturl[65]   = {0};
    uint8_t ret = 0;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    /* Compute Aliyun MQTT sign */
    aiotMqttSign(user_data.EXAMPLE_PRODUCT_KEY,
                 user_data.EXAMPLE_DEVICE_NAME,
                 user_data.EXAMPLE_DEVICE_SECRET,
                 clientId, username, password);

    /* Escape special chars in clientId for AT command */
    addSlashBeforeChars(clientId);

    /* MQTT host */
    snprintf(hosturl, sizeof(hosturl), MQTT_HOSTURL,
             user_data.EXAMPLE_PRODUCT_KEY);
    snprintf(cmd, sizeof(cmd), "AT+MQTT=1,%s\r\n", hosturl);
    if (!send_at_cmd(cmd, "OK", 5000)) goto out;

    /* MQTT port */
    snprintf(cmd, sizeof(cmd), "AT+MQTT=2,%s\r\n", MQTT_PORT);
    if (!send_at_cmd(cmd, "OK", 2000)) goto out;

    /* Clean session */
    if (!send_at_cmd("AT+MQTT=3,1\r\n", "OK", 2000)) goto out;

    /* Client ID */
    snprintf(cmd, sizeof(cmd), "AT+MQTT=4,\"%s\"\r\n", clientId);
    if (!send_at_cmd(cmd, "OK", 2000)) goto out;

    /* Username */
    snprintf(cmd, sizeof(cmd), "AT+MQTT=5,\"%s\"\r\n", username);
    if (!send_at_cmd(cmd, "OK", 2000)) goto out;

    /* Password */
    snprintf(cmd, sizeof(cmd), "AT+MQTT=6,\"%s\"\r\n", password);
    if (!send_at_cmd(cmd, "OK", 2000)) goto out;

    /* Connect */
    if (!send_at_cmd("AT+MQTT\r\n", "OK", 5000)) goto out;

    /* Wait for actual MQTT connection event */
    if (!wait_at_notify("+EVENT:MQTT_CONNECT", AI_WB2_CONNECT_TIMEOUT_MS)) {
        rt_kprintf("MQTT connect event timeout\r\n");
        /* URC 超时意味着模组没真正连上,不能返回成功 */
        ret = 0;
        goto out;
    }
    ret = 1;

out:
    rt_mutex_release(&at_mutex);
    return ret;
}

/* ======================== MQTT Clean ============================= */

uint8_t ai_wb2_mqtt_clean(void)
{
    uint8_t ret = 0;
    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);
    if (send_at_cmd("AT+MQTTCLOSE\r\n", "OK", 1000))
        ret = 1;
    rt_mutex_release(&at_mutex);
    return ret;
}

/* ======================== MQTT Subscribe ========================= */

void ai_wb2_mqtt_sub(char *topic, uint8_t qos)
{
    char cmd[256] = {0};
    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);
    snprintf(cmd, sizeof(cmd), "AT+MQTTSUB=%s,%d\r\n", topic, qos);
    send_at_cmd_nowait(cmd);
    rt_thread_mdelay(200);  /* 等模块处理完订阅 */
    rt_mutex_release(&at_mutex);
}

/* ======================== MQTT Unsubscribe ======================= */

void ai_wb2_mqtt_unsub(char *topic)
{
    char cmd[256] = {0};
    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);
    snprintf(cmd, sizeof(cmd), "AT+MQTTUNSUB=0,\"%s\"\r\n", topic);
    send_at_cmd_nowait(cmd);
    rt_thread_mdelay(200);
    rt_mutex_release(&at_mutex);
}

/* ======================== MQTT Publish =========================== */

void ai_wb2_mqtt_pub(char *topic, char *data, uint8_t qos)
{
    char cmd[256] = {0};
    char pubdata[256] = {0};
    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);
    strcpy(pubdata, data);
    addSlashBeforeChars(pubdata);
    snprintf(cmd, sizeof(cmd), "AT+MQTTPUB=%s,%d,0,%s\r\n",
             topic, qos, pubdata);
    send_at_cmd_nowait(cmd);
    rt_thread_mdelay(200);
    rt_mutex_release(&at_mutex);
}

/* ==================== MQTT Publish RAW =========================== */

int ai_wb2_mqtt_pub_raw(char *topic, char *data, uint8_t qos)
{
    char cmd[256] = {0};
    int ret = 0;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    snprintf(cmd, sizeof(cmd),
             "AT+MQTTPUBRAW=%s,%d,0,%d\r\n",
             topic, qos, (int)strlen(data));
    //rt_kprintf("cmd: %s\r\n", cmd);
    if (send_at_cmd(cmd, ">", 1000)) {
        rt_kprintf("data: %s\r\n", data);
        send_at_cmd_nowait(data);
        rt_kprintf("MQTTPUBRAW Success!!!\r\n");
        ret = 1;
    }

    rt_mutex_release(&at_mutex);
    return ret;
}

/* ======================== BLE Send =============================== */

/**
 * Send data via BLE transparent transmission (AT+BLESENDRAW,无转义问题).
* 内部以 AT+BLESENDRAW=<len> + 原始 hex 模式,避免 JSON 中逗号/引号被误解析
 * @param data Data to send (null-terminated string,长度上限 200 字节)
 * @return 1 on success, 0 on failure
 */
uint8_t ai_wb2_ble_send_raw(const char *data)
{
    char cmd[64];
    int len;
    uint8_t ret = 0;

    if (!data) return 0;

    len = strlen(data);
    if (len == 0 || len > 200) return 0;

    rt_mutex_take(&at_mutex, RT_WAITING_FOREVER);

    /* 步骤1: 通知模组准备接收 len 字节 */
    snprintf(cmd, sizeof(cmd), "AT+BLESENDRAW=%d\r\n", len);
    if (!send_at_cmd(cmd, ">", 1000)) {
        rt_kprintf("BLE raw: ready prompt timeout\r\n");
        goto out;
    }

    /* 步骤2: 直接发原始数据(JSON 含逗号引号不用转义) */
    HAL_UART_Transmit(ai_wb2_uart, (uint8_t *)data, (uint16_t)len, AI_WB2_TX_TIMEOUT_MS);

    /* 步骤3: 纯等 OK 响应,不再发指令 */
    if (wait_at_notify("OK", 2000)) {
        ret = 1;
    } else {
        rt_kprintf("BLE raw send failed\r\n");
    }

out:
    rt_mutex_release(&at_mutex);
    return ret;
}

/**
 * 兼容旧接口,内部转用 BLESENDRAW。
 * @param data Data to send (null-terminated string)
 * @return 1 on success, 0 on failure
 */
uint8_t ai_wb2_ble_send(const char *data)
{
    return ai_wb2_ble_send_raw(data);
}

static void json_escape_ssid(const char *ssid, char *output, size_t output_size)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t used = 0;

    while (*ssid && used + 1 < output_size) {
        const unsigned char *utf8 = (const unsigned char *)ssid;
        unsigned char ch = *utf8;
        uint32_t codepoint = 0;
        size_t sequence_len = 1;

        if (ch == '"' || ch == '\\') {
            if (used + 2 >= output_size) break;
            output[used++] = '\\';
            output[used++] = (char)ch;
            ssid++;
        } else if (ch < 0x20) {
            if (used + 6 >= output_size) break;
            output[used++] = '\\';
            output[used++] = 'u';
            output[used++] = '0';
            output[used++] = '0';
            output[used++] = hex[ch >> 4];
            output[used++] = hex[ch & 0x0F];
            ssid++;
        } else if (ch < 0x80) {
            output[used++] = (char)ch;
            ssid++;
        } else {
            if ((ch & 0xE0) == 0xC0 &&
                (utf8[1] & 0xC0) == 0x80) {
                codepoint = ((uint32_t)(ch & 0x1F) << 6) |
                            (uint32_t)(utf8[1] & 0x3F);
                sequence_len = 2;
                if (codepoint < 0x80) codepoint = 0;
            } else if ((ch & 0xF0) == 0xE0 &&
                       (utf8[1] & 0xC0) == 0x80 &&
                       (utf8[2] & 0xC0) == 0x80) {
                codepoint = ((uint32_t)(ch & 0x0F) << 12) |
                            ((uint32_t)(utf8[1] & 0x3F) << 6) |
                            (uint32_t)(utf8[2] & 0x3F);
                sequence_len = 3;
                if (codepoint < 0x800 ||
                    (codepoint >= 0xD800 && codepoint <= 0xDFFF)) {
                    codepoint = 0;
                }
            } else if ((ch & 0xF8) == 0xF0 &&
                       (utf8[1] & 0xC0) == 0x80 &&
                       (utf8[2] & 0xC0) == 0x80 &&
                       (utf8[3] & 0xC0) == 0x80) {
                codepoint = ((uint32_t)(ch & 0x07) << 18) |
                            ((uint32_t)(utf8[1] & 0x3F) << 12) |
                            ((uint32_t)(utf8[2] & 0x3F) << 6) |
                            (uint32_t)(utf8[3] & 0x3F);
                sequence_len = 4;
                if (codepoint < 0x10000 || codepoint > 0x10FFFF) {
                    codepoint = 0;
                }
            }

            if (codepoint == 0) {
                output[used++] = '?';
                ssid++;
            } else if (codepoint <= 0xFFFF) {
                if (used + 6 >= output_size) break;
                output[used++] = '\\';
                output[used++] = 'u';
                output[used++] = hex[(codepoint >> 12) & 0x0F];
                output[used++] = hex[(codepoint >> 8) & 0x0F];
                output[used++] = hex[(codepoint >> 4) & 0x0F];
                output[used++] = hex[codepoint & 0x0F];
                ssid += sequence_len;
            } else {
                uint32_t value;
                uint16_t high_surrogate;
                uint16_t low_surrogate;

                if (used + 12 >= output_size) break;
                value = codepoint - 0x10000;
                high_surrogate = (uint16_t)(0xD800 + (value >> 10));
                low_surrogate = (uint16_t)(0xDC00 + (value & 0x3FF));
                output[used++] = '\\';
                output[used++] = 'u';
                output[used++] = hex[(high_surrogate >> 12) & 0x0F];
                output[used++] = hex[(high_surrogate >> 8) & 0x0F];
                output[used++] = hex[(high_surrogate >> 4) & 0x0F];
                output[used++] = hex[high_surrogate & 0x0F];
                output[used++] = '\\';
                output[used++] = 'u';
                output[used++] = hex[(low_surrogate >> 12) & 0x0F];
                output[used++] = hex[(low_surrogate >> 8) & 0x0F];
                output[used++] = hex[(low_surrogate >> 4) & 0x0F];
                output[used++] = hex[low_surrogate & 0x0F];
                ssid += sequence_len;
            }
        }
    }
    output[used] = '\0';
}

void ai_wb2_ble_send_wifi_list(void)
{
    char message[200];
    char escaped_ssid[97];
    uint8_t sent[MAX_SCAN_RESULTS] = {0};
    uint8_t unique_count = 0;
    uint8_t sent_count = 0;
    int i, j;

    for (i = 0; i < g_scan_count; i++) {
        uint8_t best = 1;
        for (j = 0; j < g_scan_count; j++) {
            if (i != j && strcmp(g_scan_results[i].ssid, g_scan_results[j].ssid) == 0 &&
                (g_scan_results[j].rssi > g_scan_results[i].rssi ||
                 (g_scan_results[j].rssi == g_scan_results[i].rssi && j < i))) {
                best = 0;
                break;
            }
        }
        if (best) unique_count++;
    }

    snprintf(message, sizeof(message),
             "{\"TYPE\":\"WIFI_LIST_BEGIN\",\"COUNT\":%u}", unique_count);
    rt_kprintf("BLE WiFi list begin, count=%u\r\n", unique_count);
    if (!ai_wb2_ble_send_raw(message)) {
        rt_kprintf("BLE WiFi list begin send failed\r\n");
        return;
    }

    while (sent_count < unique_count) {
        int best_idx = -1;

        for (i = 0; i < g_scan_count; i++) {
            uint8_t duplicate = 0;
            if (sent[i]) continue;

            for (j = 0; j < g_scan_count; j++) {
                if (sent[j] && strcmp(g_scan_results[i].ssid, g_scan_results[j].ssid) == 0) {
                    duplicate = 1;
                    break;
                }
            }
            if (!duplicate && (best_idx < 0 ||
                g_scan_results[i].rssi > g_scan_results[best_idx].rssi)) {
                best_idx = i;
            }
        }
        if (best_idx < 0) break;

        for (j = 0; j < g_scan_count; j++) {
            if (strcmp(g_scan_results[best_idx].ssid, g_scan_results[j].ssid) == 0) {
                sent[j] = 1;
                if (g_scan_results[j].rssi > g_scan_results[best_idx].rssi) {
                    best_idx = j;
                }
            }
        }

        json_escape_ssid(g_scan_results[best_idx].ssid, escaped_ssid, sizeof(escaped_ssid));
        snprintf(message, sizeof(message),
                 "{\"TYPE\":\"WIFI_LIST_ITEM\",\"INDEX\":%u,\"SSID\":\"%s\",\"RSSI\":%d}",
                 ++sent_count, escaped_ssid, g_scan_results[best_idx].rssi);
        if (!ai_wb2_ble_send_raw(message)) {
            rt_kprintf("BLE WiFi list item %u send failed\r\n", sent_count);
            break;
        }
        rt_thread_mdelay(50);
    }

    snprintf(message, sizeof(message),
             "{\"TYPE\":\"WIFI_LIST_END\",\"COUNT\":%u}", sent_count);
    if (ai_wb2_ble_send_raw(message)) {
        rt_kprintf("BLE WiFi list end, sent=%u\r\n", sent_count);
    } else {
        rt_kprintf("BLE WiFi list end send failed, sent=%u\r\n", sent_count);
    }
}

/**
 * 配置蓝牙自动重连(AT+BLEAUTOCON)。
 * 替代单次 AT+BLECONNECT,支持断开后自动重连。
 * @param mac 目标蓝牙 MAC (小写无分隔,例如 "a4c13812505c");传 NULL/FALSE 表示仅按 UUID
 * @param uuid 目标服务 UUID 末两位 (例如 "e455");传 NULL/FALSE 表示仅按 MAC
 */
void ai_wb2_ble_setup_auto_connect(const char *mac, const char *uuid)
{
    char cmd[128];
    const char *m = (mac && strcmp(mac, "FALSE") != 0) ? mac : "FALSE";
    const char *u = (uuid && strcmp(uuid, "FALSE") != 0) ? uuid : "FALSE";

    snprintf(cmd, sizeof(cmd), "AT+BLEAUTOCON=%s,%s,1\r\n", m, u);
    send_at_cmd(cmd, "OK", 2000);
}

/**
 * Send WiFi connection status via BLE.
 * Format: {"WIFI_SSID":"xxx","STATUS":x,"MSG":"xxx"}
 * STATUS: 0=disconnected, 1=connected
 * MSG: "connected", "connecting", "wifi_failed", "password_error", "ssid_not_found"
 */
void ai_wb2_ble_send_wifi_status(void)
{
    char status_data[256];
    
    if (connect_status == 1) {
        /* WiFi and MQTT connected */
        snprintf(status_data, sizeof(status_data),
                 "{\"WIFI_SSID\":\"%s\",\"STATUS\":1,\"MSG\":\"connected\"}",
                 user_data.WIFI_SSID);
    } else {
        /* WiFi disconnected or connecting */
        snprintf(status_data, sizeof(status_data),
                 "{\"WIFI_SSID\":\"%s\",\"STATUS\":0,\"MSG\":\"connecting\"}",
                 user_data.WIFI_SSID);
    }
    
    rt_kprintf("Sending WiFi status via BLE: %s\r\n", status_data);
    ai_wb2_ble_send(status_data);
}

/**
 * Send WiFi connection failure details via BLE.
 * Provides more specific error message to help user diagnose the issue.
 * @param reason Failure reason: "password_error", "ssid_not_found", "connect_failed"
 */
void ai_wb2_ble_send_wifi_error(const char *reason)
{
    char status_data[256];
    
    snprintf(status_data, sizeof(status_data),
             "{\"WIFI_SSID\":\"%s\",\"STATUS\":0,\"ERROR\":\"%s\",\"HINT\":\"Check nearby WiFi and try again\"}",
             user_data.WIFI_SSID, reason ? reason : "connect_failed");
    
    rt_kprintf("Sending WiFi error via BLE: %s\r\n", status_data);
    ai_wb2_ble_send(status_data);
}

/**
 * Send WiFi config response via BLE.
 * Provides more specific error message to help user diagnose the issue.
* @param reason Failure reason: "notify:1"
 */
void ai_wb2_ble_send_response(void)
{
    rt_kprintf("Sending response via BLE: %s\r\n",  "{\"notify\":\"1\"}");
    ai_wb2_ble_send( "{\"notify\":\"1\"}");
}



/* ======================== BLE Setup ============================== */

void ai_wb2_ble_setup(void)
{
    char cmd[100];

    /* Get BLE MAC C response parsed in receive thread */
	  send_at_cmd("AT+TRANSENTER=0,0\r\n", "OK", 1000);
    send_at_cmd("AT+BLEMAC?\r\n", "OK", 2000);

    /* Set BLE name (MAC全部大写) */
    if (MAC_DATA[0] != '\0') {
        char mac_upper[20];
        int i;
        for (i = 0; MAC_DATA[i] && i < (int)sizeof(mac_upper) - 1; i++) {
            mac_upper[i] = (MAC_DATA[i] >= 'a' && MAC_DATA[i] <= 'f')
                         ? (MAC_DATA[i] - 32) : MAC_DATA[i];
        }
        mac_upper[i] = '\0';
				#if defined(SYS_TYPE_FRESH_EMBEDDED) || defined(SYS_TYPE_FRESH_CUBE)
        snprintf(cmd, sizeof(cmd), "AT+BLENAME=Fish_%s\r\n", mac_upper);
				#endif
				#ifdef SYS_TYPE_SALTWATER
				snprintf(cmd, sizeof(cmd), "AT+BLENAME=SeaFish_%s\r\n", mac_upper);
				#endif
    } else {
        snprintf(cmd, sizeof(cmd), "AT+BLENAME=Fish_Device\r\n");
    }
    send_at_cmd(cmd, "OK", 2000);

    /* Peripheral mode */
    if (!send_at_cmd("AT+BLEMODE=0\r\n", "OK", 2000)) {
        /* 重试一次 */
        rt_thread_mdelay(500);
        send_at_cmd("AT+BLEMODE=0\r\n", "OK", 2000);
    }

/* 广播间隔 1600 (1秒) - 平衡功耗与被发现速度,默认 320 (200ms) 太频繁 */
    send_at_cmd("AT+BLEADVINTV=1600\r\n", "OK", 1000);

    /* Enable advertising */
    send_at_cmd("AT+BLEADVEN=1\r\n", "OK", 2000);
}

/* =================== RT-Thread init ============================== */

int ai_wb2_init(void)
{
    rt_thread_t tid = RT_NULL;
    rt_err_t result;

    result = rt_event_init(&ai_wb2_read_event, "ai_wb2_evt",
                           RT_IPC_FLAG_PRIO);
    if (result != RT_EOK) {
        rt_kprintf("init ai_wb2_read_event failed.\n");
        return -1;
    }

    result = rt_mutex_init(&at_mutex, "at_mtx", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK) {
        rt_kprintf("init at_mutex failed.\n");
        return -1;
    }

    AI_WB2_DATA_MQ = rt_mq_create("AI_WB2_MQ", 8, 10, RT_IPC_FLAG_FIFO);
    if (AI_WB2_DATA_MQ == RT_NULL) {
        rt_kprintf("create AI_WB2_DATA_MQ failed.\n");
        return -1;
    }

    tid = rt_thread_create("AI_WB2",
                           &ai_wb2_entry, RT_NULL,
                           AI_WB2_STACK_SIZE,
                           AI_WB2_PRIORITY,
                           AI_WB2_TIMESLICE);
    if (tid != RT_NULL)
        rt_thread_startup(tid);

    return RT_EOK;
}
INIT_APP_EXPORT(ai_wb2_init);

/* ================== MSH debug commands =========================== */

void aiwb2(int argc, char **argv)
{
    if (argc < 2) return;
    char *str = argv[1];

    if (strcmp(str, "res") == 0) {
        send_at_cmd_nowait("AT+RST\r\n");
    } else if (strcmp(str, "wifi") == 0) {
        rt_kprintf("ai_wb2_wifi_init() = %d\r\n", ai_wb2_wifi_init());
    } else if (strcmp(str, "wififb") == 0) {
        /* Test WiFi connection with fallback to similar SSID */
        if (argc >= 4) {
            rt_kprintf("Testing WiFi connect with fallback: SSID=%s\r\n", argv[2]);
            uint8_t result = ai_wb2_wifi_connect_with_fallback(argv[2], argv[3]);
            rt_kprintf("ai_wb2_wifi_connect_with_fallback() = %d\r\n", result);
        } else {
            rt_kprintf("Usage: aiwb2 wififb <ssid> <password>\r\n");
        }
    } else if (strcmp(str, "scan") == 0) {
        /* Test WiFi scan */
        wifi_scan_result_t results[MAX_SCAN_RESULTS];
        uint8_t count = ai_wb2_wifi_scan(results, MAX_SCAN_RESULTS);
        rt_kprintf("WiFi scan results: %d networks\r\n", count);
        int i;
        for (i = 0; i < count; i++) {
            rt_kprintf("  [%d] %s (CH:%d, RSSI:%d, SEC:%s, BSSID:%s)\r\n",
                       i + 1, results[i].ssid, results[i].channel,
                       results[i].rssi, results[i].security, results[i].bssid);
        }
    } else if (strcmp(str, "similarity") == 0) {
        /* Test SSID similarity calculation */
        if (argc >= 4) {
            int sim = ssid_similarity(argv[2], argv[3]);
            rt_kprintf("Similarity between '%s' and '%s': %d%%\r\n", argv[2], argv[3], sim);
        } else {
            rt_kprintf("Usage: aiwb2 similarity <ssid1> <ssid2>\r\n");
        }
    } else if (strcmp(str, "mqtt") == 0) {
        rt_kprintf("ai_wb2_mqtt_init() = %d\r\n", ai_wb2_mqtt_init());
    } else if (strcmp(str, "mqttclose") == 0) {
        ai_wb2_mqtt_clean();
    } else if (strcmp(str, "ble") == 0) {
        ai_wb2_ble_setup();
    }
}
MSH_CMD_EXPORT(aiwb2, Ai-WB2-07S test commands (wifi/wififb/scan/similarity/mqtt/ble));

void aliset(int argc, char **argv)
{
    if (argc < 3) return;
    char *str1 = argv[1];
    char *str2 = argv[2];

    if (strcmp(str1, "Name") == 0) {
        memset(user_data.EXAMPLE_PRODUCT_KEY, 0, sizeof(user_data.EXAMPLE_PRODUCT_KEY));
        memset(user_data.EXAMPLE_DEVICE_NAME, 0, sizeof(user_data.EXAMPLE_DEVICE_NAME));
        memcpy(user_data.EXAMPLE_PRODUCT_KEY, "a1PTNk56P33", strlen("a1PTNk56P33"));
        memcpy(user_data.EXAMPLE_DEVICE_NAME, str2, strlen(str2));
        save_connect_data(&user_data);
        rt_kprintf("\r\nDEVICE_NAME Set OK\r\n");
    } else if (strcmp(str1, "Pass") == 0) {
        memset(user_data.EXAMPLE_PRODUCT_KEY, 0, sizeof(user_data.EXAMPLE_PRODUCT_KEY));
        memset(user_data.EXAMPLE_DEVICE_SECRET, 0, sizeof(user_data.EXAMPLE_DEVICE_SECRET));
        memcpy(user_data.EXAMPLE_PRODUCT_KEY, "a1PTNk56P33", strlen("a1PTNk56P33"));
        memcpy(user_data.EXAMPLE_DEVICE_SECRET, str2, strlen(str2));
        save_connect_data(&user_data);
        rt_kprintf("\r\nDEVICE_SECRET Set OK\r\n");
    }
}
MSH_CMD_EXPORT(aliset, Aliyun credential set);