#include "esp32_s3_link.h"

#include <string.h>

#include "rtthread.h"
#include "rthw.h"
#include "usart.h"

#define ESP32_S3_LINK_RX_CHUNK       256U
#define ESP32_S3_LINK_RX_RING_SIZE  4096U
#define ESP32_S3_LINK_MAX_ENCODED     2112U
#define ESP32_S3_LINK_HEADER_SIZE     5U
#define ESP32_S3_LINK_CRC_SIZE        2U
#define ESP32_S3_LINK_THREAD_STACK    3072U

static uint8_t link_uart_rx_buffer[ESP32_S3_LINK_RX_CHUNK];
static uint8_t link_uart_rx_ring[ESP32_S3_LINK_RX_RING_SIZE];
static volatile uint16_t link_uart_rx_head;
static volatile uint16_t link_uart_rx_tail;
static volatile uint8_t link_uart_rx_overflow;
static uint8_t encoded_frame[ESP32_S3_LINK_MAX_ENCODED];
static uint16_t encoded_length;
static uint8_t discard_until_delimiter;
static uint8_t decoded_frame[ESP32_S3_LINK_MAX_PAYLOAD + ESP32_S3_LINK_HEADER_SIZE + ESP32_S3_LINK_CRC_SIZE];
static uint8_t tx_decoded[ESP32_S3_LINK_MAX_PAYLOAD + ESP32_S3_LINK_HEADER_SIZE + ESP32_S3_LINK_CRC_SIZE];
static uint8_t tx_encoded[ESP32_S3_LINK_MAX_ENCODED];
static uint8_t tx_payload[ESP32_S3_LINK_MAX_PAYLOAD];
static uint8_t link_sequence;
static rt_mutex_t link_tx_mutex;
/* ★ 链路线程句柄(2026-10-30): 自愈重启时要把上一次"建了没跑起来"的残骸收掉 */
static rt_thread_t link_thread;
static esp32_s3_link_message_handler_t link_message_handler;
static esp32_s3_link_event_handler_t link_event_handler;
static esp32_s3_link_ble_data_handler_t link_ble_data_handler;
static esp32_s3_link_cloud_config_handler_t link_cloud_config_handler;
static esp32_s3_link_status_handler_t link_status_handler;

/* ★ 诊断计数(2026-10-29): 这一层以前**一条日志都没有**, 现场只能靠猜.
 *   link_rx_frame_count : 收到并通过校验的帧数(每 5 秒一个 HELLO 往返, 会稳定增长)
 *   link_rx_bad_count   : 校验失败的帧数(>0 说明 UART 上有干扰/波特率不对/线接触不良)
 *   link_last_rx_type   : 最近一帧的类型, 配合 [LINK] summary 打印 */
static volatile uint32_t link_rx_frame_count;
static volatile uint32_t link_rx_bad_count;
static volatile uint8_t link_last_rx_type;

/* ★ 发送侧也留证据(2026-10-29): 现场只看"收到几帧"不够 ——
 *   如果 TX 计数是 0, 说明发送侧根本没跑起来; 如果 TX>0 而 RX=0,
 *   问题就一定在物理层/接收侧. 最后一帧的十六进制直接打出来,
 *   不用示波器就能确认 STM32 到底往线上发了什么. */
static volatile uint32_t link_tx_frame_count;
static uint8_t link_last_tx_frame[32];
static volatile uint16_t link_last_tx_length;

/* ★★ 原始字节级证据(2026-10-30): 帧计数只回答"解析成功/失败",
 *   现场还分不清最关键的一档 —— **线上到底有没有字节**.
 *     link_rx_byte_count : UART7 收到的**原始字节数**(在中断回调里累加)
 *         = 0          -> 线上一个字节都没有 -> 查硬件/波特率/UART7 本身
 *         >0 且 rx 帧数=0 -> 线上有数据但一帧都不合法 -> 查波特率/协议错位
 *     link_tx_ok_count / link_tx_fail_count : HAL_UART_Transmit 的**真实结果**
 *         ★ 以前 link_tx_frame_count 是在发送**之前**就加的, 发送失败也算"发出去了"
 *           -> 那是个**假证据**, 现场照着它判断必然跑偏. */
static volatile uint32_t link_rx_byte_count;
static volatile uint32_t link_rx_event_count;
static volatile uint32_t link_tx_ok_count;
static volatile uint32_t link_tx_fail_count;
static volatile uint32_t link_last_tx_status;
static volatile uint32_t link_uart_error_count;
static volatile uint32_t link_last_uart_error;
/* ★ 启动状态码(2026-10-30): 开机那一次失败的原因最容易错过,
 *   所以状态一直留着, 由 net_work 的 30 秒状态行带出来. */
static volatile uint8_t link_start_state;
static volatile uint8_t link_thread_running;

/* 坏帧统一走这里: 第一条、每 50 条打一次, 免得线上有乱码时刷屏把有用信息冲掉 */
static void link_log_bad(const char *what, uint32_t value1, uint32_t value2)
{
    link_rx_bad_count++;
    if ((link_rx_bad_count <= 3U) || ((link_rx_bad_count % 50U) == 0U)) {
        rt_kprintf("[LINK] RX %s (%u, %u) - bad_total=%u\r\n", what,
                   (unsigned)value1, (unsigned)value2,
                   (unsigned)link_rx_bad_count);
    }
}

static uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xffffU;
    uint16_t index;
    uint8_t bit;

    for (index = 0U; index < length; index++) {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t cobs_encode(const uint8_t *input, uint16_t length, uint8_t *output)
{
    uint16_t read_index = 0U;
    uint16_t write_index = 1U;
    uint16_t code_index = 0U;
    uint8_t code = 1U;

    while (read_index < length) {
        if (input[read_index] == 0U) {
            output[code_index] = code;
            code = 1U;
            code_index = write_index++;
        } else {
            output[write_index++] = input[read_index];
            code++;
            if (code == 0xffU) {
                output[code_index] = code;
                code = 1U;
                code_index = write_index++;
            }
        }
        read_index++;
    }
    output[code_index] = code;
    return write_index;
}

static int cobs_decode(const uint8_t *input, uint16_t length, uint8_t *output,
                       uint16_t output_capacity, uint16_t *output_length)
{
    uint16_t read_index = 0U;
    uint16_t write_index = 0U;

    while (read_index < length) {
        uint8_t code = input[read_index++];
        uint8_t copy_count;
        if (code == 0U || (uint16_t)(code - 1U) > (uint16_t)(length - read_index)) {
            return -1;
        }
        copy_count = (uint8_t)(code - 1U);
        while (copy_count-- > 0U) {
            if (write_index >= output_capacity) {
                return -1;
            }
            output[write_index++] = input[read_index++];
        }
        if (code != 0xffU && read_index < length) {
            if (write_index >= output_capacity) {
                return -1;
            }
            output[write_index++] = 0U;
        }
    }
    *output_length = write_index;
    return 0;
}

static int send_frame_locked(uint8_t type, const uint8_t *payload, uint16_t payload_length)
{
    uint16_t decoded_length;
    uint16_t encoded_length_local;
    uint16_t crc;
    HAL_StatusTypeDef status;

    tx_decoded[0] = ESP32_S3_LINK_PROTOCOL_VERSION;
    tx_decoded[1] = type;
    tx_decoded[2] = link_sequence++;
    tx_decoded[3] = (uint8_t)(payload_length & 0xffU);
    tx_decoded[4] = (uint8_t)(payload_length >> 8);
    if (payload_length > 0U) {
        memcpy(&tx_decoded[ESP32_S3_LINK_HEADER_SIZE], payload, payload_length);
    }
    decoded_length = (uint16_t)(ESP32_S3_LINK_HEADER_SIZE + payload_length);
    crc = crc16_ccitt_false(tx_decoded, decoded_length);
    tx_decoded[decoded_length++] = (uint8_t)(crc & 0xffU);
    tx_decoded[decoded_length++] = (uint8_t)(crc >> 8);
    encoded_length_local = cobs_encode(tx_decoded, decoded_length, tx_encoded);
    tx_encoded[encoded_length_local++] = 0U;
    /* ★ 发送**尝试**次数; 成功与否由下面 HAL 的返回值决定 */
    link_tx_frame_count++;
    status = HAL_UART_Transmit(&huart7, tx_encoded, encoded_length_local, 2000U);
    link_last_tx_status = (uint32_t)status;
    if (status == HAL_OK) {
        link_tx_ok_count++;
        /* ★ 只在**真的发出去**之后才留证据: 之前是发送前就存,
         *   结果是"发失败"也留着一份看起来很像发出去了的十六进制. */
        if (encoded_length_local <= sizeof(link_last_tx_frame)) {
            memcpy(link_last_tx_frame, tx_encoded, encoded_length_local);
            link_last_tx_length = (uint16_t)encoded_length_local;
        } else {
            link_last_tx_length = 0U;
        }
    } else {
        link_tx_fail_count++;
        /* ★ 发送失败必须出声: 以前失败只体现在返回值上, 而调用方
         *   (esp32_s3_link_request_status 等) 把返回值丢了 -> 完全静默. */
        if (link_tx_fail_count <= 3U) {
            rt_kprintf("[LINK] UART7 transmit FAILED: status=%u len=%u (fail_total=%u)\r\n",
                       (unsigned)status, (unsigned)encoded_length_local,
                       (unsigned)link_tx_fail_count);
        }
    }
    return (status == HAL_OK) ? RT_EOK : -RT_ERROR;
}

static int send_frame(uint8_t type, const uint8_t *payload, uint16_t payload_length)
{
    int result;

    if (payload_length > ESP32_S3_LINK_MAX_PAYLOAD ||
        (payload_length > 0U && payload == RT_NULL) || link_tx_mutex == RT_NULL) {
        return -RT_ERROR;
    }
    if (rt_mutex_take(link_tx_mutex, RT_WAITING_FOREVER) != RT_EOK) {
        return -RT_ERROR;
    }
    result = send_frame_locked(type, payload, payload_length);
    rt_mutex_release(link_tx_mutex);
    return result;
}

static void process_decoded_frame(const uint8_t *frame, uint16_t length)
{
    uint16_t payload_length;
    uint32_t expected_length;
    uint16_t received_crc;
    uint16_t topic_length;
    uint8_t type;
    const uint8_t *payload;

    if (length < ESP32_S3_LINK_HEADER_SIZE + ESP32_S3_LINK_CRC_SIZE ||
        frame[0] != ESP32_S3_LINK_PROTOCOL_VERSION) {
        /* ★ 以前这里是静默 return: 版本对不上/帧太短时现场完全看不到 */
        link_log_bad("bad frame (len/version mismatch)",
                     (uint32_t)length, (uint32_t)frame[0]);
        return;
    }
    payload_length = (uint16_t)frame[3] | ((uint16_t)frame[4] << 8);
    expected_length = (uint32_t)ESP32_S3_LINK_HEADER_SIZE + payload_length + ESP32_S3_LINK_CRC_SIZE;
    if (payload_length > ESP32_S3_LINK_MAX_PAYLOAD || length != expected_length) {
        link_log_bad("bad frame (length mismatch)",
                     (unsigned)length, (unsigned)expected_length);
        return;
    }
    received_crc = (uint16_t)frame[length - 2U] | ((uint16_t)frame[length - 1U] << 8);
    if (crc16_ccitt_false(frame, (uint16_t)(length - ESP32_S3_LINK_CRC_SIZE)) != received_crc) {
        link_log_bad("CRC mismatch (check the UART wiring/baud)",
                     (unsigned)frame[1], (unsigned)length);
        return;
    }
    type = frame[1];
    payload = &frame[ESP32_S3_LINK_HEADER_SIZE];
    link_rx_frame_count++;
    link_last_rx_type = type;
    if (type == ESP32_S3_LINK_MQTT_EVENT && payload_length == 1U &&
        payload[0] <= ESP32_S3_LINK_MQTT_ERROR && link_event_handler != RT_NULL) {
        /* ★ 关键事件一定要有日志: MQTT 连接/断开/错误全靠这一帧传给 STM32,
         *   以前它静默通过, 现场根本看不到"云到底连没连上". */
        /*rt_kprintf("[LINK] RX MQTT event=%u (0=disconnected 1=connected 2=error)\r\n",
                   payload[0]);*/
        link_event_handler(payload[0]);
    } else if (type == ESP32_S3_LINK_MQTT_MESSAGE && payload_length >= 4U && link_message_handler != RT_NULL) {
        topic_length = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);
        if (topic_length > 0U && (uint32_t)topic_length + 4U <= payload_length &&
            topic_length < 256U && payload[2] <= 2U && payload[3] <= 1U &&
            memchr(&payload[4], 0, topic_length) == RT_NULL) {
            char topic[256];
            memcpy(topic, &payload[4], topic_length);
            topic[topic_length] = '\0';
            link_message_handler(topic, &payload[4U + topic_length],
                                 (uint16_t)(payload_length - topic_length - 4U));
        }
    } else if (type == ESP32_S3_LINK_PING && payload_length == 0U) {
        (void)send_frame(ESP32_S3_LINK_PONG, RT_NULL, 0U);
    } else if (type == ESP32_S3_LINK_BLE_DATA && payload_length > 0U &&
               link_ble_data_handler != RT_NULL) {
        link_ble_data_handler(payload, payload_length);
    } else if (type == ESP32_S3_LINK_CLOUD_CONFIG && payload_length > 0U &&
               link_cloud_config_handler != RT_NULL) {
        link_cloud_config_handler(payload, payload_length);
    } else if ((type == ESP32_S3_LINK_BLE_STATUS || type == ESP32_S3_LINK_WIFI_STATUS) &&
               payload_length == 1U && link_status_handler != RT_NULL) {
        link_status_handler((uint8_t)((type == ESP32_S3_LINK_BLE_STATUS) ? 0U : 1U),
                            payload[0]);
    }
}

static void process_encoded_byte(uint8_t value)
{
    uint16_t decoded_length;

    if (discard_until_delimiter != 0U) {
        if (value == 0U) {
            discard_until_delimiter = 0U;
        }
        return;
    }
    if (value != 0U) {
        if (encoded_length < sizeof(encoded_frame)) {
            encoded_frame[encoded_length++] = value;
        } else {
            encoded_length = 0U;
            discard_until_delimiter = 1U;
        }
        return;
    }
    if (encoded_length > 0U) {
        if (cobs_decode(encoded_frame, encoded_length, decoded_frame,
                        sizeof(decoded_frame), &decoded_length) == 0) {
            process_decoded_frame(decoded_frame, decoded_length);
        } else {
            /* ★ 以前这里是**完全静默**的: 线上是乱码(波特率不对/干扰/接触不良)
             *   时, 现场日志一条异常都看不到, 只能靠猜. */
            link_log_bad("COBS decode failed (check baud/wiring)",
                         (uint32_t)encoded_length, 0U);
        }
    }
    encoded_length = 0U;
}

static void enqueue_uart_rx_bytes(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    if (link_uart_rx_overflow != 0U) {
        return;
    }
    for (index = 0U; index < length; index++) {
        uint16_t next_head = (uint16_t)((link_uart_rx_head + 1U) &
                                        (ESP32_S3_LINK_RX_RING_SIZE - 1U));
        if (next_head == link_uart_rx_tail) {
            /* Drop a partial frame rather than use an RT-Thread IPC API in an ISR. */
            link_uart_rx_overflow = 1U;
            return;
        }
        link_uart_rx_ring[link_uart_rx_head] = data[index];
        link_uart_rx_head = next_head;
    }
}

static void esp32_s3_link_thread(void *parameter)
{
    rt_tick_t last_summary = rt_tick_get();
    uint32_t last_uart_error_count = 0U;
    (void)parameter;

    /* ★ "线程真的在跑"由**线程自己**置位, 不能由创建者置位:
     *   创建成功 != 线程真的跑起来了(board 级建线程时调度器还没起来).
     *   link=1 必须代表"这个线程此刻确实在执行", 否则判据会说谎. */
    link_thread_running = 1U;

    while (1) {
        while (1) {
            uint8_t value;
            rt_base_t level = rt_hw_interrupt_disable();
            if (link_uart_rx_overflow != 0U) {
                /* The ISR may have dropped any number of bytes, including delimiters. */
                link_uart_rx_tail = link_uart_rx_head;
                encoded_length = 0U;
                discard_until_delimiter = 1U;
                link_uart_rx_overflow = 0U;
            }
            if (link_uart_rx_tail == link_uart_rx_head) {
                rt_hw_interrupt_enable(level);
                break;
            }
            value = link_uart_rx_ring[link_uart_rx_tail];
            link_uart_rx_tail = (uint16_t)((link_uart_rx_tail + 1U) &
                                            (ESP32_S3_LINK_RX_RING_SIZE - 1U));
            rt_hw_interrupt_enable(level);
            process_encoded_byte(value);
        }
        rt_thread_mdelay(2U);

        /* ★ 30 秒一次的链路心跳(2026-10-29):
         *   rx 稳定增长 = UART7 与 ESP32-S3 之间的链路是通的;
         *   bad > 0      = 线上有干扰/波特率不对/接触不良(硬件问题的判据). */
        if ((rt_tick_t)(rt_tick_get() - last_summary) >= 30U * RT_TICK_PER_SECOND) {
            uint16_t index;
            uint16_t length = link_last_tx_length;
            uint32_t error_count = link_uart_error_count;

            last_summary = rt_tick_get();
            /* ★ 判读表(只看下面两行就能定位到断在哪一环):
             *   rx_bytes=0          -> 线上一个字节都没有: 查硬件/波特率/UART7 本身
             *   rx_bytes>0 且 rx=0  -> 线上有数据但一帧都不合法: 查波特率/协议错位
             *   rx>0                -> 链路是通的, 往上看 last_rx 和 MQTT event
             *   tx_ok=0             -> STM32 根本没发出去(见 transmit FAILED 那行)
             *   uart_err>0          -> UART7 报过错(帧错误/溢出/噪声) */
            rt_kprintf("[LINK] summary: rx_bytes=%u rx=%u bad=%u tx_ok=%u tx_fail=%u uart_err=%u",
                       (unsigned)link_rx_byte_count, (unsigned)link_rx_frame_count,
                       (unsigned)link_rx_bad_count, (unsigned)link_tx_ok_count,
                       (unsigned)link_tx_fail_count, (unsigned)error_count);
            rt_kprintf("\r\n");
            rt_kprintf("[LINK] detail: rx_events=%u tx_try=%u last_rx=0x%02X last_tx_len=%u",
                       (unsigned)link_rx_event_count, (unsigned)link_tx_frame_count,
                       (unsigned)link_last_rx_type, (unsigned)length);
            if ((length > 0U) && (length <= sizeof(link_last_tx_frame))) {
                rt_kprintf(" tx_bytes=");
                for (index = 0U; index < length; index++) {
                    rt_kprintf("%02X ", link_last_tx_frame[index]);
                }
            }
            rt_kprintf("\r\n");
            /* UART7 错误码: 第一次出现时单独打一行, 免得被上面的计数淹没 */
            if (error_count != last_uart_error_count) {
                rt_kprintf("[LINK] UART7 error: code=0x%08X (count=%u)\r\n",
                           (unsigned)link_last_uart_error, (unsigned)error_count);
                last_uart_error_count = error_count;
            }
        }
    }
}

void esp32_s3_link_start(void)
{
    rt_thread_t thread;

    /* ★ 幂等(2026-10-30): 已经在跑就直接返回.
     *   net_work 的 30 秒自愈会周期性地再调一次这里, 不能重复建互斥量/线程. */
    if (link_thread_running != 0U) {
        return;
    }
    /* 上一次留下了一个"建好了但线程没跑起来"的残骸 -> 先收掉再重建,
     *   否则每次自愈都会漏一个线程对象和一份互斥量. */
    if (link_thread != RT_NULL) {
        (void)rt_thread_delete(link_thread);
        link_thread = RT_NULL;
    }
    if (link_tx_mutex != RT_NULL) {
        rt_mutex_delete(link_tx_mutex);
        link_tx_mutex = RT_NULL;
    }
    link_start_state = ESP32_S3_LINK_START_BUSY;
    link_thread_running = 0U;
    link_tx_mutex = rt_mutex_create("esp_tx", RT_IPC_FLAG_FIFO);
    if (link_tx_mutex == RT_NULL) {
        /* ★ 这一条曾经是**整个故障的根**(2026-10-30):
         *   RT-Thread 模板里 rt_system_heap_init() 排在 rt_components_board_init() 之后,
         *   board 级驱动在这里跑的时候堆还没初始化 -> mem.c 的 rt_malloc() 恒返回 NULL
         *   -> 互斥量申请失败 -> 链路驱动开机即死 -> link_tx_mutex 永远是 NULL
         *   -> HELLO 心跳一次都发不出去 -> connect_status 永远是 0 -> 阿里云零上报.
         *   现在 BSP 已改成"先堆后 board", 这里失败还会打日志 + 记状态码,
         *   并且 net_work 会周期性重试, 不会再静默死掉. */
        link_start_state = ESP32_S3_LINK_START_FAIL_MUTEX;
        rt_kprintf("[LINK] TX mutex allocation failed (heap not ready?)\r\n");
        return;
    }
    rt_kprintf("[LINK] start: arming UART7 RX (115200, idle-toidle)\r\n");
    link_uart_rx_head = 0U;
    link_uart_rx_tail = 0U;
    link_uart_rx_overflow = 0U;
    link_rx_frame_count = 0U;
    link_rx_bad_count = 0U;
    link_last_rx_type = 0U;
    link_tx_frame_count = 0U;
    link_last_tx_length = 0U;
    link_rx_byte_count = 0U;
    link_rx_event_count = 0U;
    link_tx_ok_count = 0U;
    link_tx_fail_count = 0U;
    link_last_tx_status = 0U;
    link_uart_error_count = 0U;
    link_last_uart_error = 0U;
    encoded_length = 0U;
    discard_until_delimiter = 0U;
    /* ★ 不再复位 ESP32: PC8(ESP32_EN) 已改成**输入态**, MCU 彻底不驱动这个脚.
     *   原因: MCU 与 ESP_EN 之间没有串联电阻, 只要 MCU 还能输出, 任何一次写低都会
     *   把 EN 硬短接到两个 10K 上拉 -> ESP32 永远停在复位(2026-10-26 实机故障).
     *   握手不依赖复位: STM32 每 5 秒发一次 HELLO(net_work.c 的心跳), 网关每次都回. */
    if (HAL_UARTEx_ReceiveToIdle_IT(&huart7, link_uart_rx_buffer,
                                    sizeof(link_uart_rx_buffer)) != HAL_OK) {
        rt_mutex_delete(link_tx_mutex);
        link_tx_mutex = RT_NULL;
        link_start_state = ESP32_S3_LINK_START_FAIL_RX;
        rt_kprintf("[LINK] UART7 receive start FAILED\r\n");
        return;
    }
    thread = rt_thread_create("esp_link", esp32_s3_link_thread, RT_NULL,
                              ESP32_S3_LINK_THREAD_STACK, 16U, 10U);
    if (thread == RT_NULL) {
        (void)HAL_UART_AbortReceive(&huart7);
        rt_mutex_delete(link_tx_mutex);
        link_tx_mutex = RT_NULL;
        link_start_state = ESP32_S3_LINK_START_FAIL_THREAD;
        rt_kprintf("[LINK] link thread creation FAILED\r\n");
        return;
    }
    rt_thread_startup(thread);
    link_thread = thread;
    link_start_state = ESP32_S3_LINK_START_READY;
    rt_kprintf("[LINK] link thread started (waiting frames from ESP32-S3)\r\n");
    /* 不复位 ESP32, 也不碰 PC8(它是输入态). 握手靠 5 秒一次的 HELLO 心跳. */
}

uint8_t esp32_s3_link_is_ready(void)
{
    /* ★ 判据必须是"线程真的在跑"(link_thread_running), 不能只看 start_state:
     *   创建者说 READY 不代表线程起来了 —— 2026-10-30 实机就是 st=5 而 link=0
     *   (线程被挂进了还没初始化的就绪链表, 之后再也没被调度).
     *   只有这个判据才能让 net_work 的 30 秒自愈真的把死掉的链路拉起来. */
    return (link_thread_running != 0U) ? 1U : 0U;
}

void esp32_s3_link_get_stats(esp32_s3_link_stats_t *stats)
{
    if (stats == RT_NULL) {
        return;
    }
    stats->start_state = link_start_state;
    stats->running = link_thread_running;
    stats->rx_bytes = link_rx_byte_count;
    stats->rx_frames = link_rx_frame_count;
    stats->rx_bad = link_rx_bad_count;
    stats->tx_ok = link_tx_ok_count;
    stats->tx_fail = link_tx_fail_count;
    stats->uart_err = link_uart_error_count;
}

void esp32_s3_link_uart_rx_event(uint16_t size)
{
    /* ★ 这里跑在 UART7 中断上下文: 只能记数, **绝对不能打印** ——
     *   控制台走 ITM_SendChar, 它会自旋等调试器把字符取走;
     *   在中断里打印 = 调试器一掉线就整机卡死(2026-10-30 修正:
     *   之前 HAL_UART_ErrorCallback 里就是这么干的). */
    link_rx_event_count++;
    link_rx_byte_count += size;
    if (size > sizeof(link_uart_rx_buffer)) {
        size = sizeof(link_uart_rx_buffer);
    }
    if (size > 0U && link_tx_mutex != RT_NULL) {
        enqueue_uart_rx_bytes(link_uart_rx_buffer, size);
    }
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart7, link_uart_rx_buffer, sizeof(link_uart_rx_buffer));
}

void esp32_s3_link_uart_error(void)
{
    /* 同样在中断上下文: 只记数, 由链路线程打印 */
    link_uart_error_count++;
    link_last_uart_error = huart7.ErrorCode;
    link_uart_rx_overflow = 1U;
    (void)HAL_UART_AbortReceive(&huart7);
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart7, link_uart_rx_buffer, sizeof(link_uart_rx_buffer));
}

void esp32_s3_link_set_message_handler(esp32_s3_link_message_handler_t handler)
{
    link_message_handler = handler;
}

void esp32_s3_link_set_event_handler(esp32_s3_link_event_handler_t handler)
{
    link_event_handler = handler;
}

void esp32_s3_link_set_ble_data_handler(esp32_s3_link_ble_data_handler_t handler)
{
    link_ble_data_handler = handler;
}

void esp32_s3_link_set_cloud_config_handler(esp32_s3_link_cloud_config_handler_t handler)
{
    link_cloud_config_handler = handler;
}

void esp32_s3_link_set_status_handler(esp32_s3_link_status_handler_t handler)
{
    link_status_handler = handler;
}

int esp32_s3_link_send_ble_response(const uint8_t *data, uint16_t length)
{
    if (data == RT_NULL || length == 0U) {
        return -RT_ERROR;
    }
    return send_frame(ESP32_S3_LINK_BLE_RESPONSE, data, length);
}

int esp32_s3_link_publish(const char *topic, const uint8_t *data, uint16_t data_length, uint8_t qos)
{
    size_t topic_length;
    uint32_t payload_length;
    int result;

    if (topic == RT_NULL || (data == RT_NULL && data_length > 0U) ||
        link_tx_mutex == RT_NULL || qos > 2U) {
        return -RT_ERROR;
    }
    topic_length = strlen(topic);
    if (topic_length == 0U || topic_length > 255U) {
        return -RT_EFULL;
    }
    payload_length = 4U + (uint32_t)topic_length + data_length;
    if (payload_length > sizeof(tx_payload)) {
        return -RT_EFULL;
    }
    if (rt_mutex_take(link_tx_mutex, RT_WAITING_FOREVER) != RT_EOK) {
        return -RT_ERROR;
    }
    tx_payload[0] = (uint8_t)(topic_length & 0xffU);
    tx_payload[1] = (uint8_t)(topic_length >> 8);
    tx_payload[2] = qos;
    tx_payload[3] = 0U;
    memcpy(&tx_payload[4], topic, topic_length);
    if (data_length > 0U) {
        memcpy(&tx_payload[4U + topic_length], data, data_length);
    }
    result = send_frame_locked(ESP32_S3_LINK_MQTT_PUBLISH, tx_payload, (uint16_t)payload_length);
    rt_mutex_release(link_tx_mutex);
    return result;
}

/* ★ 云端上报(2026-10-30): STM32 只给"内容", **topic 和信封由网关拼**.
 *   载荷 = [kind:1][payload:N]. 走同一条 tx_payload + 互斥量, 不会和别的
 *   发送动作交叉. */
int esp32_s3_link_report(uint8_t kind, const char *payload, uint16_t length)
{
    uint32_t frame_length;
    int result;

    if ((payload == RT_NULL && length > 0U) || link_tx_mutex == RT_NULL) {
        return -RT_ERROR;
    }
    frame_length = 1U + (uint32_t)length;
    if (frame_length > sizeof(tx_payload)) {
        return -RT_EFULL;
    }
    if (rt_mutex_take(link_tx_mutex, RT_WAITING_FOREVER) != RT_EOK) {
        return -RT_ERROR;
    }
    tx_payload[0] = kind;
    if (length > 0U) {
        memcpy(&tx_payload[1], payload, length);
    }
    result = send_frame_locked(ESP32_S3_LINK_MQTT_REPORT, tx_payload, (uint16_t)frame_length);
    rt_mutex_release(link_tx_mutex);
    return result;
}

int esp32_s3_link_subscribe(const char *topic, uint8_t qos)
{
    size_t topic_length;
    uint8_t payload[258];
    int result;

    if (topic == RT_NULL || qos > 2U) {
        return -RT_ERROR;
    }
    topic_length = strlen(topic);
    if (topic_length == 0U || topic_length > 255U) {
        return -RT_EFULL;
    }
    payload[0] = (uint8_t)(topic_length & 0xffU);
    payload[1] = (uint8_t)(topic_length >> 8);
    payload[2] = qos;
    memcpy(&payload[3], topic, topic_length);
    result = send_frame(ESP32_S3_LINK_MQTT_SUBSCRIBE, payload, (uint16_t)(topic_length + 3U));
    /* ★ 订阅帧必须出声(2026-10-30): 这是"云端下发能不能到"的关键一步,
     *   以前成功失败都不打日志, 现场只能看到"没收到下发"却不知道订阅建没建起来.
     *   把 topic 一起打出来, 一眼就能看出是不是 product key / device name 为空
     *   拼出了畸形 topic(那种情况订阅会"成功"但永远收不到消息). */
    rt_kprintf("[LINK] TX subscribe: %s (rc=%d)\r\n", topic, result);
    return result;
}

int esp32_s3_link_unsubscribe(const char *topic)
{
    size_t topic_length;
    uint8_t payload[257];
    int result;

    if (topic == RT_NULL) {
        return -RT_ERROR;
    }
    topic_length = strlen(topic);
    if (topic_length == 0U || topic_length > 255U) {
        return -RT_EFULL;
    }
    payload[0] = (uint8_t)(topic_length & 0xffU);
    payload[1] = (uint8_t)(topic_length >> 8);
    memcpy(&payload[2], topic, topic_length);
    result = send_frame(ESP32_S3_LINK_MQTT_UNSUBSCRIBE, payload, (uint16_t)(topic_length + 2U));
    rt_kprintf("[LINK] TX unsubscribe: %s (rc=%d)\r\n", topic, result);
    return result;
}

int esp32_s3_link_request_reconnect(void)
{
    return send_frame(ESP32_S3_LINK_NETWORK_RECONNECT, RT_NULL, 0U);
}

int esp32_s3_link_request_status(void)
{
    const uint8_t version = ESP32_S3_LINK_PROTOCOL_VERSION;
    return send_frame(ESP32_S3_LINK_HELLO, &version, 1U);
}
