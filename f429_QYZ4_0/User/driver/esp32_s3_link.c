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
static esp32_s3_link_message_handler_t link_message_handler;
static esp32_s3_link_event_handler_t link_event_handler;
static esp32_s3_link_ble_data_handler_t link_ble_data_handler;
static esp32_s3_link_cloud_config_handler_t link_cloud_config_handler;
static esp32_s3_link_status_handler_t link_status_handler;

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
    status = HAL_UART_Transmit(&huart7, tx_encoded, encoded_length_local, 2000U);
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
        return;
    }
    payload_length = (uint16_t)frame[3] | ((uint16_t)frame[4] << 8);
    expected_length = (uint32_t)ESP32_S3_LINK_HEADER_SIZE + payload_length + ESP32_S3_LINK_CRC_SIZE;
    if (payload_length > ESP32_S3_LINK_MAX_PAYLOAD || length != expected_length) {
        return;
    }
    received_crc = (uint16_t)frame[length - 2U] | ((uint16_t)frame[length - 1U] << 8);
    if (crc16_ccitt_false(frame, (uint16_t)(length - ESP32_S3_LINK_CRC_SIZE)) != received_crc) {
        return;
    }
    type = frame[1];
    payload = &frame[ESP32_S3_LINK_HEADER_SIZE];
    if (type == ESP32_S3_LINK_MQTT_EVENT && payload_length == 1U &&
        payload[0] <= ESP32_S3_LINK_MQTT_ERROR && link_event_handler != RT_NULL) {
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
    if (encoded_length > 0U && cobs_decode(encoded_frame, encoded_length, decoded_frame,
                                            sizeof(decoded_frame), &decoded_length) == 0) {
        process_decoded_frame(decoded_frame, decoded_length);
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
    (void)parameter;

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
    }
}

void esp32_s3_link_start(void)
{
    rt_thread_t thread;

    if (link_tx_mutex != RT_NULL) {
        return;
    }
    link_tx_mutex = rt_mutex_create("esp_tx", RT_IPC_FLAG_FIFO);
    if (link_tx_mutex == RT_NULL) {
        rt_kprintf("ESP32 link TX mutex allocation failed\r\n");
        return;
    }
    link_uart_rx_head = 0U;
    link_uart_rx_tail = 0U;
    link_uart_rx_overflow = 0U;
    encoded_length = 0U;
    discard_until_delimiter = 0U;
    /* 拉低 = 复位 ESP32(让它重新跑一遍并重发 HELLO, 强制握手建立).
     * ★ 下面每一条 return 都必须先把 EN 拉回高: 留在低就是把它锁在复位态. */
    HAL_GPIO_WritePin(ESP32_EN_GPIO_Port, ESP32_EN_Pin, GPIO_PIN_RESET);
    if (HAL_UARTEx_ReceiveToIdle_IT(&huart7, link_uart_rx_buffer,
                                    sizeof(link_uart_rx_buffer)) != HAL_OK) {
        rt_mutex_delete(link_tx_mutex);
        link_tx_mutex = RT_NULL;
        /* ★ 失败也要释放复位: 拉低之后直接 return 会把 ESP32 永久锁在复位态 */
        HAL_GPIO_WritePin(ESP32_EN_GPIO_Port, ESP32_EN_Pin, GPIO_PIN_SET);
        rt_kprintf("ESP32 link UART receive start failed\r\n");
        return;
    }
    thread = rt_thread_create("esp_link", esp32_s3_link_thread, RT_NULL,
                              ESP32_S3_LINK_THREAD_STACK, 16U, 10U);
    if (thread == RT_NULL) {
        (void)HAL_UART_AbortReceive(&huart7);
        rt_mutex_delete(link_tx_mutex);
        link_tx_mutex = RT_NULL;
        /* ★ 同上: 失败也要把 EN 拉回高 */
        HAL_GPIO_WritePin(ESP32_EN_GPIO_Port, ESP32_EN_Pin, GPIO_PIN_SET);
        rt_kprintf("ESP32 link thread creation failed\r\n");
        return;
    }
    rt_thread_startup(thread);
    /* 释放复位: ESP32 重新启动, 会重发 HELLO -> 握手必然建立.
     * (UART 接收此时已就绪, 不会漏掉) */
    HAL_GPIO_WritePin(ESP32_EN_GPIO_Port, ESP32_EN_Pin, GPIO_PIN_SET);
}

void esp32_s3_link_uart_rx_event(uint16_t size)
{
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

int esp32_s3_link_subscribe(const char *topic, uint8_t qos)
{
    size_t topic_length;
    uint8_t payload[258];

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
    return send_frame(ESP32_S3_LINK_MQTT_SUBSCRIBE, payload, (uint16_t)(topic_length + 3U));
}

int esp32_s3_link_unsubscribe(const char *topic)
{
    size_t topic_length;
    uint8_t payload[257];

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
    return send_frame(ESP32_S3_LINK_MQTT_UNSUBSCRIBE, payload, (uint16_t)(topic_length + 2U));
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
