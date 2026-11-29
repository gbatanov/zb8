#include "coordinator.h"

uint8_t tx_seq_counter = 0;
QueueHandle_t q_to_pc;
SemaphoreHandle_t tx_mutex;
SemaphoreHandle_t ack_sem;
volatile uint8_t waiting_ack_seq = 0;

extern const char *TAG;

void send_permit_join_state(uint8_t duration){
   const uint8_t permit_state[] = {duration};
    bridge_enqueue_to_pc(ZDO_PERMIT_JOIN_IND, permit_state, sizeof(permit_state));

}

void znp_send_state_change_ind(void)
{
    // Отправляем хосту AREQ: ZDO_STATE_CHANGE_IND (0x09 = DEV_ZB_COORD)
    const uint8_t zdo_state_coord[] = {0x09};
    bridge_enqueue_to_pc(ZDO_STATE_CHANGE_IND, zdo_state_coord, sizeof(zdo_state_coord));
}

// Отправка SYS_RESET_IND (0x4180) при запуске координатора
void znp_send_sys_reset_ind(void)
{
    uint8_t payload[6] = {
        0x00, // Reason: Power-up  TODO: добавить REBOOT
        0x02, // TransportRev: 2 , дожно быть всегда 2 для совместимости с координаторами TI
        0x08, // ProductID: 8
        0x08, // MajorRel: 8
        0x01, // MinorRel: 1
        0x06  // MaintRel: 6
    };
    bridge_enqueue_to_pc(0x4180, payload, sizeof(payload));
}

void bridge_enqueue_to_pc(uint16_t cmd, const uint8_t *payload, uint16_t len)
{
    if (len > PROTO_MAX_PAYLOAD)
    {
        ESP_LOGW(TAG, "Payload too large for PC: %u", len);
        return;
    }
    bridge_msg_t msg = {
        .cmd = cmd,
        .len = (uint8_t)len,
    };
    if (len > 0 && payload != NULL)
    {
        memcpy(msg.payload, payload, len);
    }
    if (xQueueSend(q_to_pc, &msg, pdMS_TO_TICKS(10)) != pdTRUE)
    {
        ESP_LOGE(TAG, "TX queue to PC full! Dropping CMD=0x%04X", cmd);
    }
}

// Низкоуровневая сборка и отправка кадра 0xFE в UART
// SOF Length Cmd0 Cmd1 Payload FCS
static void znp_write_uart(uint16_t cmd_id, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[260];
    uint8_t *p = frame;

    uint8_t cmd_hi = (uint8_t)((cmd_id >> 8) & 0xFF);
    uint8_t cmd_lo = (uint8_t)(cmd_id & 0xFF);

    *p++ = ZNP_SOF;
    *p++ = len;
    *p++ = cmd_hi;
    *p++ = cmd_lo;

    uint8_t fcs = len ^ cmd_hi ^ cmd_lo;
    for (uint8_t i = 0; i < len; i++)
    {
        uint8_t b = *(payload + i);
        *p++ = b;
        fcs ^= b;
    }
    *p++ = fcs;

    xSemaphoreTake(tx_mutex, portMAX_DELAY);
    uart_write_bytes(PROTO_UART_NUM, (const char *)frame, (size_t)(p - frame));
    xSemaphoreGive(tx_mutex);
}

// Задача TX: забирает из очереди и отправляет в ПК без ретраев и ACK
void proto_tx_task(void *arg)
{
    ESP_LOGI(TAG, "proto_tx_task (ZNP) start");

    bridge_msg_t msg;
    while (1)
    {
        if (xQueueReceive(q_to_pc, &msg, portMAX_DELAY) == pdTRUE)
        {
            znp_write_uart(msg.cmd, msg.payload, msg.len);
            // Небольшая пауза 2-5 мс, чтобы USB-UART драйвер macOS не склеивал пакеты
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}