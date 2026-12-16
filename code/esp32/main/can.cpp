#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "can.h"

static twai_node_handle_t can;
static QueueHandle_t rxq;
static SemaphoreHandle_t tx_ready;

static bool receive(twai_node_handle_t handle, const twai_rx_done_event_data_t *e, void *ctx)
{
    Frame f;
    f.stamp = (unsigned)esp_timer_get_time();
    twai_frame_t t = {.buffer = f.data, .buffer_len = 8};
    BaseType_t wake = pdFALSE;
    if (twai_node_receive_from_isr(handle, &t) == ESP_OK && !t.header.rtr) {
        f.id = t.header.id;
        f.len = t.header.dlc;
        if ((t.header.ide && f.id >= CAN_EXT(INFO,0)) ||
            (!t.header.ide && f.id >= FEEDBACK_BASE && f.id < FEEDBACK_BASE + SLOT_COUNT))
            xQueueSendFromISR(rxq, &f, &wake);
    }
    return wake == pdTRUE;
}

static bool sent(twai_node_handle_t node, const twai_tx_done_event_data_t *e, void *ctx)
{
    BaseType_t wake = pdFALSE;
    xSemaphoreGiveFromISR(tx_ready,&wake);
    return wake == pdTRUE;
}

bool can_send(unsigned id, const void *bytes, int n)
{
    static twai_frame_t tx;
    static uint8_t data[8];
    if (!xSemaphoreTake(tx_ready,4)) {
        twai_node_status_t state;
        twai_node_record_t stats;
        twai_node_get_info(can,&state,&stats);
        ESP_LOGW("can","TX timeout state=%d tx=%d rx=%d errors=%lu",state.state,
                 state.tx_error_count,state.rx_error_count,stats.bus_err_num);
        return false;
    }
    if (n) memcpy(data, bytes, n);
    tx = twai_frame_t{.header = {.id=id, .dlc=uint8_t(n), .ide=id > 0x7ff},
                        .buffer=data, .buffer_len=size_t(n)};
    if (twai_node_transmit(can,&tx,0) == ESP_OK) return true;
    xSemaphoreGive(tx_ready);
    return false;
}

bool can_request(unsigned id, unsigned cmd, const void *data, int n,
                 unsigned response, Frame *f)
{
    for (int tries = 0; tries < 4; ++tries) {
        if (!can_send(CAN_EXT(cmd,id), data, n)) continue;
        int64_t end = esp_timer_get_time() + (cmd == BEGIN_UPDATE ? 1800000 : 40000);
        int64_t left;
        while ((left = end - esp_timer_get_time()) > 0 &&
               can_receive(f, left)) {
            if (f->id != CAN_EXT(response,id)) continue;
            if (response == ACK && (f->len != 4 || f->data[0] != cmd)) continue;
            if (response == PARAM_REPLY && (f->len!=8 ||
                (f->data[0]&~PARAM_FAIL)!=((const ParamFrame *)data)->op ||
                memcmp(f->data+1,(const uint8_t *)data+1,3))) continue;
            return f->len == ((response == ACK || response == UID_HI) ? 4 : 8);
        }
    }
    return false;
}

bool can_identity(unsigned id, UID *uid)
{
    Frame f;
    for (uint8_t i = 0; i < 2; i++) {
        if (!can_request(id, GET_UID, &i, 1, i ? UID_HI : UID_LO, &f)) return false;
        memcpy(&uid->word[2*i], f.data, f.len);
    }
    return uid_address(*uid) == id;
}

bool can_describe(unsigned id, unsigned op, unsigned slot, DeviceInfo *out)
{
    Frame f;
    uint8_t arg = slot;
    if (!can_request(id, op, &arg, 1, INFO, &f)) return false;
    memcpy(out, f.data, sizeof(*out));
    return true;
}

void can_flush(void)
{
    xQueueReset(rxq);
}

bool can_receive(Frame *frame, int64_t timeout_us)
{
    return xQueueReceive(rxq, frame, (timeout_us + 999) / 1000);
}

void can_init(void)
{
    rxq = xQueueCreate(40, sizeof(Frame));
    tx_ready = xSemaphoreCreateBinary();
    xSemaphoreGive(tx_ready);
    twai_onchip_node_config_t cfg = {
        .io_cfg={.tx=GPIO_NUM_33,.rx=GPIO_NUM_32,.quanta_clk_out=GPIO_NUM_NC,.bus_off_indicator=GPIO_NUM_NC},
        .bit_timing={.bitrate=1000000,.sp_permill=800},
        .fail_retry_cnt=-1,.tx_queue_depth=4,.flags={.no_receive_rtr=1}
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg,&can));
    twai_event_callbacks_t cb = {.on_tx_done=sent,.on_rx_done=receive};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(can,&cb,NULL));
    ESP_ERROR_CHECK(twai_node_enable(can));
}
