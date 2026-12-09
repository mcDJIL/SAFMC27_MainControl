#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "hal/rmt_types.h"

#include "easy_gpio.h"
#include "lora.h"
#include "oled.h"

#if CONFIG_FREERTOS_HZ < 1000
#error "Atur CONFIG_FREERTOS_HZ=1000 melalui menuconfig"
#endif

static const char *TAG = "MAINCTRL";

/* Trial stabilisasi ring 1->2->5->1 (SF7, BW 250K, Explicit Header, 50 mW).
 * Semua node memakai format 3 byte yang sama. */
#define RING_DIAG_ONLY        0
#define RING_GUARD_MS         4U
#define RING_TX_TIMEOUT_MS   35U
#define RING_RESTART_GUARD_MS 10U

typedef struct {
    uint32_t rx, accepted, last_ms, max_gap_ms;
    int16_t rssi;
    float snr;
} ring_diag_peer_t;
static portMUX_TYPE s_diag_mux = portMUX_INITIALIZER_UNLOCKED;
static ring_diag_peer_t s_diag_peer[6];
static uint32_t s_diag_crc, s_diag_len, s_diag_other;
static uint32_t s_diag_tx_ok, s_diag_tx_fail, s_diag_tx_last_us, s_diag_tx_max_us;

static bool diag_rx(const lora_packet_t *p)
{
    bool ok = false;
    portENTER_CRITICAL(&s_diag_mux);
    if (!p->crc_ok) s_diag_crc++;
    else if (p->len != 3) s_diag_len++;
    else if (p->data[0] < 1 || p->data[0] > 5) s_diag_other++;
    else {
        ring_diag_peer_t *d = &s_diag_peer[p->data[0]];
        d->rx++;
        d->rssi = p->rssi;
        d->snr = p->snr;
        ok = true;
    }
    portEXIT_CRITICAL(&s_diag_mux);
    return ok;
}

static void diag_accept(uint8_t id)
{
    if (id < 1 || id > 5) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_diag_mux);
    ring_diag_peer_t *d = &s_diag_peer[id];
    if (d->accepted) {
        uint32_t gap = now - d->last_ms;
        if (gap > d->max_gap_ms) d->max_gap_ms = gap;
    }
    d->accepted++;
    d->last_ms = now;
    portEXIT_CRITICAL(&s_diag_mux);
}

static esp_err_t ring_send_now(lora_t *radio, const uint8_t *pkt, size_t len)
{
    int64_t start = esp_timer_get_time();
    esp_err_t err = lora_send(radio, pkt, len, RING_TX_TIMEOUT_MS);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);
    portENTER_CRITICAL(&s_diag_mux);
    if (err == ESP_OK) s_diag_tx_ok++; else s_diag_tx_fail++;
    s_diag_tx_last_us = elapsed;
    if (elapsed > s_diag_tx_max_us) s_diag_tx_max_us = elapsed;
    portEXIT_CRITICAL(&s_diag_mux);
    return err;
}

static void diag_report(uint8_t self)
{
    ring_diag_peer_t peer[6];
    uint32_t crc, len, other, txok, txfail, txlast, txmax;
    portENTER_CRITICAL(&s_diag_mux);
    for (int i = 0; i < 6; i++) peer[i] = s_diag_peer[i];
    crc = s_diag_crc; len = s_diag_len; other = s_diag_other;
    txok = s_diag_tx_ok; txfail = s_diag_tx_fail;
    txlast = s_diag_tx_last_us; txmax = s_diag_tx_max_us;
    portEXIT_CRITICAL(&s_diag_mux);
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    ESP_LOGI(TAG, "RADIO: tx_ok=%lu tx_fail=%lu tx_last=%lu us tx_max=%lu us crc=%lu bad_len=%lu other=%lu",
             (unsigned long)txok, (unsigned long)txfail, (unsigned long)txlast,
             (unsigned long)txmax, (unsigned long)crc, (unsigned long)len, (unsigned long)other);
    const uint8_t ids[] = {1, 2, 5};
    for (unsigned i = 0; i < sizeof(ids)/sizeof(ids[0]); i++) {
        uint8_t id = ids[i];
        if (id == self) continue;
        const ring_diag_peer_t *d = &peer[id];
        if (!d->accepted) {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=0 age=NA max_gap=NA RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (int)d->rssi, (double)d->snr);
        } else {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=%lu age=%lu ms max_gap=%lu ms RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (unsigned long)d->accepted,
                     (unsigned long)(now - d->last_ms), (unsigned long)d->max_gap_ms,
                     (int)d->rssi, (double)d->snr);
        }
    }
}


#define PIN_PPM_OUT        GPIO_NUM_2
#define PPM_RESOLUTION_HZ  1000000
#define PPM_FRAME_US       22500
#define PPM_PULSE_US       300
#define PPM_PULSE_LEVEL    1
#define PPM_IDLE_LEVEL     0
#define PPM_CH_NUM         8
#define PPM_BENCH_ONLY     0
#define PPM_LOG_MS         5000U

static volatile uint16_t PPM_S_Drone = 1000;
static volatile uint16_t PPM_S_Cam = 1000;
static bool s_ppm_only;

#define PEDAL_LEFT_PIN     21
#define PEDAL_RIGHT_PIN    20
#define PEDAL_ACTIVE_LEVEL LOW

#define PIN_LORA_MOSI      6
#define PIN_LORA_MISO      5
#define PIN_LORA_SCK       4
#define PIN_LORA_NSS       7
#define PIN_LORA_RST       10
#define PIN_LORA_DIO0      3

#define OLED_SDA_PIN       0
#define OLED_SCL_PIN       1

#define BUZZER_PIN         8
#define BUZZER_ACTIVE_LEVEL HIGH
#define BUZZER_BEEP_MS     55
#define BUZZER_GAP_MS      90
#define BUZZER_RESET_MS    250

#define LORA_FREQ_HZ       433000000
#define LORA_TX_POWER_MW   50.0f

#define PEDAL_POLL_MS      5
#define PEDAL_DEBOUNCE_N   3
#define PEDAL_CHORD_MS     300
#define PEDAL_HOLD_REL_MS  250
#define PEDAL_TAP_GAP_MS   400
#define PEDAL_HOLD_MS      3000
#define PEDAL_MAX_ORDER    6
#define PEDAL_LOG_REJECTED 0

#define CMD_BURST_CYCLES   3
#define CMD_ZERO_CYCLES    4
#define CMD_QUEUE_SIZE     12

#define RING_TIMEOUT_MS         120U /* SF7 BW250K (~55 ms per siklus penuh) */
#define LINK_LOST_AFTER_MS      1500U
#define LINK_RECOVERY_WINDOW_MS 1000U
#define LINK_RECOVERY_FRAMES    3U
#define MAIN_STATUS_LOG_MS      5000
#define MAIN_TX_ERROR_LOG_MS    10000

#define PKT_LEN 3
_Static_assert(PKT_LEN == 3, "paket harus 3 byte");

enum {
    NODE_MAIN   = 1,
    NODE_PANTRY = 2,
    NODE_ICE    = 3,
    NODE_OVEN   = 4,
    NODE_DRONE  = 5
};

static const uint8_t s_node_id = NODE_MAIN;

static uint32_t ring_timeout_ms(void)
{
    return RING_TIMEOUT_MS;
}

enum {
    CMD_NONE      = 0x0,
    CMD_MAIN1     = 0x1,
    CMD_MAIN2     = 0x2,
    CMD_PICK_ALL_RED      = 0x3,
    CMD_PICK_ALL_GREEN      = 0x4,
    CMD_SW_DRONE  = 0x5,
    CMD_SW_CAM    = 0x6,
    CMD_RESET_PRS = 0x7,
    CMD_DROP_ALL1 = 0x8,
    CMD_DROP_ALL2 = 0x9,
    CMD_BATCH_2   = 0xA,
    CMD_BATCH_3   = 0xB,
    CMD_BATCH_4   = 0xC,
    CMD_BATCH_5   = 0xD,
    CMD_BATCH_6   = 0xE,
};

static const char *cmd_name(uint8_t c, bool is_red)
{
    switch (c) {
    case CMD_MAIN1:     return "PICK/DROP G/BALL";
    case CMD_MAIN2:     return "PICK/DROP R/CUBE";
    case CMD_PICK_ALL_RED: return "PICK ALL RED";
    case CMD_PICK_ALL_GREEN: return "PICK ALL GREEN";
    case CMD_SW_DRONE:  return "SWITCH DRONE";
    case CMD_SW_CAM:    return "SWITCH CAM";
    case CMD_RESET_PRS: return "RESET PRS";
    case CMD_DROP_ALL1: return "DROP ALL G/BALL";
    case CMD_DROP_ALL2: return "DROP ALL R/CUBE";
    case CMD_BATCH_2:   return is_red ? "ORDER R x2" : "ORDER G x2";
    case CMD_BATCH_3:   return is_red ? "ORDER R x3" : "ORDER G x3";
    case CMD_BATCH_4:   return is_red ? "ORDER R x4" : "ORDER G x4";
    case CMD_BATCH_5:   return is_red ? "ORDER R x5" : "ORDER G x5";
    case CMD_BATCH_6:   return is_red ? "ORDER R x6" : "ORDER G x6";
    default:            return "-";
    }
}

typedef struct {
    uint8_t  red, green, pantry_land;
    uint8_t  ball, ice_land;
    uint8_t  cube, oven_land;
    uint8_t  drone;
    uint16_t payload;
    uint8_t  last_cmd;
    bool     last_cmd_red;
    uint32_t cycle_us;
    uint32_t timeouts;
    uint32_t last_drone_rx_ms;
    uint32_t link_recovery_started_ms;
    uint8_t  link_recovery_frames;
    uint32_t tx_ok;
    bool     pantry_seen;
    bool     drone_seen;
    bool     link_ok;
} ring_state_t;

static ring_state_t s_st = { .link_ok = false, .drone = 1 };
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void link_note_reply_locked(uint32_t now_ms)
{
    s_st.last_drone_rx_ms = now_ms;
    if (s_st.link_ok) return;

    if (s_st.link_recovery_frames == 0 ||
        (uint32_t)(now_ms - s_st.link_recovery_started_ms) > LINK_RECOVERY_WINDOW_MS) {
        s_st.link_recovery_started_ms = now_ms;
        s_st.link_recovery_frames = 1;
    } else if (s_st.link_recovery_frames < LINK_RECOVERY_FRAMES) {
        s_st.link_recovery_frames++;
    }

    if (s_st.link_recovery_frames >= LINK_RECOVERY_FRAMES) {
        s_st.link_ok = true;
        s_st.link_recovery_frames = 0;
    }
}

static void link_refresh_locked(uint32_t now_ms)
{
    if (s_st.drone_seen &&
        (uint32_t)(now_ms - s_st.last_drone_rx_ms) >= LINK_LOST_AFTER_MS) {
        s_st.link_ok = false;
        s_st.link_recovery_frames = 0;
    }
}

typedef struct { uint8_t cmd, target; uint32_t epoch; bool is_red; } command_item_t;
static uint8_t s_active_id = 1;
static uint32_t s_selection_epoch;
static bool s_awaiting_reply;
static QueueHandle_t s_cmd_q;
static QueueHandle_t s_switch_q;
static TaskHandle_t s_ring_task;
static QueueHandle_t s_buzzer_q;

typedef enum {
    BUZZER_EVENT_CMD = 1,
    BUZZER_EVENT_SWITCH_DRONE,
    BUZZER_EVENT_SWITCH_CAM,
    BUZZER_EVENT_RESET_PRS,
    BUZZER_EVENT_DROP_ALL,
    BUZZER_EVENT_BATCH_1,
    BUZZER_EVENT_BATCH_2,
    BUZZER_EVENT_BATCH_3,
    BUZZER_EVENT_BATCH_4,
    BUZZER_EVENT_BATCH_5,
    BUZZER_EVENT_BATCH_6
} buzzer_event_t;

typedef struct {
    uint16_t hidup_ms;
    uint16_t jeda_ms;
} buzzer_step_t;

static const buzzer_step_t s_startup_pattern[] = {
    {110, 70}, {110, 90}, {170, 70}, {80, 55},
    {80, 80}, {150, 65}, {220, 0}
};

static void buzzer_play_step(uint32_t hidup_ms, uint32_t jeda_ms)
{
    digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LEVEL);
    vTaskDelay(pdMS_TO_TICKS(hidup_ms));
    digitalWrite(BUZZER_PIN, !BUZZER_ACTIVE_LEVEL);
    if (jeda_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(jeda_ms));
    }
}

static void buzzer_task(void *arg)
{
    (void)arg;

    for (size_t i = 0; i < sizeof(s_startup_pattern) / sizeof(s_startup_pattern[0]); i++) {
        buzzer_play_step(s_startup_pattern[i].hidup_ms, s_startup_pattern[i].jeda_ms);
    }

    for (;;) {
        buzzer_event_t event;
        if (xQueueReceive(s_buzzer_q, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (event == BUZZER_EVENT_RESET_PRS) {
            buzzer_play_step(BUZZER_RESET_MS, 0);
            continue;
        }
        if (event == BUZZER_EVENT_DROP_ALL) {
            for (int i = 0; i < 4; i++) {
                buzzer_play_step(45, i + 1 < 4 ? 45 : 0);
            }
            continue;
        }
        if (event >= BUZZER_EVENT_BATCH_1 && event <= BUZZER_EVENT_BATCH_6) {
            int n = (int)(event - BUZZER_EVENT_BATCH_1 + 1);
            for (int i = 0; i < n; i++) {
                buzzer_play_step(45, i + 1 < n ? 55 : 0);
            }
            continue;
        }

        int jumlah_beep = 1;
        if (event == BUZZER_EVENT_SWITCH_DRONE) jumlah_beep = 2;
        else if (event == BUZZER_EVENT_SWITCH_CAM) jumlah_beep = 3;

        for (int i = 0; i < jumlah_beep; i++) {
            buzzer_play_step(BUZZER_BEEP_MS, i + 1 < jumlah_beep ? BUZZER_GAP_MS : 0);
        }
    }
}

typedef struct {
    bool down[2];
    uint8_t cnt[2];
    bool collecting;
    bool fully_released;
    bool invalid;
    bool hold_fired;
    uint8_t taps[2];
    uint8_t rel_taps[2];
    uint8_t raw_seen_mask;
    uint32_t pressed_ms[2][PEDAL_MAX_ORDER];
    uint32_t released_ms[2][PEDAL_MAX_ORDER];
    uint32_t last_release_ms;
} gesture_t;

static void gesture_emit_cmd(uint8_t cmd)
{
    if (cmd == CMD_NONE) return;

    bool switching = cmd == CMD_SW_CAM || cmd == CMD_SW_DRONE;
    bool reset_cmd = cmd == CMD_RESET_PRS;
    bool drop_all_cmd = cmd == CMD_DROP_ALL1 || cmd == CMD_DROP_ALL2;
    if (s_ppm_only && !switching) return;

    uint16_t ppm_drone, ppm_cam;
    portENTER_CRITICAL(&s_mux);
    if (cmd == CMD_SW_CAM) {
        PPM_S_Cam = PPM_S_Cam == 1000 ? 1503 : 1000;
    }
    if (cmd == CMD_SW_DRONE) {
        PPM_S_Drone = PPM_S_Drone == 1000 ? 1500 : PPM_S_Drone == 1500 ? 2000 : 1000;
        s_active_id = PPM_S_Drone == 1000 ? 1 : PPM_S_Drone == 1500 ? 2 : 3;
        s_selection_epoch++;
        s_st.link_ok = false;
        s_st.drone_seen = false;
        s_st.pantry_seen = false;
        s_st.link_recovery_frames = 0;
        s_st.payload = 0;
        s_st.drone = s_active_id;
    }
    if (reset_cmd) {
        s_st.link_ok = false;
        s_st.drone_seen = false;
        s_st.pantry_seen = false;
        s_st.link_recovery_frames = 0;
        s_st.payload = 0;
    }
    command_item_t item = { cmd, s_active_id, s_selection_epoch, false };
    s_st.last_cmd = cmd;
    s_st.last_cmd_red = false;
    ppm_drone = PPM_S_Drone;
    ppm_cam = PPM_S_Cam;
    portEXIT_CRITICAL(&s_mux);

    if (cmd == CMD_SW_DRONE || reset_cmd) xQueueReset(s_cmd_q);
    if (!s_ppm_only && xQueueSend((switching || reset_cmd) ? s_switch_q : s_cmd_q, &item, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Antrean LoRa penuh: %s tidak terkirim; PPM tidak menunggu LoRa", cmd_name(cmd, false));
        if (!switching) return;
    }

    buzzer_event_t bunyi = BUZZER_EVENT_CMD;
    if (cmd == CMD_SW_DRONE) bunyi = BUZZER_EVENT_SWITCH_DRONE;
    else if (cmd == CMD_SW_CAM) bunyi = BUZZER_EVENT_SWITCH_CAM;
    else if (reset_cmd) bunyi = BUZZER_EVENT_RESET_PRS;
    else if (drop_all_cmd) bunyi = BUZZER_EVENT_DROP_ALL;
    else if (cmd == CMD_PICK_ALL_RED || cmd == CMD_PICK_ALL_GREEN)
        bunyi = BUZZER_EVENT_BATCH_6; /* 6 beep: permintaan, bukan ACK fisik. */
    (void)xQueueSend(s_buzzer_q, &bunyi, 0);
    if (cmd == CMD_SW_CAM || cmd == CMD_SW_DRONE) {
        ESP_LOGI(TAG, "PPM: drone=%u us, kamera=%u us",
                 (unsigned)ppm_drone, (unsigned)ppm_cam);
    }
}

static void gesture_emit_batch(uint8_t base_cmd, uint8_t count)
{
    if ((base_cmd != CMD_MAIN1 && base_cmd != CMD_MAIN2) || count == 0 || count > PEDAL_MAX_ORDER) return;
    if (s_ppm_only) return;

    if (count == 1) {
        gesture_emit_cmd(base_cmd);
        return;
    }

    bool is_red = (base_cmd == CMD_MAIN2);
    uint8_t cmd = (uint8_t)(CMD_BATCH_2 + (count - 2));
    command_item_t item;

    portENTER_CRITICAL(&s_mux);
    item.cmd = cmd;
    item.target = s_active_id;
    item.epoch = s_selection_epoch;
    item.is_red = is_red;
    s_st.last_cmd = cmd;
    s_st.last_cmd_red = is_red;
    portEXIT_CRITICAL(&s_mux);

    if (xQueueSend(s_cmd_q, &item, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Antrean LoRa penuh: %s tidak terkirim", cmd_name(cmd, is_red));
        return;
    }

    ESP_LOGI(TAG, "PESAN BATCH 1 PAKET: %s x%u", is_red ? "MERAH" : "HIJAU", (unsigned)count);
    buzzer_event_t bunyi = (buzzer_event_t)(BUZZER_EVENT_BATCH_1 + (count - 1));
    (void)xQueueSend(s_buzzer_q, &bunyi, 0);
}

static void gesture_emit(uint8_t mask, uint8_t n)
{
    uint8_t cmd = CMD_NONE;
    if (mask == 0x02 && n == 1) cmd = CMD_MAIN1;
    else if (mask == 0x01 && n == 1) cmd = CMD_MAIN2;
    else if (mask == 0x02 && n == 2) cmd = CMD_PICK_ALL_RED;
    else if (mask == 0x01 && n == 2) cmd = CMD_PICK_ALL_GREEN;
    else if (mask == 0x03 && n == 2) cmd = CMD_SW_DRONE;
    else if (mask == 0x03 && n == 1) cmd = CMD_SW_CAM;
    else if (mask == 0x03 && n == 3) cmd = CMD_RESET_PRS;

    gesture_emit_cmd(cmd);
}

static bool check_hold_tap_order(const gesture_t *g, uint8_t anchor, uint8_t *count_out)
{
    uint8_t other = (uint8_t)(1u - anchor);
    if (g->taps[anchor] != 1 || g->rel_taps[anchor] != 1) return false;
    if (g->taps[other] == 0 || g->taps[other] > PEDAL_MAX_ORDER ||
        g->rel_taps[other] != g->taps[other]) return false;

    uint32_t a_press = g->pressed_ms[anchor][0];
    uint32_t a_rel   = g->released_ms[anchor][0];

    for (uint8_t i = 0; i < g->taps[other]; ++i) {
        if ((int32_t)(g->pressed_ms[other][i] - a_press) < 0 ||
            (int32_t)(a_rel - g->released_ms[other][i]) < 0) {
            return false;
        }
    }

    if (g->taps[other] == 1) {
        uint32_t press_gap = g->pressed_ms[other][0] - a_press;
        uint32_t rel_gap   = a_rel - g->released_ms[other][0];
        if (press_gap <= PEDAL_CHORD_MS && rel_gap <= PEDAL_HOLD_REL_MS) {
            return false;
        }
    }

    *count_out = g->taps[other];
    return true;
}

static void gesture_finish(gesture_t *g)
{
    uint8_t left = g->taps[0];
    uint8_t right = g->taps[1];
    uint8_t mask = 0;
    uint8_t count = 0;
    uint8_t batch_cmd = CMD_NONE;
    uint8_t batch_count = 0;

    if (!g->invalid && left != 0 && right == 0 && g->raw_seen_mask == 0x01) {
        mask = 0x01;
        count = left;
    } else if (!g->invalid && left == 0 && right != 0 && g->raw_seen_mask == 0x02) {
        mask = 0x02;
        count = right;
    } else if (!g->invalid && check_hold_tap_order(g, 1, &batch_count)) {
        /* Tahan Kanan (Hijau) + klik Kiri N kali */
        batch_cmd = CMD_MAIN1;
    } else if (!g->invalid && check_hold_tap_order(g, 0, &batch_count)) {
        /* Tahan Kiri (Merah) + klik Kanan N kali */
        batch_cmd = CMD_MAIN2;
    } else if (!g->invalid && left == right && left != 0) {
        bool paired = true;
        for (uint8_t i = 0; i < left; i++) {
            int32_t delta = (int32_t)(g->pressed_ms[0][i] - g->pressed_ms[1][i]);
            if (delta < -(int32_t)PEDAL_CHORD_MS || delta > (int32_t)PEDAL_CHORD_MS) {
                paired = false;
                break;
            }
        }
        if (paired) {
            mask = 0x03;
            count = left;
        }
    }

    if (batch_cmd != CMD_NONE) {
        gesture_emit_batch(batch_cmd, batch_count);
    } else if (mask != 0) {
        gesture_emit(mask, count);
    } else {
#if PEDAL_LOG_REJECTED
        if (!g->hold_fired) {
            ESP_LOGW(TAG, "Gesture diabaikan: kiri=%u kanan=%u raw=0x%02X",
                     (unsigned)left, (unsigned)right, (unsigned)g->raw_seen_mask);
        }
#endif
    }

    g->collecting = false;
    g->fully_released = false;
    g->invalid = false;
    g->hold_fired = false;
    g->taps[0] = 0;
    g->taps[1] = 0;
    g->rel_taps[0] = 0;
    g->rel_taps[1] = 0;
    g->raw_seen_mask = 0;
}

static void gesture_step(gesture_t *g, uint32_t now, const bool raw[2])
{
    if (g->collecting && g->fully_released &&
        (uint32_t)(now - g->last_release_ms) >= PEDAL_TAP_GAP_MS) {
        gesture_finish(g);
    }

    if (g->collecting) {
        for (int i = 0; i < 2; i++) {
            if (raw[i]) g->raw_seen_mask |= (uint8_t)(1u << i);
        }
    }

    for (int i = 0; i < 2; i++) {
        if (raw[i] == g->down[i]) {
            g->cnt[i] = 0;
            continue;
        }
        if (++g->cnt[i] < PEDAL_DEBOUNCE_N) {
            continue;
        }

        g->down[i] = raw[i];
        g->cnt[i] = 0;

        if (raw[i]) {
            if (!g->collecting) {
                g->collecting = true;
                g->invalid = false;
                g->hold_fired = false;
                g->taps[0] = 0;
                g->taps[1] = 0;
                g->rel_taps[0] = 0;
                g->rel_taps[1] = 0;
                g->raw_seen_mask = 0;
            }
            g->fully_released = false;
            g->raw_seen_mask |= (uint8_t)(1u << i);
            if (g->taps[i] < PEDAL_MAX_ORDER) {
                g->pressed_ms[i][g->taps[i]++] = now;
            } else {
                g->invalid = true;
            }
        } else {
            if (g->collecting && g->rel_taps[i] < g->taps[i] && g->rel_taps[i] < PEDAL_MAX_ORDER) {
                g->released_ms[i][g->rel_taps[i]++] = now;
            }
            if (g->collecting && !g->down[0] && !g->down[1]) {
                g->fully_released = true;
                g->last_release_ms = now;
            }
        }
    }

    if (g->collecting && !g->fully_released && !g->hold_fired && !g->invalid) {
        if (g->down[0] && !g->down[1] && g->taps[0] == 1 && g->taps[1] == 0 &&
            g->raw_seen_mask == 0x01 &&
            (uint32_t)(now - g->pressed_ms[0][0]) >= PEDAL_HOLD_MS) {
            g->hold_fired = true;
            g->invalid = true;
            gesture_emit_cmd(CMD_DROP_ALL2);
        } else if (g->down[1] && !g->down[0] && g->taps[1] == 1 && g->taps[0] == 0 &&
                   g->raw_seen_mask == 0x02 &&
                   (uint32_t)(now - g->pressed_ms[1][0]) >= PEDAL_HOLD_MS) {
            g->hold_fired = true;
            g->invalid = true;
            gesture_emit_cmd(CMD_DROP_ALL1);
        }
    }
}

static void pedal_task(void *arg)
{
    (void)arg;
    const uint8_t pins[2] = { PEDAL_LEFT_PIN, PEDAL_RIGHT_PIN };
    for (int i = 0; i < 2; i++) {
        ESP_ERROR_CHECK(pinMode(pins[i], INPUT_PULLUP));
    }

    gesture_t g = {0};
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PEDAL_POLL_MS));
        bool raw[2];
        for (int i = 0; i < 2; i++) {
            raw[i] = (digitalRead(pins[i]) == PEDAL_ACTIVE_LEVEL);
        }
        gesture_step(&g, millis(), raw);
    }
}

static lora_t           *s_radio;
static int64_t           s_last_tx_us;
static uint8_t           s_burst_cmd, s_burst_left, s_zero_left = CMD_ZERO_CYCLES;
static bool              s_burst_red;
static bool              s_cmd_logged;
static uint8_t           s_cmd_seq;
static uint32_t          s_burst_epoch;
static uint32_t          s_tx_ok_count;
static uint32_t          s_tx_error_count;
static uint32_t          s_tx_error_logged_ms;
static bool              s_tx_error_active;
static bool              s_tx_error_notified;

static uint8_t cmd_next(uint8_t *target, uint8_t *seq, bool *is_red)
{
    uint32_t epoch;
    portENTER_CRITICAL(&s_mux);
    *target = s_active_id;
    epoch = s_selection_epoch;
    portEXIT_CRITICAL(&s_mux);
    *seq = s_cmd_seq;
    *is_red = false;

    if (s_burst_epoch != epoch) {
        s_burst_left = 0;
        s_zero_left = 0;
    }
    if (s_burst_left > 0) {
        if (--s_burst_left == 0) s_zero_left = CMD_ZERO_CYCLES;
        *is_red = s_burst_red;
        return s_burst_cmd;
    }
    if (s_zero_left > 0) {
        s_zero_left--;
        return CMD_NONE;
    }
    command_item_t ev;
    while (xQueueReceive(s_switch_q, &ev, 0) == pdTRUE ||
           xQueueReceive(s_cmd_q, &ev, 0) == pdTRUE) {
        if (ev.epoch != epoch || ev.target != *target) continue;
        s_burst_cmd = ev.cmd;
        s_burst_red = ev.is_red;
        s_burst_epoch = epoch;
        s_cmd_logged = false;
        s_burst_left = CMD_BURST_CYCLES - 1;
        *seq = ++s_cmd_seq;
        *is_red = ev.is_red;
        return ev.cmd;
    }
    return CMD_NONE;
}

static void ring_broadcast(void)
{
    uint8_t target, seq;
    bool is_red = false;
    uint8_t cmd = cmd_next(&target, &seq, &is_red);
    if (RING_DIAG_ONLY) {
        cmd = CMD_NONE;
        is_red = false;
    }
    uint8_t low = (cmd >= CMD_BATCH_2 && cmd <= CMD_BATCH_6)
                  ? (uint8_t)((target & 0x03u) | (is_red ? 0x04u : 0x00u))
                  : target;
    const uint8_t pkt[PKT_LEN] = { s_node_id, (uint8_t)((cmd << 4) | low), seq };

    /* Guard delay sebelum arming flag balasan agar paket telat dari round sebelumnya tidak memicu double-TX */
    if (RING_GUARD_MS) vTaskDelay(pdMS_TO_TICKS(RING_GUARD_MS) + 1);

    (void)ulTaskNotifyTake(pdTRUE, 0);
    portENTER_CRITICAL(&s_mux);
    s_awaiting_reply = true;
    portEXIT_CRITICAL(&s_mux);

    int64_t t = esp_timer_get_time();
    esp_err_t err = ring_send_now(s_radio, pkt, PKT_LEN);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_awaiting_reply = false;
        portEXIT_CRITICAL(&s_mux);

        s_tx_error_count++;
        uint32_t now_ms = (uint32_t)(t / 1000);
        if (s_tx_error_count == 1 || (uint32_t)(now_ms - s_tx_error_logged_ms) >= MAIN_TX_ERROR_LOG_MS) {
            ESP_LOGE(TAG, "TX LoRa gagal (%s), total=%lu", esp_err_to_name(err),
                     (unsigned long)s_tx_error_count);
            s_tx_error_logged_ms = now_ms;
            s_tx_error_notified = true;
        }
        s_tx_error_active = true;
    } else {
        s_tx_ok_count++;
        if (s_tx_error_active && s_tx_error_notified) {
            ESP_LOGI(TAG, "TX LoRa kembali normal, total gagal=%lu", (unsigned long)s_tx_error_count);
            s_tx_error_notified = false;
        }
        s_tx_error_active = false;
        if (cmd != CMD_NONE && !s_cmd_logged) {
            ESP_LOGI(TAG, "CMD 0x%02X terkirim: %s", (unsigned)cmd, cmd_name(cmd, is_red));
            s_cmd_logged = true;
        }
    }

    portENTER_CRITICAL(&s_mux);
    if (s_last_tx_us != 0) {
        s_st.cycle_us = (uint32_t)(t - s_last_tx_us);
    }
    s_st.tx_ok = s_tx_ok_count;
    portEXIT_CRITICAL(&s_mux);
    s_last_tx_us = t;
}

static void on_rx(lora_t *radio, const lora_packet_t *p, void *ctx)
{
    (void)radio;
    (void)ctx;
    if (!diag_rx(p)) return;
    const uint8_t id = p->data[0], b1 = p->data[1], b2 = p->data[2];
    const uint32_t rx_ms = millis();
    if (id == s_node_id) {
        return;
    }

    bool accepted_pantry = false;
    bool accepted_drone = false;
    bool notify_ring = false;

    portENTER_CRITICAL(&s_mux);
    switch (id) {
    case NODE_PANTRY:
        if (((b2 >> 5) & 3u) != s_active_id) { portEXIT_CRITICAL(&s_mux); return; }
        accepted_pantry = true;
        s_st.red = b1 >> 4;
        s_st.green = b1 & 0x0F;
        s_st.pantry_land = (b2 >> 4) & 1u;
        s_st.pantry_seen = true;
        break;
    case NODE_ICE:
        s_st.ball = b1 >> 4;
        s_st.ice_land = b1 & 0x0F;
        break;
    case NODE_OVEN:
        s_st.cube = b1 >> 4;
        s_st.oven_land = b1 & 0x0F;
        break;
    case NODE_DRONE:
        if (((b1 >> 4) & 3u) != s_active_id) {
            portEXIT_CRITICAL(&s_mux);
            return;
        }
        accepted_drone = true;
        s_st.drone = (b1 >> 4) & 3u;
        s_st.payload = (uint16_t)(((b1 & 0x0F) << 8) | b2);
        s_st.drone_seen = true;
        link_note_reply_locked(rx_ms);
        if (s_awaiting_reply) {
            s_awaiting_reply = false;
            notify_ring = true;
        }
        break;
    default:
        break;
    }
    portEXIT_CRITICAL(&s_mux);

    if (accepted_pantry) diag_accept(NODE_PANTRY);
    if (accepted_drone)  diag_accept(NODE_DRONE);

    if (notify_ring && s_ring_task) {
        xTaskNotifyGive(s_ring_task);
    }
}

static void ring_task(void *arg)
{
    (void)arg;

    for (;;) {
        ring_broadcast();

        if (ulTaskNotifyTake(
                pdTRUE,
                pdMS_TO_TICKS(ring_timeout_ms())
            ) == 0) {

            portENTER_CRITICAL(&s_mux);
            s_awaiting_reply = false;
            s_st.timeouts++;
            portEXIT_CRITICAL(&s_mux);

            vTaskDelay(
                pdMS_TO_TICKS(RING_RESTART_GUARD_MS)
            );
        }
    }
}

static esp_err_t radio_init(void)
{
    lora_config_t cfg = LORA_CONFIG_DEFAULT(PIN_LORA_MOSI, PIN_LORA_MISO, PIN_LORA_SCK,
                                            PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
    cfg.frequency_hz = LORA_FREQ_HZ;
    cfg.sf = LORA_SF7;
    cfg.bw = LORA_BW_250K;
    cfg.cr = LORA_CR_4_5;
    cfg.preamble_len = 8;
    cfg.crc = true;
    cfg.keep_crc_error_packets = true; /* CRC rusak hanya dihitung, tidak diproses. */
    cfg.header_mode = LORA_HEADER_EXPLICIT;
    cfg.implicit_payload_len = PKT_LEN;
    cfg.ldro = LORA_LDRO_OFF;
    cfg.tx_power_mw = LORA_TX_POWER_MW;

    esp_err_t err = lora_begin(&cfg, &s_radio);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "lora_begin gagal: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

static void decode_slots(uint16_t packed, char slots[7], uint8_t *red, uint8_t *green)
{
    *red = 0;
    *green = 0;
    for (unsigned i = 0; i < 6; ++i) {
        uint8_t v = (uint8_t)((packed >> (10 - 2 * i)) & 3u);
        slots[i] = v == 1 ? 'R' : v == 2 ? 'G' : v == 0 ? '-' : '?';
        if (v == 1) (*red)++;
        if (v == 2) (*green)++;
    }
    slots[6] = '\0';
}

static void display_task(void *arg)
{
    (void)arg;
    bool prev_link = false;
    bool first_link_log = true;
    bool prev_pantry = false;
    bool prev_drone = false;
    uint8_t prev_stock_red = 0;
    uint8_t prev_stock_green = 0;
    uint8_t prev_dock = 0;
    uint8_t prev_drone_id = 0;
    uint16_t prev_payload = 0;
    uint32_t last_status_log_ms = millis();
    for (;;) {
        ring_state_t s;
        uint32_t now_ms = millis();
        portENTER_CRITICAL(&s_mux);
        link_refresh_locked(now_ms);
        s = s_st;
        portEXIT_CRITICAL(&s_mux);

        char slots[7];
        uint8_t red = 0, green = 0;
        decode_slots(s.payload, slots, &red, &green);
        if (first_link_log || s.link_ok != prev_link) {
            first_link_log = false;
            ESP_LOGI(TAG, "LINK Drone: %s", s.link_ok ? "TERHUBUNG" : "TERPUTUS");
            prev_link = s.link_ok;
        }
        if (s.pantry_seen && (!prev_pantry || s.pantry_land != prev_dock ||
                              s.red != prev_stock_red || s.green != prev_stock_green)) {
            ESP_LOGI(TAG, "PANTRY: dock=%s, stok merah=%u hijau=%u",
                     s.pantry_land ? "YA" : "TIDAK", (unsigned)s.red, (unsigned)s.green);
            prev_pantry = true;
            prev_dock = s.pantry_land;
            prev_stock_red = s.red;
            prev_stock_green = s.green;
        }
        if (s.drone_seen && (!prev_drone || s.drone != prev_drone_id || s.payload != prev_payload)) {
            ESP_LOGI(TAG, "DRONE %u: slot=%s, merah=%u hijau=%u",
                     (unsigned)s.drone, slots, (unsigned)red, (unsigned)green);
            prev_drone = true;
            prev_drone_id = s.drone;
            prev_payload = s.payload;
        }
        if ((uint32_t)(now_ms - last_status_log_ms) >= MAIN_STATUS_LOG_MS) {
            last_status_log_ms = now_ms;
            diag_report(NODE_MAIN);
            ESP_LOGI(TAG, "CYCLE: %lu us | ring_timeout=%u ms", (unsigned long)s.cycle_us, (unsigned)RING_TIMEOUT_MS);
            if (s.drone_seen) {
                ESP_LOGI(TAG, "RING: link=%s, TX1=%lu, timeout=%lu, usia balasan=%lu ms",
                         s.link_ok ? "OK" : "PUTUS", (unsigned long)s.tx_ok,
                         (unsigned long)s.timeouts,
                         (unsigned long)(uint32_t)(now_ms - s.last_drone_rx_ms));
            } else {
                ESP_LOGI(TAG, "RING: link=PUTUS, TX1=%lu, timeout=%lu, balasan Drone belum ada",
                         (unsigned long)s.tx_ok, (unsigned long)s.timeouts);
            }
        }

        oled_printf(0, 0, "DRONE:%X LINK:%s", (unsigned)s.drone, s.link_ok ? "OK" : "LOST");
        oled_printf(0, 1, "CMD:%s", cmd_name(s.last_cmd, s.last_cmd_red));
        oled_printf(0, 2, "----- DATA PRS -----");
        if (s.pantry_seen && s.link_ok) oled_printf(0, 3, "PANTRY R:%X G:%X L:%X", (unsigned)s.red, (unsigned)s.green, (unsigned)s.pantry_land);
        else oled_printf(0, 3, "PANTRY R:- G:- L:-");
        oled_printf(0, 4, "ICE B:-/- OVEN C:-/-");
        oled_printf(0, 5, "----- DATA RING -----");
        if (s.link_ok) oled_printf(0, 6, "PAY:%03X CYC:%luUS", (unsigned)s.payload, (unsigned long)s.cycle_us);
        else oled_printf(0, 6, "PAY:--- CYC:%luUS", (unsigned long)s.cycle_us);
        oled_printf(0, 7, "TIMEOUT:%lu", (unsigned long)s.timeouts);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static inline int ppmClamp(int v) {
    if (v < 1000) return 1000;
    if (v > 2000) return 2000;
    return v;
}

static void ppmOut(void *arg) {
    (void)arg;
    rmt_channel_handle_t tx_chan = NULL;
    rmt_encoder_handle_t enc = NULL;

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_PPM_OUT,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = PPM_RESOLUTION_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 4,
        .flags.init_level = PPM_IDLE_LEVEL,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &tx_chan));

    rmt_copy_encoder_config_t enc_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&enc_cfg, &enc));
    ESP_ERROR_CHECK(rmt_enable(tx_chan));

    rmt_transmit_config_t trans_cfg = {
        .loop_count = 0,
        .flags.eot_level = PPM_IDLE_LEVEL,
    };

    rmt_symbol_word_t sym[PPM_CH_NUM + 1];
    uint32_t frames = 0;
    uint32_t last_log_ms = millis();
    int prev_drone = -1, prev_cam = -1;
    int64_t last_start_us = 0;
    uint32_t max_interval_us = 0;
    ESP_LOGI(TAG, "PPM RMT siap: GPIO%d, frame=%d us, pulse=%d us, CH=%d, polarity=%s",
             (int)PIN_PPM_OUT, PPM_FRAME_US, PPM_PULSE_US, PPM_CH_NUM,
             PPM_PULSE_LEVEL ? "POS" : "NEG");

    while (1) {
        portENTER_CRITICAL(&s_mux);
        int drone = ppmClamp(PPM_S_Drone);
        int cam = ppmClamp(PPM_S_Cam);
        portEXIT_CRITICAL(&s_mux);
        int ch[PPM_CH_NUM] = { drone, cam, 1500, 1500, 1500, 1500, 1500, 1500 };
        int total = 0;

        for (int i = 0; i < PPM_CH_NUM; i++) {
            sym[i].level0    = PPM_PULSE_LEVEL;
            sym[i].duration0 = PPM_PULSE_US;
            sym[i].level1    = PPM_IDLE_LEVEL;
            sym[i].duration1 = ch[i] - PPM_PULSE_US;
            total += ch[i];
        }

        sym[PPM_CH_NUM].level0    = PPM_PULSE_LEVEL;
        sym[PPM_CH_NUM].duration0 = PPM_PULSE_US;
        sym[PPM_CH_NUM].level1    = PPM_IDLE_LEVEL;
        sym[PPM_CH_NUM].duration1 = PPM_FRAME_US - total - PPM_PULSE_US;

        int64_t start_us = esp_timer_get_time();
        if (last_start_us != 0) {
            uint32_t interval = (uint32_t)(start_us - last_start_us);
            if (interval > max_interval_us) max_interval_us = interval;
        }
        last_start_us = start_us;
        ESP_ERROR_CHECK(rmt_transmit(tx_chan, enc, sym, sizeof(sym), &trans_cfg));
        ESP_ERROR_CHECK(rmt_tx_wait_all_done(tx_chan, portMAX_DELAY));
        frames++;
        if (drone != prev_drone || cam != prev_cam) {
            ESP_LOGI(TAG, "PPM FRAME DONE: CH1=%d CH2=%d us", drone, cam);
            prev_drone = drone;
            prev_cam = cam;
        }
        uint32_t now_ms = millis();
        if ((uint32_t)(now_ms - last_log_ms) >= PPM_LOG_MS) {
            ESP_LOGI(TAG, "PPM STATUS: frames=%lu max_submit_interval=%lu us CH1=%d CH2=%d",
                     (unsigned long)frames, (unsigned long)max_interval_us, drone, cam);
            last_log_ms = now_ms;
            max_interval_us = 0;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "RING DIAG=%d guard=%u ms TX timeout=%u ms", RING_DIAG_ONLY, (unsigned)RING_GUARD_MS, (unsigned)RING_TX_TIMEOUT_MS);

    esp_log_level_set("lora", ESP_LOG_WARN);
    esp_log_level_set("oled", ESP_LOG_WARN);

    s_cmd_q = xQueueCreate(CMD_QUEUE_SIZE, sizeof(command_item_t));
    s_switch_q = xQueueCreate(8, sizeof(command_item_t));
    s_buzzer_q = xQueueCreate(8, sizeof(buzzer_event_t));
    configASSERT(s_cmd_q && s_switch_q && s_buzzer_q);

    ESP_ERROR_CHECK(pinMode(BUZZER_PIN, OUTPUT));
    digitalWrite(BUZZER_PIN, !BUZZER_ACTIVE_LEVEL);
    BaseType_t buzzer_ok = xTaskCreate(buzzer_task, "buzzer", 2048, NULL, 2, NULL);
    configASSERT(buzzer_ok == pdPASS);

    oled_init();
    oled_clear();
    oled_printf(0, 0, "MAIN CONTROL");
    oled_printf(0, 1, "LORA INIT");

    esp_err_t radio_err = ESP_OK;
    s_ppm_only = PPM_BENCH_ONLY != 0;
    if (!s_ppm_only) {
        radio_err = radio_init();
        if (radio_err == ESP_OK) radio_err = lora_start_receive(s_radio, on_rx, NULL);
        if (radio_err != ESP_OK) {
            s_ppm_only = true;
            ESP_LOGE(TAG, "LoRa gagal startup: %s; uji PPM saja", esp_err_to_name(radio_err));
        }
    }
    configASSERT(xTaskCreate(pedal_task, "pedal", 3072, NULL, 4, NULL) == pdPASS);
    if (!s_ppm_only) {
        configASSERT(xTaskCreate(display_task, "display", 3072, NULL, 2, NULL) == pdPASS);
        configASSERT(xTaskCreate(ring_task, "ring", 3072, NULL, 10, &s_ring_task) == pdPASS);
        ESP_LOGI(TAG, "SIAP: Main V5.6-PICK-ALL, Node 1, ring 1->2->5->1, SF7 BW250K %.0f mW", (double)LORA_TX_POWER_MW);
    } else {
        oled_clear();
        oled_printf(0, 0, "MAIN CONTROL");
        oled_printf(0, 1, "PPM BENCH ONLY");
        ESP_LOGW(TAG, "PPM ONLY: uji aksesori di meja, tanpa kendali terbang; CMD pick/drop diabaikan");
    }
    configASSERT(xTaskCreate(ppmOut, "ppmOut", 3072, NULL, 5, NULL) == pdPASS);
    ESP_LOGW(TAG, "Verifikasi PPM di trainer dengan RF/motor dinonaktifkan sebelum menghubungkan receiver");
}