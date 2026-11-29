#include "espnow_master.h"
#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "robot_config.h"

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {255,255,255,255,255,255};
static const char *TAG = "ESPNOW";
#define ACK_RECEIVED_BIT BIT0
static EventGroupHandle_t s_events;
static volatile uint32_t s_waiting_sequence;
static volatile uint8_t s_waiting_ack_type;
static uint32_t s_next_sequence;
static espnow_workflow_callback_t s_workflow_callback;
static bool s_cal_done_sent;
static bool s_last_placed;
static uint8_t s_last_position, s_last_color;
static uint32_t s_last_workflow_sequence;
static uint8_t s_last_workflow_type;
static esp_err_t send_workflow(uint8_t type, uint8_t position, uint8_t color);

static void receive_callback(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (data == NULL || len < (int)sizeof(robot_espnow_packet_t)) {
        ESP_LOGW(TAG, "Dropped short ESPNOW frame: len=%d", len);
        return;
    }
    robot_espnow_packet_t base; memcpy(&base, data, sizeof(base));
    if (base.magic != ROBOT_ESPNOW_MAGIC) {
        ESP_LOGW(TAG, "Dropped frame from " MACSTR ": bad magic=0x%04x len=%d",
                 MAC2STR(info->src_addr), base.magic, len);
        return;
    }
    ESP_LOGI(TAG, "RX from " MACSTR ": v=%u type=0x%02x len=%d seq=%lu",
             MAC2STR(info->src_addr), base.version, base.type, len,
             (unsigned long)base.sequence);
    if (base.version == ROBOT_ESPNOW_VERSION && len == sizeof(base) &&
        base.type == s_waiting_ack_type && base.sequence == s_waiting_sequence) {
        xEventGroupSetBits(s_events, ACK_RECEIVED_BIT);
        return;
    }
    if (base.version == ROBOT_ESPNOW_WORKFLOW_VERSION && len == sizeof(robot_espnow_workflow_packet_t) &&
        (base.type == ROBOT_ESPNOW_MSG_CAL || base.type == ROBOT_ESPNOW_MSG_TASK_RESET ||
         base.type == ROBOT_ESPNOW_MSG_TASK_ITEM || base.type == ROBOT_ESPNOW_MSG_TASK_COMMIT ||
         base.type == ROBOT_ESPNOW_MSG_PLACE) && s_workflow_callback) {
        robot_espnow_workflow_packet_t work; memcpy(&work, data, sizeof(work));
        if (work.type == ROBOT_ESPNOW_MSG_TASK_ITEM || work.type == ROBOT_ESPNOW_MSG_PLACE) {
            ESP_LOGI(TAG, "workflow decoded: type=0x%02x position=%u color=%u",
                     work.type, work.position, work.color);
            if (work.position < 1 || work.position > 4 || work.color > 3) {
                ESP_LOGW(TAG, "workflow rejected: position must be 1..4 and color 0..3");
                return;
            }
        }
        if (work.sequence == s_last_workflow_sequence && work.type == s_last_workflow_type) {
            ESP_LOGI(TAG, "duplicate workflow seq=%lu type=0x%02x ignored",
                     (unsigned long)work.sequence, work.type);
            if (work.type == ROBOT_ESPNOW_MSG_CAL && s_cal_done_sent) {
                (void)send_workflow(ROBOT_ESPNOW_MSG_CAL_DONE, ROBOT_ESPNOW_FEEDER_ROLE, 0);
            } else if (work.type == ROBOT_ESPNOW_MSG_PLACE && s_last_placed &&
                       work.position == s_last_position && work.color == s_last_color) {
                (void)send_workflow(ROBOT_ESPNOW_MSG_PLACED, work.position, work.color);
            } else if (work.type == ROBOT_ESPNOW_MSG_CAL || work.type == ROBOT_ESPNOW_MSG_PLACE) {
                /* The prior completion transmission failed. Let the task retry
                 * initialization or resend status without repeating a pick. */
                s_workflow_callback(work.type, work.position, work.color);
            }
            return;
        }
        s_last_workflow_sequence = work.sequence;
        s_last_workflow_type = work.type;
        if (work.type == ROBOT_ESPNOW_MSG_CAL) {
            s_cal_done_sent = false;
            s_last_placed = false;
        }
        s_workflow_callback(work.type, work.position, work.color);
    } else if (base.version == ROBOT_ESPNOW_WORKFLOW_VERSION) {
        ESP_LOGW(TAG, "Dropped v2 frame: unsupported feeder command or invalid length");
    }
}

esp_err_t espnow_master_init(void)
{
    esp_err_t err = esp_netif_init(); if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    err = esp_event_loop_create_default(); if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), "ESPNOW", "wifi init");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), "ESPNOW", "storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), "ESPNOW", "mode");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), "ESPNOW", "start");
    ESP_RETURN_ON_ERROR(esp_wifi_set_channel(ROBOT_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE), "ESPNOW", "channel");
    ESP_RETURN_ON_ERROR(esp_now_init(), "ESPNOW", "init");
    s_events = xEventGroupCreate(); if (!s_events) return ESP_ERR_NO_MEM;
    ESP_RETURN_ON_ERROR(esp_now_register_recv_cb(receive_callback), "ESPNOW", "recv cb");
    esp_now_peer_info_t peer = {0}; memcpy(peer.peer_addr, BROADCAST_MAC, ESP_NOW_ETH_ALEN); peer.ifidx=WIFI_IF_STA; peer.channel=ROBOT_ESPNOW_CHANNEL;
    ESP_RETURN_ON_ERROR(esp_now_add_peer(&peer), "ESPNOW", "broadcast peer");
    uint8_t mac[ESP_NOW_ETH_ALEN];
    ESP_RETURN_ON_ERROR(esp_wifi_get_mac(WIFI_IF_STA, mac), TAG, "get MAC");
    ESP_LOGI(TAG, "Ready: STA MAC=" MACSTR ", channel=%u, workflow=v2/10 bytes",
             MAC2STR(mac), ROBOT_ESPNOW_CHANNEL);
    return ESP_OK;
}
void espnow_master_set_workflow_callback(espnow_workflow_callback_t callback) { s_workflow_callback = callback; }

static esp_err_t wait_delay(uint32_t ms, volatile bool *stop) { for (uint32_t e=0;e<ms;e+=100) { if (stop && *stop) return ESP_ERR_INVALID_STATE; vTaskDelay(pdMS_TO_TICKS((ms-e)>100?100:ms-e)); } return ESP_OK; }
static esp_err_t send_v1_wait(uint8_t type, uint8_t ack, uint32_t delay, volatile bool *stop)
{
    if (!s_events) return ESP_ERR_INVALID_STATE;
    robot_espnow_packet_t p={.magic=ROBOT_ESPNOW_MAGIC,.version=1,.type=type,.sequence=++s_next_sequence}; s_waiting_sequence=p.sequence; s_waiting_ack_type=ack;
    xEventGroupClearBits(s_events, ACK_RECEIVED_BIT);
    for (unsigned i=0;i<ROBOT_ESPNOW_SEND_RETRIES;i++) {
        if (stop && *stop) return ESP_ERR_INVALID_STATE;
        if (esp_now_send(BROADCAST_MAC,(uint8_t*)&p,sizeof(p)) != ESP_OK) continue;
        if (xEventGroupWaitBits(s_events,ACK_RECEIVED_BIT,pdTRUE,pdFALSE,pdMS_TO_TICKS(ROBOT_ESPNOW_ACK_TIMEOUT_MS)) & ACK_RECEIVED_BIT) return wait_delay(delay,stop);
    } return ESP_ERR_TIMEOUT;
}
esp_err_t espnow_master_servo_grab(volatile bool *stop) { return send_v1_wait(ROBOT_ESPNOW_CMD_SERVO_GRAB,ROBOT_ESPNOW_ACK_SERVO_GRAB,ROBOT_ESPNOW_RESPONSE_TIME_MS,stop); }
esp_err_t espnow_master_servo_release(volatile bool *stop) { return send_v1_wait(ROBOT_ESPNOW_CMD_SERVO_RELEASE,ROBOT_ESPNOW_ACK_SERVO_RELEASE,0,stop); }
static esp_err_t send_workflow(uint8_t type,uint8_t position,uint8_t color) { robot_espnow_workflow_packet_t p={.magic=ROBOT_ESPNOW_MAGIC,.version=2,.type=type,.sequence=++s_next_sequence,.position=position,.color=color}; return esp_now_send(BROADCAST_MAC,(uint8_t*)&p,sizeof(p)); }
esp_err_t espnow_master_send_cal_done(void) { esp_err_t err=send_workflow(ROBOT_ESPNOW_MSG_CAL_DONE,ROBOT_ESPNOW_FEEDER_ROLE,0); if (err==ESP_OK) s_cal_done_sent=true; return err; }
esp_err_t espnow_master_send_placed(uint8_t position,uint8_t color) { esp_err_t err=send_workflow(ROBOT_ESPNOW_MSG_PLACED,position,color); if (err==ESP_OK) { s_last_placed=true; s_last_position=position; s_last_color=color; } return err; }
