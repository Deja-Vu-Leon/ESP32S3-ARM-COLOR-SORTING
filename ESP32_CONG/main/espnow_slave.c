#include "espnow_slave.h"

#include <stdbool.h>
#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "espnow_protocol.h"

#define ESPNOW_CHANNEL 1U
#define COMMAND_QUEUE_LENGTH 8U
#define WORKFLOW_QUEUE_LENGTH 8U

static const char *TAG = "ESPNOW_SLAVE";

typedef struct {
    uint8_t source_mac[ESP_NOW_ETH_ALEN];
    claw_espnow_packet_t packet;
} received_command_t;

static QueueHandle_t s_command_queue;
static QueueHandle_t s_workflow_queue;
static claw_wireless_handler_t s_handler;
static workflow_master_event_handler_t s_workflow_handler;
static uint32_t s_workflow_sequence;

static void receive_callback(const esp_now_recv_info_t *info,
                             const uint8_t *data,
                             int data_len)
{
    if (info == NULL || data == NULL) {
        return;
    }

    if (data_len == sizeof(workflow_espnow_packet_t)) {
        workflow_espnow_packet_t event;
        memcpy(&event, data, sizeof(event));
        if (event.magic == CLAW_ESPNOW_MAGIC && event.version == WORKFLOW_ESPNOW_VERSION &&
            (event.type == WORKFLOW_EVT_CAL_DONE ||
             event.type == WORKFLOW_EVT_PICK_DONE ||
             event.type == FEEDER_EVT_PLACED)) {
            xQueueSend(s_workflow_queue, &event, 0);
        }
        return;
    }
    if (data_len != sizeof(claw_espnow_packet_t)) {
        return;
    }

    received_command_t command;
    memcpy(&command.packet, data, sizeof(command.packet));
    if (command.packet.magic != CLAW_ESPNOW_MAGIC ||
        command.packet.version != CLAW_ESPNOW_VERSION ||
        (command.packet.type != CLAW_CMD_OPEN &&
         command.packet.type != CLAW_CMD_CLOSE &&
         command.packet.type != CLAW_CMD_STOP &&
         command.packet.type != CLAW_CMD_SERVO_GRAB &&
         command.packet.type != CLAW_CMD_SERVO_RELEASE)) {
        return;
    }

    memcpy(command.source_mac, info->src_addr, ESP_NOW_ETH_ALEN);
    if (xQueueSend(s_command_queue, &command, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Command queue full, sequence=%lu dropped",
                 (unsigned long)command.packet.sequence);
    }
}

static void workflow_task(void *argument)
{
    (void)argument;
    workflow_espnow_packet_t event;
    while (xQueueReceive(s_workflow_queue, &event, portMAX_DELAY) == pdTRUE) {
        if (s_workflow_handler != NULL) {
            s_workflow_handler(event.type, event.position, event.color);
        }
    }
}

static esp_err_t ensure_master_peer(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
    }

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
    peer.ifidx = WIFI_IF_STA;
    peer.channel = ESPNOW_CHANNEL;
    peer.encrypt = false;
    return esp_now_add_peer(&peer);
}

static void command_task(void *argument)
{
    (void)argument;
    uint8_t last_mac[ESP_NOW_ETH_ALEN] = {0};
    uint32_t last_sequence = 0;
    uint8_t last_type = 0;
    bool have_last = false;
    received_command_t command;

    while (xQueueReceive(s_command_queue, &command, portMAX_DELAY) == pdTRUE) {
        const bool duplicate = have_last &&
            last_sequence == command.packet.sequence &&
            last_type == command.packet.type &&
            memcmp(last_mac, command.source_mac, ESP_NOW_ETH_ALEN) == 0;

        esp_err_t action_result = ESP_OK;
        if (!duplicate) {
            action_result = s_handler(command.packet.type);
            if (action_result == ESP_OK) {
                memcpy(last_mac, command.source_mac, ESP_NOW_ETH_ALEN);
                last_sequence = command.packet.sequence;
                last_type = command.packet.type;
                have_last = true;
            }
        }

        esp_err_t err = ensure_master_peer(command.source_mac);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Cannot add master peer: %s", esp_err_to_name(err));
            continue;
        }

        claw_espnow_packet_t ack = command.packet;
        if (command.packet.type == CLAW_CMD_OPEN) {
            ack.type = CLAW_ACK_OPEN;
        } else if (command.packet.type == CLAW_CMD_CLOSE) {
            ack.type = CLAW_ACK_CLOSE;
        } else if (command.packet.type == CLAW_CMD_STOP) {
            ack.type = CLAW_ACK_STOP;
        } else if (command.packet.type == CLAW_CMD_SERVO_GRAB) {
            ack.type = CLAW_ACK_SERVO_GRAB;
        } else {
            ack.type = CLAW_ACK_SERVO_RELEASE;
        }
        err = esp_now_send(command.source_mac, (const uint8_t *)&ack, sizeof(ack));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ACK send failed: %s", esp_err_to_name(err));
        } else {
            const char *command_name = "SERVO_RELEASE";
            if (command.packet.type == CLAW_CMD_OPEN) {
                command_name = "OPEN";
            } else if (command.packet.type == CLAW_CMD_CLOSE) {
                command_name = "CLOSE";
            } else if (command.packet.type == CLAW_CMD_STOP) {
                command_name = "STOP";
            } else if (command.packet.type == CLAW_CMD_SERVO_GRAB) {
                command_name = "SERVO_GRAB";
            }
            ESP_LOGI(TAG, "%s command ACK, master=" MACSTR ", sequence=%lu%s",
                     command_name,
                     MAC2STR(command.source_mac),
                     (unsigned long)command.packet.sequence,
                     duplicate ? " (duplicate, action skipped)" : "");
        }

        if (action_result != ESP_OK) {
            ESP_LOGE(TAG, "Claw command rejected: %s", esp_err_to_name(action_result));
        }
    }
    vTaskDelete(NULL);
}

esp_err_t espnow_slave_init(claw_wireless_handler_t handler)
{
    if (handler == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_handler = handler;

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif init failed");
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wifi_config), TAG, "Wi-Fi init failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Storage setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "STA mode setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "Wi-Fi start failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE),
                        TAG, "Channel setup failed");
    ESP_RETURN_ON_ERROR(esp_now_init(), TAG, "ESP-NOW init failed");

    s_command_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(received_command_t));
    s_workflow_queue = xQueueCreate(WORKFLOW_QUEUE_LENGTH, sizeof(workflow_espnow_packet_t));
    if (s_command_queue == NULL || s_workflow_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    ESP_RETURN_ON_ERROR(esp_now_register_recv_cb(receive_callback),
                        TAG, "Receive callback registration failed");
    if (xTaskCreate(command_task, "espnow_command", 4096, NULL, 3, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(workflow_task, "espnow_workflow", 3072, NULL, 4, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    uint8_t local_mac[ESP_NOW_ETH_ALEN];
    ESP_RETURN_ON_ERROR(esp_wifi_get_mac(WIFI_IF_STA, local_mac), TAG, "MAC read failed");
    ESP_LOGI(TAG, "Ready, MAC=" MACSTR ", channel=%u",
             MAC2STR(local_mac), ESPNOW_CHANNEL);
    return ESP_OK;
}

void espnow_slave_set_workflow_handler(workflow_master_event_handler_t handler)
{
    s_workflow_handler = handler;
}

esp_err_t espnow_slave_send_workflow(uint8_t type, uint8_t position, uint8_t color)
{
    static const uint8_t broadcast_mac[ESP_NOW_ETH_ALEN] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    ESP_RETURN_ON_ERROR(ensure_master_peer(broadcast_mac), TAG, "add broadcast peer");
    const workflow_espnow_packet_t packet = {
        .magic = CLAW_ESPNOW_MAGIC,
        .version = WORKFLOW_ESPNOW_VERSION,
        .type = type,
        .sequence = ++s_workflow_sequence,
        .position = position,
        .color = color,
    };
    ESP_LOGI(TAG, "TX workflow: type=0x%02X seq=%lu position=%u color=%u length=%u",
             type, (unsigned long)packet.sequence, position, color,
             (unsigned int)sizeof(packet));
    esp_err_t err = esp_now_send(broadcast_mac, (const uint8_t *)&packet, sizeof(packet));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Workflow send enqueue failed: %s", esp_err_to_name(err));
    }
    return err;
}
