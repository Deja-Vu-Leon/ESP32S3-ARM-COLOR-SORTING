#include "ble_console.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "esp_console.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define BLE_COMMAND_MAX_LEN 255U
#define BLE_RESPONSE_DELAY_MS 10000U

static const char *TAG = "BLE_CONSOLE";
static const char *DEVICE_NAME = "ESP32S3-ROBOT";

/* 7d9a1001-3f4b-4f6d-9a75-4fd4c98a0001 */
static const ble_uuid128_t SERVICE_UUID =
    BLE_UUID128_INIT(0x01, 0x00, 0x8a, 0xc9, 0xd4, 0x4f, 0x75, 0x9a,
                     0x6d, 0x4f, 0x4b, 0x3f, 0x01, 0x10, 0x9a, 0x7d);
/* 7d9a1002-3f4b-4f6d-9a75-4fd4c98a0001: write command */
static const ble_uuid128_t COMMAND_UUID =
    BLE_UUID128_INIT(0x01, 0x00, 0x8a, 0xc9, 0xd4, 0x4f, 0x75, 0x9a,
                     0x6d, 0x4f, 0x4b, 0x3f, 0x02, 0x10, 0x9a, 0x7d);
/* 7d9a1003-3f4b-4f6d-9a75-4fd4c98a0001: read/notify result */
static const ble_uuid128_t RESPONSE_UUID =
    BLE_UUID128_INIT(0x01, 0x00, 0x8a, 0xc9, 0xd4, 0x4f, 0x75, 0x9a,
                     0x6d, 0x4f, 0x4b, 0x3f, 0x03, 0x10, 0x9a, 0x7d);

typedef struct {
    char text[BLE_COMMAND_MAX_LEN + 1U];
} ble_command_t;

typedef struct {
    char text[BLE_COMMAND_MAX_LEN + 1U];
    TickType_t due_tick;
} ble_response_t;

static QueueHandle_t s_command_queue;
static QueueHandle_t s_response_queue;
static uint8_t s_own_addr_type;
static uint16_t s_connection_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_response_handle;
static bool s_response_subscribed;
static char s_response[BLE_COMMAND_MAX_LEN + 1U] = "READY";

static void advertise(void);

static void set_response(const char *text)
{
    strlcpy(s_response, text, sizeof(s_response));
    if (s_response_subscribed && s_connection_handle != BLE_HS_CONN_HANDLE_NONE) {
        struct os_mbuf *om = ble_hs_mbuf_from_flat(s_response, strlen(s_response));
        if (om != NULL) {
            int rc = ble_gatts_notify_custom(s_connection_handle, s_response_handle, om);
            if (rc != 0) {
                ESP_LOGW(TAG, "BLE response notify failed: %d", rc);
            }
        }
    }
}

static int gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return os_mbuf_append(ctxt->om, s_response, strlen(s_response)) == 0
            ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const uint16_t length = OS_MBUF_PKTLEN(ctxt->om);
    if (length == 0 || length > BLE_COMMAND_MAX_LEN) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    ble_command_t command = {0};
    if (os_mbuf_copydata(ctxt->om, 0, length, command.text) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    size_t command_len = length;
    while (command_len > 0 &&
           (command.text[command_len - 1] == '\r' ||
            command.text[command_len - 1] == '\n')) {
        command.text[--command_len] = '\0';
    }
    if (command.text[0] == '\0') {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (xQueueSend(s_command_queue, &command, 0) != pdTRUE) {
        set_response("ERROR: command queue full");
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return 0;
}

static const struct ble_gatt_svc_def SERVICES[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &SERVICE_UUID.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &COMMAND_UUID.u,
                .access_cb = gatt_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &RESPONSE_UUID.u,
                .access_cb = gatt_access,
                .val_handle = &s_response_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {0}
        },
    },
    {0}
};

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_connection_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "Phone connected");
        } else {
            advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        s_connection_handle = BLE_HS_CONN_HANDLE_NONE;
        s_response_subscribed = false;
        ESP_LOGI(TAG, "Phone disconnected");
        advertise();
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_response_handle) {
            s_response_subscribed = event->subscribe.cur_notify != 0;
        }
        return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;
    default:
        return 0;
    }
}

static void advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Set advertising fields failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &params, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Start advertising failed: %d", rc);
    }
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    assert(rc == 0);
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    assert(rc == 0);
    ESP_LOGI(TAG, "Advertising as %s", DEVICE_NAME);
    advertise();
}

static void host_task(void *argument)
{
    (void)argument;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void command_task(void *argument)
{
    (void)argument;
    ble_command_t command;
    while (xQueueReceive(s_command_queue, &command, portMAX_DELAY) == pdTRUE) {
        ESP_LOGI(TAG, "Phone command: %s", command.text);
        int command_result = 0;
        esp_err_t err = esp_console_run(command.text, &command_result);
        char response[BLE_COMMAND_MAX_LEN + 1U];
        if (err == ESP_ERR_NOT_FOUND) {
            snprintf(response, sizeof(response), "ERROR: unknown command");
        } else if (err != ESP_OK) {
            snprintf(response, sizeof(response), "ERROR parser: %s", esp_err_to_name(err));
        } else if (command_result != 0) {
            snprintf(response, sizeof(response), "ERROR: command result=%d", command_result);
        } else {
            snprintf(response, sizeof(response), "OK");
        }
        ble_response_t delayed_response = {
            .due_tick = xTaskGetTickCount() + pdMS_TO_TICKS(BLE_RESPONSE_DELAY_MS),
        };
        strlcpy(delayed_response.text, response, sizeof(delayed_response.text));
        if (xQueueSend(s_response_queue, &delayed_response, 0) != pdTRUE) {
            ESP_LOGW(TAG, "BLE response queue full, response dropped");
        } else {
            ESP_LOGI(TAG, "BLE response scheduled after %u ms",
                     BLE_RESPONSE_DELAY_MS);
        }
    }
    vTaskDelete(NULL);
}

static void response_task(void *argument)
{
    (void)argument;
    ble_response_t response;
    while (xQueueReceive(s_response_queue, &response, portMAX_DELAY) == pdTRUE) {
        const TickType_t now = xTaskGetTickCount();
        const int32_t ticks_remaining = (int32_t)(response.due_tick - now);
        if (ticks_remaining > 0) {
            vTaskDelay((TickType_t)ticks_remaining);
        }
        set_response(response.text);
    }
    vTaskDelete(NULL);
}

esp_err_t ble_console_init(void)
{
    s_command_queue = xQueueCreate(8, sizeof(ble_command_t));
    s_response_queue = xQueueCreate(8, sizeof(ble_response_t));
    if (s_command_queue == NULL || s_response_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(command_task, "ble_commands", 4096, NULL, 4, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(response_task, "ble_responses", 3072, NULL, 3, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        return err;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_gatts_count_cfg(SERVICES);
    if (rc == 0) rc = ble_gatts_add_svcs(SERVICES);
    if (rc == 0) rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    if (rc != 0) {
        return ESP_FAIL;
    }
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

void ble_console_notify_log(const char *text)
{
    if (text != NULL) set_response(text);
}
