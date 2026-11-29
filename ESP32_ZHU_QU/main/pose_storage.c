#include "pose_storage.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"

#define STORAGE_NAMESPACE "robot"
#define STORAGE_KEY       "poses"
#define STORAGE_MAGIC     0x524F424FU  /* 'ROBO' */
#define STORAGE_VERSION   4U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t pose_count;
    robot_pose_t poses[POSE_COUNT];
    uint32_t checksum;
} stored_pose_blob_t;

static uint32_t checksum_fnv1a(const void *data, size_t length)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t hash = 2166136261U;
    for (size_t i = 0; i < length; ++i) {
        hash ^= bytes[i];
        hash *= 16777619U;
    }
    return hash;
}

esp_err_t pose_storage_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

esp_err_t pose_storage_load(robot_pose_t poses[POSE_COUNT])
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }

    stored_pose_blob_t blob = {0};
    size_t size = sizeof(blob);
    err = nvs_get_blob(handle, STORAGE_KEY, &blob, &size);
    nvs_close(handle);

    if (err != ESP_OK) {
        return err;
    }
    if (size != sizeof(blob) || blob.magic != STORAGE_MAGIC ||
        blob.version != STORAGE_VERSION || blob.pose_count != POSE_COUNT) {
        return ESP_ERR_INVALID_VERSION;
    }

    const uint32_t expected = checksum_fnv1a(&blob, offsetof(stored_pose_blob_t, checksum));
    if (blob.checksum != expected) {
        return ESP_ERR_INVALID_CRC;
    }

    memcpy(poses, blob.poses, sizeof(blob.poses));
    return ESP_OK;
}

esp_err_t pose_storage_save(const robot_pose_t poses[POSE_COUNT])
{
    stored_pose_blob_t blob = {
        .magic = STORAGE_MAGIC,
        .version = STORAGE_VERSION,
        .pose_count = POSE_COUNT,
    };
    memcpy(blob.poses, poses, sizeof(blob.poses));
    blob.checksum = checksum_fnv1a(&blob, offsetof(stored_pose_blob_t, checksum));

    nvs_handle_t handle;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_blob(handle, STORAGE_KEY, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t pose_storage_erase(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_erase_key(handle, STORAGE_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}
