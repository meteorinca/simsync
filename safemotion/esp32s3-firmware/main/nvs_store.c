#include "nvs_store.h"

#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "nvs_store";
static const char *NS  = "safemotion";

esp_err_t nvs_store_init(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

bool nvs_store_load(sm_motor_cfg_t cfgs[SAFEMOTION_NUM_MOTORS], uint8_t *dof_mode) {
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }

    size_t sz = sizeof(sm_motor_cfg_t) * SAFEMOTION_NUM_MOTORS;
    esp_err_t err = nvs_get_blob(h, "motors_v1", cfgs, &sz);
    uint8_t dof = 2;
    if (nvs_get_u8(h, "dof_mode", &dof) == ESP_OK && (dof == 2 || dof == 3)) {
        *dof_mode = dof;
    }
    nvs_close(h);

    if (err == ESP_OK && sz == sizeof(sm_motor_cfg_t) * SAFEMOTION_NUM_MOTORS) {
        ESP_LOGI(TAG, "Loaded calibrated motor profiles from NVS (dof=%u)", *dof_mode);
        return true;
    }
    return false;
}

esp_err_t nvs_store_save(const sm_motor_cfg_t cfgs[SAFEMOTION_NUM_MOTORS], uint8_t dof_mode) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, "motors_v1", cfgs, sizeof(sm_motor_cfg_t) * SAFEMOTION_NUM_MOTORS);
    if (err == ESP_OK) err = nvs_set_u8(h, "dof_mode", dof_mode);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "Saved motor profiles to NVS (err=%d)", err);
    return err;
}
