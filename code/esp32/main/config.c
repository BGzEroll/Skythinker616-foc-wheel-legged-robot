#include "nvs_flash.h"
#include "hub.h"

static nvs_handle_t store;

void config_init(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_open("motors", NVS_READWRITE, &store));
}

void config_load(UID binding[SLOT_COUNT])
{
    size_t size = sizeof(UID) * SLOT_COUNT;
    nvs_get_blob(store, "slots", binding, &size);
}

bool config_save(const UID binding[SLOT_COUNT])
{
    return nvs_set_blob(store, "slots", binding, sizeof(UID) * SLOT_COUNT) == ESP_OK &&
           nvs_commit(store) == ESP_OK;
}
