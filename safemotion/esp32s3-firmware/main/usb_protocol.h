#pragma once

#include "esp_err.h"

esp_err_t usb_protocol_init(void);
void      usb_protocol_task(void *arg); // Runs on Core 0
