#pragma once

#include <stddef.h>
#include <stdint.h>

using i2c_master_bus_handle_t = void*;
using i2c_master_dev_handle_t = void*;
constexpr int ESP_OK = 0;

int i2c_master_probe(i2c_master_bus_handle_t, uint16_t, int);
int i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t*, size_t,
                                uint8_t*, size_t, int);
int i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t*, size_t, int);
