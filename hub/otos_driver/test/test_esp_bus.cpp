#include "otos_esp_idf_bus.hpp"

namespace {
int reads = 0;
}

int i2c_master_probe(i2c_master_bus_handle_t, uint16_t, int) { return ESP_OK; }

int i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t*, size_t,
                                uint8_t*, size_t, int) {
    ++reads;
    return ESP_OK;
}

int i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t*, size_t, int) {
    return ESP_OK;
}

int main() {
    OtosEspIdfBus bus(nullptr, nullptr);
    if (bus.read(0x20, nullptr, 0) || reads != 0) return 1;
    uint8_t byte = 0;
    return bus.read(0x20, &byte, 1) && reads == 1 ? 0 : 1;
}
