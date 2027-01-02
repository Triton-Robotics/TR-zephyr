#pragma once

#include <vector>
#include <zephyr/drivers/can.h>

namespace FakeCAN {
struct Transmission {
    const device *dev;
    can_frame frame;
};

// Reinstall the hooks after Zephyr's per-test FFF reset. Live handlers keep
// their RX registrations until can_remove_rx_filter() is called.
void before(void *);
void clearTransmissions();
const std::vector<Transmission> &transmissions();

// Invoke matching RX filters. The application still owns queue draining.
void enqueue(const device *dev, can_frame frame);
} // namespace FakeCAN
