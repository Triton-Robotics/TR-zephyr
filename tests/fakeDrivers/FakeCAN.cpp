#include "FakeCAN.h"
#include <zephyr/drivers/can/can_fake.h>
#include <zephyr/ztest.h>

DEFINE_FFF_GLOBALS;

namespace FakeCAN {
namespace {
struct Receiver {
    const device *dev;
    can_rx_callback_t callback;
    void *context;
    can_filter filter;
};

std::vector<Receiver> receivers;
std::vector<Transmission> sent;

int addFilter(const device *dev, can_rx_callback_t callback, void *ctx, const can_filter *filter)
{
    for (size_t i = 0; i < receivers.size(); ++i) {
        if (!receivers[i].dev) {
            receivers[i] = {dev, callback, ctx, *filter};
            return static_cast<int>(i);
        }
    }
    receivers.push_back({dev, callback, ctx, *filter});
    return static_cast<int>(receivers.size() - 1);
}

void removeFilter(const device *dev, int id)
{
    if (id >= 0 && static_cast<size_t>(id) < receivers.size() && receivers[id].dev == dev) {
        receivers[id] = {};
    }
}

int capture(const device *dev, const can_frame *frame, k_timeout_t, can_tx_callback_t done, void *ctx)
{
    // rawSend uses blocking CAN. Copy its stack frame before signalling completion.
    sent.push_back({dev, *frame});
    done(dev, 0, ctx);
    return 0;
}
} // namespace

void before(void *)
{
    FFF_RESET_HISTORY();
    sent.clear();
    fake_can_add_rx_filter_fake.custom_fake = addFilter;
    fake_can_remove_rx_filter_fake.custom_fake = removeFilter;
    fake_can_send_fake.custom_fake = capture;
}

void clearTransmissions()
{
    sent.clear();
}

const std::vector<Transmission> &transmissions()
{
    return sent;
}

void enqueue(const device *dev, can_frame frame)
{
    bool registered = false;
    for (const auto &rx : receivers) {
        if (rx.dev == dev) {
            registered = true;
            if (can_frame_matches_filter(&frame, &rx.filter)) {
                rx.callback(dev, &frame, rx.context);
            }
        }
    }
    zassert_true(registered, "No CAN receiver registered for %s", dev->name);
}
} // namespace FakeCAN
