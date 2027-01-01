#include <zephyr/drivers/can/can_fake.h>
#include <zephyr/ztest.h>
#include "util/algorithms/Time.h"
#include "util/communications/CANHandler.h"

DEFINE_FFF_GLOBALS // Does some BS to initalize the FakeFunctionFramework (FFF)

namespace {
const device *const fake = DEVICE_DT_GET(DT_NODELABEL(fake_can));
const device *const loopback = DEVICE_DT_GET(DT_NODELABEL(can_loopback0));
can_frame sent;

void resetFakes(void *)
{
    RESET_FAKE(fake_can_add_rx_filter);
    RESET_FAKE(fake_can_remove_rx_filter);
    RESET_FAKE(fake_can_start);
    RESET_FAKE(fake_can_send);
    FFF_RESET_HISTORY();
}

int captureSend(const device *dev, const can_frame *frame, k_timeout_t,
                can_tx_callback_t complete, void *context)
{
    // rawSend owns the frame on its stack. Copy it before signalling completion.
    sent = *frame;
    complete(dev, 0, context);
    return 0;
}
} // namespace

ZTEST_SUITE(can_fake, nullptr, nullptr, resetFakes, nullptr, nullptr);

ZTEST(can_fake, test_filter_removed_on_destruction)
{
    fake_can_add_rx_filter_fake.return_val = 7;
    {
        CANHandler handler(fake);
        zassert_ok(handler.init());
        zassert_equal(fake_can_start_fake.call_count, 1);
        zassert_equal(fake_can_remove_rx_filter_fake.call_count, 0);
    }
    zassert_equal(fake_can_remove_rx_filter_fake.call_count, 1);
    zassert_equal(fake_can_remove_rx_filter_fake.arg1_val, 7);
}

ZTEST(can_fake, test_filter_failure_prevents_start)
{
    fake_can_add_rx_filter_fake.return_val = -ENOSPC;
    CANHandler handler(fake);
    zassert_equal(handler.init(), -ENOSPC);
    zassert_equal(fake_can_start_fake.call_count, 0);
}

ZTEST(can_fake, test_raw_send_preserves_frame)
{
    CANHandler handler(fake);
    zassert_ok(handler.init());
    fake_can_send_fake.custom_fake = captureSend;
    const uint8_t bytes[] = {0x03, 0xe8, 0xfe, 0x0c, 0x00, 0x00, 0x07, 0xd0};
    zassert_true(handler.rawSend(0x200, bytes));
    zassert_equal(fake_can_send_fake.call_count, 1);
    zassert_equal(fake_can_send_fake.arg0_val, fake);
    zassert_equal(sent.id, 0x200);
    zassert_equal(sent.flags, 0);
    zassert_equal(sent.dlc, sizeof(bytes));
    zassert_mem_equal(sent.data, bytes, sizeof(bytes));
}

ZTEST(can_fake, test_send_failure)
{
    CANHandler handler(fake);
    zassert_ok(handler.init());
    fake_can_send_fake.return_val = -EIO;
    const uint8_t bytes[8] = {};
    zassert_false(handler.rawSend(0x200, bytes));
    zassert_equal(fake_can_send_fake.call_count, 1);
}

ZTEST(can_fake, test_single_read_drains_pending_feedback)
{
    CANHandler handler(fake);
    zassert_ok(handler.init());
    std::vector<uint8_t> received;
    handler.registerCallback(0x201, [&](const can_frame *frame) {
        received.push_back(frame->data[0]);
    });

    // Inject through the RX callback Zephyr registered for the handler's queue.
    auto receive = fake_can_add_rx_filter_fake.arg1_val;
    zassert_not_null(receive);
    can_frame feedback{};
    feedback.id = 0x201;
    feedback.dlc = 8;
    for (uint8_t sample : {1, 2, 3}) {
        feedback.data[0] = sample;
        receive(fake, &feedback, fake_can_add_rx_filter_fake.arg2_val);
    }
    zassert_true(received.empty());
    handler.readAllCan();
    zassert_equal(received.size(), 3);
    zassert_equal(received[0], 1);
    zassert_equal(received[1], 2);
    zassert_equal(received[2], 3);
    handler.readAllCan();
    zassert_equal(received.size(), 3);
}

ZTEST_SUITE(can_sim, nullptr, nullptr, nullptr, nullptr, nullptr);

ZTEST(can_sim, test_loopback_routes_queued_frames)
{
    zassert_true(device_is_ready(loopback));
    zassert_ok(can_set_mode(loopback, CAN_MODE_LOOPBACK));
    CANHandler handler(loopback);
    zassert_ok(handler.init());

    int exactHits = 0;
    can_frame exact{};
    std::vector<uint32_t> ids;
    handler.registerCallback(0x202, [&](const can_frame *frame) {
        ++exactHits;
        exact = *frame;
    });
    handler.registerCallback(0x201, 0x203, [&](const can_frame *frame) {
        ids.push_back(frame->id);
    });

    // Queue both range endpoints, an overlapping exact match and two nonmatches.
    for (uint32_t id : {0x200, 0x201, 0x202, 0x204, 0x203}) {
        const uint8_t data[] = {0xaa, static_cast<uint8_t>(id)};
        zassert_true(handler.rawSend(id, data, sizeof(data)));
    }
    zassert_equal(exactHits, 0);
    zassert_true(ids.empty());

    // Loopback signals TX completion before it delivers the frame to RX.
    const auto deadline = Time::now() + Time::Milliseconds{100};
    do {
        handler.readAllCan();
        if (ids.size() >= 3) {
            break;
        }
        k_sleep(K_TICKS(1));
    } while (Time::now() < deadline);
    handler.readAllCan();
    zassert_ok(can_stop(loopback));

    zassert_equal(ids.size(), 3);
    zassert_equal(ids[0], 0x201);
    zassert_equal(ids[1], 0x202);
    zassert_equal(ids[2], 0x203);
    zassert_equal(exactHits, 1);
    zassert_equal(exact.id, 0x202);
    zassert_equal(exact.dlc, 2);
    zassert_equal(exact.data[0], 0xaa);
    zassert_equal(exact.data[1], 0x02);
}

ZTEST(can_sim, test_chrono_tracks_kernel_sleep)
{
    const auto start = Time::now();
    k_sleep(K_MSEC(500));
    const auto elapsed = Time::now() - start;
    zassert_true(elapsed >= Time::Milliseconds{500});
    zassert_true(elapsed <= Time::Milliseconds{500} +
                 Time::Microseconds{k_ticks_to_us_ceil64(2)});
}
