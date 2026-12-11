#include "chronos/network/virtual_can_bus.hpp"
#include "chronos/network/virtual_spi_bus.hpp"
#include "chronos/network/virtual_uart_channel.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

using Catch::Approx;
using namespace chronos::core;
using namespace chronos::models;
using namespace chronos::network;

TEST_CASE("VirtualCanBus frame duration, priority arbitration, and non-preemption", "[network][can]") {
    CanBusConfig cfg;
    cfg.bitrate_bps = 500'000U;
    cfg.stuffing_model = BitStuffingModel::WorstCaseIso11898;
    VirtualCanBus bus(cfg);

    // DLC=8: 47 + 64 + floor((34+64-1)/4) = 111 + 24 = 135 bits @ 500 kbps = 270,000 ns
    REQUIRE(bus.frame_duration_ns(8U) == 270'000);

    // Enqueue low-priority 0x500 first at t=0 (starts transmitting immediately [0, 270 us])
    CanFrame low{0x500U, 8U};
    REQUIRE(bus.enqueue(low, 0));

    // At t = 50 us, enqueue medium 0x300 and high 0x100 while 0x500 is on the wire
    CanFrame med{0x300U, 8U};
    CanFrame high{0x100U, 8U};
    REQUIRE(bus.enqueue(med, us_to_ns(50)));
    REQUIRE(bus.enqueue(high, us_to_ns(50)));

    // 0x500 finishes non-preemptively at 270 us; then 0x100 wins arbitration [270, 540 us]; then 0x300 [540, 810 us]
    const auto delivered = bus.advance_until(ms_to_ns(1));
    REQUIRE(delivered.size() == 3U);
    REQUIRE(delivered[0].cob_id == 0x500U);
    REQUIRE(delivered[0].deliver_time_ns == us_to_ns(270));
    REQUIRE(delivered[1].cob_id == 0x100U);
    REQUIRE(delivered[1].deliver_time_ns == us_to_ns(540));
    REQUIRE(delivered[2].cob_id == 0x300U);
    REQUIRE(delivered[2].deliver_time_ns == us_to_ns(810));
}

TEST_CASE("VirtualCanBus observed latency obeys Davis et al. (2007) analytical WCRT", "[network][davis]") {
    CanBusConfig cfg;
    cfg.bitrate_bps = 500'000U;
    cfg.stuffing_model = BitStuffingModel::WorstCaseIso11898;

    const std::vector<CanFlowSpec> flows{
        CanFlowSpec{0x100U, 8U, ms_to_ns(5), ms_to_ns(5), 0},
        CanFlowSpec{0x200U, 8U, ms_to_ns(10), ms_to_ns(10), 0},
        CanFlowSpec{0x400U, 8U, ms_to_ns(20), ms_to_ns(20), 0},
        CanFlowSpec{0x600U, 8U, ms_to_ns(50), ms_to_ns(50), 0},
    };
    const auto wcrt = VirtualCanBus::analyze_davis_wcrt(flows, cfg);
    REQUIRE(wcrt.size() == 4U);
    for (const auto& w : wcrt) {
        REQUIRE(w.schedulable);
    }

    VirtualCanBus bus(cfg);
    // Simulate worst-case simultaneous release + lower-priority blocking scenario over 100 ms
    const SimTimeNs horizon_ns = ms_to_ns(100);
    for (SimTimeNs t = 0; t < horizon_ns; t += ms_to_ns(1)) {
        for (const auto& f : flows) {
            if (t % f.period_ns == 0) {
                bus.enqueue(CanFrame{f.cob_id, f.dlc}, t);
            }
        }
    }
    bus.advance_until(horizon_ns + ms_to_ns(5));

    for (const auto& frame : bus.delivered_history()) {
        const SimTimeNs obs_lat = frame.deliver_time_ns - frame.enqueue_time_ns;
        for (const auto& w : wcrt) {
            if (w.cob_id == frame.cob_id) {
                REQUIRE(obs_lat <= w.worst_case_response_ns);
            }
        }
    }
}

TEST_CASE("VirtualSpiBus reads/writes SafetySupervisorRef registers and flags invalid address", "[network][spi]") {
    SafetySupervisorRef safety;
    VirtualSpiBus spi;

    const auto id_res = spi.transact(false, 0x3CU, 0U, 0, safety);
    REQUIRE(id_res.valid_addr);
    REQUIRE(id_res.rdata == 0x4301U);

    // Invalid address -> 0xDEAD & BUS_ERR
    const auto bad_res = spi.transact(false, 0x7EU, 0U, 1000, safety);
    REQUIRE_FALSE(bad_res.valid_addr);
    REQUIRE(bad_res.rdata == 0xDEADU);
    REQUIRE(spi.bus_error_count() == 1U);

    // Magic key 0xA501 + heartbeat kick enters NORMAL and passes REQ_DUTY = 420
    spi.transact(true, 0x00U, 0xA501U, 2000, safety);
    spi.transact(true, 0x04U, 0x0001U, 3000, safety);
    spi.transact(true, 0x0CU, 420U, 4000, safety);
    const auto eff = spi.transact(false, 0x10U, 0U, 5000, safety);
    REQUIRE(eff.rdata == 420U);

    // Write critical temperature 55.0 C (0x3700) -> FAIL_SAFE override to 1000
    spi.transact(true, 0x08U, 0x3700U, 6000, safety);
    const auto eff_safe = spi.transact(false, 0x10U, 0U, 7000, safety);
    REQUIRE(eff_safe.rdata == 1000U);
}

TEST_CASE("VirtualUartChannel computes 8N1 serialization latency and queueing delay", "[network][uart]") {
    VirtualUartChannel uart(UartConfig{115'200U, 10U});
    // 1152 bytes * 10 bits / 115200 bps = 0.1 s = 100 ms
    REQUIRE(uart.serialization_delay_ns(1152U) == ms_to_ns(100));

    const std::string msg(1152U, 'A');
    REQUIRE(uart.transmit(msg, 0) == ms_to_ns(100));
    // Back-to-back frame queued at 20 ms waits until 100 ms -> finishes at 200 ms
    REQUIRE(uart.transmit(msg, ms_to_ns(20)) == ms_to_ns(200));
    REQUIRE(uart.total_bytes_sent() == 2304U);
}

TEST_CASE("VirtualCanBus per-COB counters track drops, deliveries, and reset cleanly", "[network][can]") {
    CanBusConfig cfg;
    cfg.bitrate_bps = 250'000U;
    cfg.max_tx_queue_frames = 2U;
    VirtualCanBus bus(cfg);

    // Enqueue 4 frames simultaneously at t=0: first transmits immediately, 2 queue, 4th drops!
    REQUIRE(bus.enqueue(CanFrame{0x040U, 8U, {}}, 0));
    REQUIRE(bus.enqueue(CanFrame{0x040U, 8U, {}}, 0));
    REQUIRE(bus.enqueue(CanFrame{0x120U, 8U, {}}, 0));
    REQUIRE_FALSE(bus.enqueue(CanFrame{0x120U, 8U, {}}, 0));
    bus.advance_until(ms_to_ns(5));

    const auto st_hi = bus.compute_stats_for_cob(0x040U, ms_to_ns(5));
    const auto st_lo = bus.compute_stats_for_cob(0x120U, ms_to_ns(5));
    REQUIRE(st_hi.enqueued_count == 2U);
    REQUIRE(st_hi.delivered_count == 2U);
    REQUIRE(st_hi.dropped_count == 0U);
    REQUIRE(st_lo.enqueued_count == 2U);
    REQUIRE(st_lo.delivered_count == 1U);
    REQUIRE(st_lo.dropped_count == 1U);
    REQUIRE(st_lo.loss_ratio == Catch::Approx(0.5));

    bus.reset();
    const auto st_after = bus.compute_stats_for_cob(0x120U, ms_to_ns(5));
    REQUIRE(st_after.enqueued_count == 0U);
    REQUIRE(st_after.dropped_count == 0U);
}
