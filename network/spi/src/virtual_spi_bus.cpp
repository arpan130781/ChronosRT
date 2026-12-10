#include "chronos/network/virtual_spi_bus.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chronos::network {

VirtualSpiBus::VirtualSpiBus(SpiBusConfig cfg) : cfg_(cfg) {
    if (cfg_.sclk_hz == 0U) {
        throw std::invalid_argument("sclk_hz must be positive");
    }
    if (cfg_.cs_setup_ns < 0 || cfg_.cs_hold_ns < 0) {
        throw std::invalid_argument("SPI CS setup/hold delays must be non-negative");
    }
    reset();
}

void VirtualSpiBus::reset() {
    ctrl_reg_ = 0x0001U;
    temp_reg_ = 0x1900;
    req_duty_reg_ = 0U;
    warn_thresh_reg_ = 0x2D00;
    crit_thresh_reg_ = 0x3700;
    safe_duty_reg_ = 1000U;
    wdt_timeout_ms_ = 250U;
    dl_limit_ms_ = 50U;
    bus_err_count_ = 0U;
    bus_err_sticky_ = false;
}

core::SimTimeNs VirtualSpiBus::frame_duration_ns() const noexcept {
    // 24 bits * (1e9 / sclk_hz) + CS setup + CS hold
    const double bits_ns = (24.0 * 1'000'000'000.0) / static_cast<double>(cfg_.sclk_hz);
    return cfg_.cs_setup_ns + cfg_.cs_hold_ns + static_cast<core::SimTimeNs>(std::llround(bits_ns));
}

SpiTransactionResult VirtualSpiBus::transact(bool write,
                                             std::uint8_t addr,
                                             std::uint16_t wdata,
                                             core::SimTimeNs now_ns,
                                             models::SafetySupervisorRef& target_safety) {
    SpiTransactionResult res;
    res.write = write;
    res.addr = static_cast<std::uint8_t>(addr & 0x7FU);
    res.wdata = wdata;
    res.duration_ns = frame_duration_ns();

    const core::SimTimeNs done_ns = now_ns + res.duration_ns;
    models::SafetyInputs in;
    in.current_time_s = core::ns_to_seconds(done_ns);
    in.temp_q8_8 = temp_reg_;
    in.sensor_valid = true;
    in.requested_duty_per_mille = req_duty_reg_;
    in.sw_fault_inject = (ctrl_reg_ & (1U << 3)) != 0U;

    const auto& st = target_safety.status();
    res.status_echo = static_cast<std::uint8_t>(0xA0U | static_cast<std::uint8_t>(st.state));

    if (!write) {
        switch (res.addr) {
        case 0x00U:
            res.rdata = ctrl_reg_;
            break;
        case 0x08U:
            res.rdata = static_cast<std::uint16_t>(temp_reg_);
            break;
        case 0x0CU:
            res.rdata = req_duty_reg_;
            break;
        case 0x10U:
            res.rdata = st.effective_duty_per_mille;
            break;
        case 0x14U:
            res.rdata = static_cast<std::uint16_t>(warn_thresh_reg_);
            break;
        case 0x18U:
            res.rdata = static_cast<std::uint16_t>(crit_thresh_reg_);
            break;
        case 0x1CU:
            res.rdata = safe_duty_reg_;
            break;
        case 0x20U:
            res.rdata = wdt_timeout_ms_;
            break;
        case 0x24U:
            res.rdata = dl_limit_ms_;
            break;
        case 0x28U: {
            std::uint16_t sreg = static_cast<std::uint16_t>(st.state) & 0x3U;
            if (st.override_active) {
                sreg |= (1U << 2);
            }
            if (st.temp_warn_live) {
                sreg |= (1U << 3);
            }
            if (st.temp_crit_live) {
                sreg |= (1U << 4);
            }
            if (st.sensor_invalid_live) {
                sreg |= (1U << 5);
            }
            if (st.wdt_expired_live) {
                sreg |= (1U << 6);
            }
            res.rdata = sreg;
            break;
        }
        case 0x2CU:
            res.rdata = static_cast<std::uint16_t>(
                st.latched_faults | (bus_err_sticky_ ? models::FaultFlagBit::kBusErr : 0U));
            break;
        case 0x30U:
            res.rdata = st.watchdog_timeout_count;
            break;
        case 0x34U:
            res.rdata = static_cast<std::uint16_t>(
                (std::min<std::uint16_t>(bus_err_count_, 0xFFU)) |
                (std::min<std::uint16_t>(st.override_activation_count, 0xFFU) << 8));
            break;
        case 0x3CU:
            res.rdata = 0x4301U;
            break;
        default:
            res.valid_addr = false;
            res.rdata = 0xDEADU;
            ++bus_err_count_;
            bus_err_sticky_ = true;
            break;
        }
        return res;
    }

    // Write transaction
    bool trigger_eval = false;
    switch (res.addr) {
    case 0x00U:
        ctrl_reg_ = wdata;
        in.sw_fault_inject = (ctrl_reg_ & (1U << 3)) != 0U;
        trigger_eval = true;
        break;
    case 0x04U:
        if (((ctrl_reg_ >> 8U) & 0xFFU) == 0xA5U) {
            in.heartbeat_kick = (wdata & (1U << 0)) != 0U;
            in.task_start = (wdata & (1U << 1)) != 0U;
            in.task_done = (wdata & (1U << 2)) != 0U;
            in.clear_faults = (wdata & (1U << 3)) != 0U;
            in.soft_reset = (wdata & (1U << 4)) != 0U;
            if (in.clear_faults) {
                bus_err_sticky_ = false;
            }
            trigger_eval = true;
        }
        break;
    case 0x08U:
        temp_reg_ = static_cast<std::int16_t>(wdata);
        in.temp_q8_8 = temp_reg_;
        trigger_eval = true;
        break;
    case 0x0CU:
        req_duty_reg_ = std::min<std::uint16_t>(wdata, 1000U);
        in.requested_duty_per_mille = req_duty_reg_;
        trigger_eval = true;
        break;
    case 0x2CU:
        // W1C on BUS_ERR
        if ((wdata & models::FaultFlagBit::kBusErr) != 0U) {
            bus_err_sticky_ = false;
        }
        break;
    default:
        res.valid_addr = false;
        ++bus_err_count_;
        bus_err_sticky_ = true;
        break;
    }

    if (trigger_eval) {
        target_safety.evaluate(in);
    }
    return res;
}

} // namespace chronos::network
