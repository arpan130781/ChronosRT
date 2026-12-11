#include "chronos/cosim/rtl_register_map.hpp"

#include <algorithm>
#include <cmath>

namespace chronos::cosim::reg {

std::uint16_t encode_ctrl_reg(bool supervisor_en,
                              bool wdt_en,
                              bool dl_en,
                              bool sw_fault_inject,
                              bool include_magic) noexcept {
    std::uint16_t val = include_magic ? kCtrlMagicKey : 0x0000U;
    if (supervisor_en) {
        val |= (1U << 0);
    }
    if (wdt_en) {
        val |= (1U << 1);
    }
    if (dl_en) {
        val |= (1U << 2);
    }
    if (sw_fault_inject) {
        val |= (1U << 3);
    }
    return val;
}

std::uint16_t encode_cmd_ctrl(bool wdt_kick,
                              bool task_start,
                              bool task_done,
                              bool fault_clear,
                              bool soft_reset,
                              std::uint8_t task_job_id) noexcept {
    std::uint16_t val =
        static_cast<std::uint16_t>(static_cast<unsigned>(task_job_id) << 8U);
    if (wdt_kick) {
        val |= (1U << 0);
    }
    if (task_start) {
        val |= (1U << 1);
    }
    if (task_done) {
        val |= (1U << 2);
    }
    if (fault_clear) {
        val |= (1U << 3);
    }
    if (soft_reset) {
        val |= (1U << 4);
    }
    return val;
}

DecodedStatusReg decode_status_reg(std::uint16_t raw) noexcept {
    DecodedStatusReg out;
    out.state = static_cast<models::SafetyState>(raw & 0x03U);
    out.override_active = ((raw >> 2) & 0x01U) != 0U;
    out.temp_warn_live = ((raw >> 3) & 0x01U) != 0U;
    out.temp_crit_live = ((raw >> 4) & 0x01U) != 0U;
    out.sensor_invalid_live = ((raw >> 5) & 0x01U) != 0U;
    out.wdt_expired_live = ((raw >> 6) & 0x01U) != 0U;
    return out;
}

std::int16_t float_c_to_q8_8(double temp_c) noexcept {
    if (!std::isfinite(temp_c)) {
        return kInvalidTempQ8_8;
    }
    const double scaled = std::round(temp_c * 256.0);
    const double clamped = std::clamp(scaled, -32767.0, 32767.0); // Reserve -32768 (0x8000) as invalid sentinel
    return static_cast<std::int16_t>(clamped);
}

double q8_8_to_float_c(std::int16_t q8_8) noexcept {
    return static_cast<double>(q8_8) / 256.0;
}

std::uint32_t encode_spi_frame24(bool write,
                                 std::uint8_t addr,
                                 std::uint16_t wdata) noexcept {
    return (static_cast<std::uint32_t>(write ? 1U : 0U) << 23) |
           (static_cast<std::uint32_t>(addr & 0x7FU) << 16) |
           static_cast<std::uint32_t>(wdata);
}

} // namespace chronos::cosim::reg
