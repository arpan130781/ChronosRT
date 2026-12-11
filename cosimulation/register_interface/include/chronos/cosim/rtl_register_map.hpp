#ifndef CHRONOS_COSIM_RTL_REGISTER_MAP_HPP
#define CHRONOS_COSIM_RTL_REGISTER_MAP_HPP

#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>

namespace chronos::cosim::reg {

inline constexpr std::uint8_t kAddrCtrlReg      = 0x00U;
inline constexpr std::uint8_t kAddrCmdCtrl      = 0x04U;
inline constexpr std::uint8_t kAddrTempIn       = 0x08U;
inline constexpr std::uint8_t kAddrReqDuty      = 0x0CU;
inline constexpr std::uint8_t kAddrEffDuty      = 0x10U;
inline constexpr std::uint8_t kAddrWarnThresh   = 0x14U;
inline constexpr std::uint8_t kAddrCritThresh   = 0x18U;
inline constexpr std::uint8_t kAddrSafeDuty     = 0x1CU;
inline constexpr std::uint8_t kAddrWdtTimeout   = 0x20U;
inline constexpr std::uint8_t kAddrDlLimit      = 0x24U;
inline constexpr std::uint8_t kAddrStatus       = 0x28U;
inline constexpr std::uint8_t kAddrFaultFlags   = 0x2CU;
inline constexpr std::uint8_t kAddrDiagWdtCnt   = 0x30U;
inline constexpr std::uint8_t kAddrDiagOvfErr   = 0x34U;
inline constexpr std::uint8_t kAddrHeartbeatAge = 0x38U;
inline constexpr std::uint8_t kAddrIdVersion    = 0x3CU;

inline constexpr std::uint16_t kCtrlMagicKey     = 0xA500U;
inline constexpr std::uint16_t kExpectedIdVer    = 0x4301U;
inline constexpr std::uint16_t kInvalidAddrRsp   = 0xDEADU;
inline constexpr std::int16_t  kInvalidTempQ8_8  = static_cast<std::int16_t>(0x8000);

[[nodiscard]] std::uint16_t encode_ctrl_reg(bool supervisor_en,
                                            bool wdt_en,
                                            bool dl_en,
                                            bool sw_fault_inject,
                                            bool include_magic = true) noexcept;

[[nodiscard]] std::uint16_t encode_cmd_ctrl(bool wdt_kick,
                                            bool task_start,
                                            bool task_done,
                                            bool fault_clear,
                                            bool soft_reset,
                                            std::uint8_t task_job_id = 0U) noexcept;

struct DecodedStatusReg {
    models::SafetyState state = models::SafetyState::Initialize;
    bool override_active = true;
    bool temp_warn_live = false;
    bool temp_crit_live = false;
    bool sensor_invalid_live = false;
    bool wdt_expired_live = false;
};

[[nodiscard]] DecodedStatusReg decode_status_reg(std::uint16_t raw) noexcept;

[[nodiscard]] std::int16_t float_c_to_q8_8(double temp_c) noexcept;
[[nodiscard]] double q8_8_to_float_c(std::int16_t q8_8) noexcept;

[[nodiscard]] std::uint32_t encode_spi_frame24(bool write,
                                               std::uint8_t addr,
                                               std::uint16_t wdata) noexcept;

} // namespace chronos::cosim::reg

#endif // CHRONOS_COSIM_RTL_REGISTER_MAP_HPP
