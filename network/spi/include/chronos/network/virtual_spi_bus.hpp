#ifndef CHRONOS_NETWORK_VIRTUAL_SPI_BUS_HPP
#define CHRONOS_NETWORK_VIRTUAL_SPI_BUS_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>

namespace chronos::network {

enum class SpiMode : std::uint8_t {
    Mode0 = 0U, ///< CPOL=0, CPHA=0 (ChronosRT FPGA target mode)
    Mode1 = 1U, ///< CPOL=0, CPHA=1
    Mode2 = 2U, ///< CPOL=1, CPHA=0
    Mode3 = 3U  ///< CPOL=1, CPHA=1
};

struct SpiBusConfig {
    SpiMode mode = SpiMode::Mode0;
    std::uint32_t sclk_hz = 2'000'000U; ///< 2 MHz default virtual SPI clock
    core::SimTimeNs cs_setup_ns = 100;
    core::SimTimeNs cs_hold_ns = 100;
    bool msb_first = true;
};

struct SpiTransactionResult {
    bool write = false;
    std::uint8_t addr = 0U;
    std::uint16_t wdata = 0U;
    std::uint16_t rdata = 0U;
    std::uint8_t status_echo = 0U;
    bool valid_addr = true;
    core::SimTimeNs duration_ns = 0;
};

/**
 * @brief Transaction-level Virtual SPI interface matching the ChronosRT 24-bit register protocol.
 */
class VirtualSpiBus {
  public:
    explicit VirtualSpiBus(SpiBusConfig cfg = SpiBusConfig{});

    void reset();
    [[nodiscard]] core::SimTimeNs frame_duration_ns() const noexcept;

    /// Execute a 24-bit Mode-0 read/write transaction against a SafetySupervisorRef register image.
    SpiTransactionResult transact(bool write,
                                  std::uint8_t addr,
                                  std::uint16_t wdata,
                                  core::SimTimeNs now_ns,
                                  models::SafetySupervisorRef& target_safety);

    [[nodiscard]] const SpiBusConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] std::uint16_t bus_error_count() const noexcept { return bus_err_count_; }
    [[nodiscard]] std::uint16_t latched_ctrl_reg() const noexcept { return ctrl_reg_; }

  private:
    SpiBusConfig cfg_;
    std::uint16_t ctrl_reg_ = 0x0001U;
    std::int16_t temp_reg_ = 0x1900;
    std::uint16_t req_duty_reg_ = 0U;
    std::uint16_t warn_thresh_reg_ = 0x2D00;
    std::uint16_t crit_thresh_reg_ = 0x3700;
    std::uint16_t safe_duty_reg_ = 1000U;
    std::uint16_t wdt_timeout_ms_ = 250U;
    std::uint16_t dl_limit_ms_ = 50U;
    std::uint16_t bus_err_count_ = 0U;
    bool bus_err_sticky_ = false;
};

} // namespace chronos::network

#endif // CHRONOS_NETWORK_VIRTUAL_SPI_BUS_HPP
