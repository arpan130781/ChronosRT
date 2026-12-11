#ifndef CHRONOS_COSIM_VERILATOR_SAFETY_BRIDGE_HPP
#define CHRONOS_COSIM_VERILATOR_SAFETY_BRIDGE_HPP

#include "chronos/cosim/rtl_register_map.hpp"
#include "chronos/cosim/virtual_time_sync.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace chronos::cosim {

struct CoSimConfig {
    CoSimMode mode = CoSimMode::CycleAccurate;
    CoSimBusMode bus_mode = CoSimBusMode::MmioDirect;
    models::SafetyConfig safety_config{};
    std::uint64_t cycle_accurate_clk_hz = 25'000'000ULL;
    std::uint32_t cycle_accurate_tick_div = 25'000U;
    std::uint64_t hybrid_clk_hz = 100'000ULL;
    std::uint32_t hybrid_tick_div = 100U;
    std::uint32_t spi_half_div_cycles = 3U;
    std::string vcd_trace_path; ///< Empty disables VCD dumping for max throughput
};

struct RtlTelemetrySnapshot {
    std::uint64_t rtl_cycles = 0U;
    std::int64_t rtl_time_ns = 0;
    std::int64_t virtual_time_ns = 0;
    std::uint8_t pwm_out = 0U;
    models::SafetyState safety_state = models::SafetyState::Initialize;
    bool override_active = true;
    std::uint16_t eff_duty_per_mille = 1000U;
    std::uint16_t latched_faults = 0U;
    std::uint16_t watchdog_trip_count = 0U;
    std::uint16_t override_count = 0U;
    std::uint16_t bus_err_count = 0U;
    std::uint16_t heartbeat_age_ticks = 0U;
    std::uint16_t id_version = 0U;
};

struct RtlPinTransitionEvent {
    std::int64_t time_ns = 0;
    models::SafetyState state = models::SafetyState::Initialize;
    bool override_active = true;
    std::uint16_t eff_duty_per_mille = 1000U;
    std::uint16_t latched_faults = 0U;
    bool before_final_flush = true;
};

/**
 * @brief C++/Verilator co-simulation bridge driving top.sv in Cycle-Accurate or Hybrid mode.
 *
 * Strictly executes every single clock edge of the configured Verilator RTL binary (Vtop_cycle
 * or Vtop_hybrid) without silent cycle skipping. Supports synchronous MMIO and bit-level Mode-0
 * SPI transactions plus optional VCD waveform emission.
 */
class VerilatorSafetyBridge {
  public:
    explicit VerilatorSafetyBridge(CoSimConfig cfg = CoSimConfig{});
    ~VerilatorSafetyBridge();

    VerilatorSafetyBridge(const VerilatorSafetyBridge&) = delete;
    VerilatorSafetyBridge& operator=(const VerilatorSafetyBridge&) = delete;
    VerilatorSafetyBridge(VerilatorSafetyBridge&&) noexcept;
    VerilatorSafetyBridge& operator=(VerilatorSafetyBridge&&) noexcept;

    /// Assert hardware async reset, release through 2-FF reset_sync, configure safety registers,
    /// and optionally settle INITIALIZE when safety_config.initialize_settle_s == 0.0.
    void reset(std::int64_t start_time_ns = 0);

    /// Step exactly `cycles` full clk_sys cycles without skipping.
    void step_cycles(std::uint64_t cycles);

    /// Flush and close the active VCD trace file (safe to call if tracing is disabled).
    void close_trace();

    /// Write a 16-bit register via configured bus (1 cycle in MMIO, 24-bit Mode-0 frame in SPI).
    void write_reg(std::uint8_t addr, std::uint16_t data);

    /// Read a 16-bit register via configured bus (synchronous transaction consuming bus cycles).
    [[nodiscard]] std::uint16_t read_reg(std::uint8_t addr);

    /// Non-intrusive zero-cycle combinational MMIO read for valid register observability.
    [[nodiscard]] std::uint16_t peek_reg(std::uint8_t addr) const;

    /// Advance RTL clock to `inputs.current_time_s` (integer ns), apply inputs, settle pipeline,
    /// and return synchronized RTL status matching models::SafetyStatus schema.
    [[nodiscard]] const models::SafetyStatus& evaluate(const models::SafetyInputs& inputs);

    /// Integer-nanosecond overload preventing floating-point schedule drift.
    [[nodiscard]] const models::SafetyStatus& evaluate_at_ns(std::int64_t target_ns,
                                                             const models::SafetyInputs& inputs);

    /// Next scheduled timeout/settle event timestamp in integer nanoseconds (or -1 if none pending).
    [[nodiscard]] std::int64_t next_timeout_ns() const noexcept;

    [[nodiscard]] RtlTelemetrySnapshot snapshot() const;
    [[nodiscard]] const models::SafetyStatus& status() const noexcept { return cached_status_; }
    [[nodiscard]] const VirtualTimeSync& time_sync() const noexcept { return time_sync_; }
    [[nodiscard]] const CoSimConfig& config() const noexcept { return config_; }
    [[nodiscard]] std::uint64_t spi_transactions() const noexcept { return spi_tx_count_; }
    [[nodiscard]] std::uint64_t mmio_transactions() const noexcept { return mmio_tx_count_; }
    [[nodiscard]] std::int64_t last_propagation_cycles() const noexcept { return last_prop_cycles_; }
    [[nodiscard]] std::int64_t last_arrival_ns() const noexcept { return last_arrival_ns_; }
    [[nodiscard]] std::int64_t last_completion_ns() const noexcept { return last_completion_ns_; }
    [[nodiscard]] const std::vector<RtlPinTransitionEvent>& last_tx_transitions() const noexcept {
        return last_tx_transitions_;
    }
    [[nodiscard]] std::uint64_t id_collision_count() const noexcept {
        return id_collision_count_;
    }

  public:
    class Backend;

  private:
    std::unique_ptr<Backend> backend_;
    CoSimConfig config_;
    VirtualTimeSync time_sync_;
    models::SafetyStatus cached_status_{};

    std::int64_t init_start_ns_ = 0;
    std::int64_t init_settle_ns_ = 0;
    std::int64_t last_heartbeat_ns_ = 0;
    std::deque<models::DeadlineJobSlot> active_task_slots_{};
    std::uint64_t id_collision_count_ = 0U;
    bool prev_wdt_expired_ = false;
    bool capturing_transitions_ = false;
    bool in_final_flush_ = false;
    std::uint32_t prev_pin_sig_ = 0U;
    std::vector<RtlPinTransitionEvent> last_tx_transitions_{};

    std::uint16_t wdt_ticks_ = 250U;
    std::uint16_t dl_ticks_ = 50U;
    std::uint16_t last_ctrl_reg_ = 0xFFFFU;
    std::int16_t last_temp_q8_8_ = static_cast<std::int16_t>(0x7FFF);
    std::uint16_t last_req_duty_pm_ = 0xFFFFU;
    std::uint64_t spi_tx_count_ = 0U;
    std::uint64_t mmio_tx_count_ = 0U;
    std::int64_t last_prop_cycles_ = 0;
    std::int64_t last_arrival_ns_ = 0;
    std::int64_t last_completion_ns_ = 0;

    [[nodiscard]] std::uint32_t current_pin_sig() const noexcept;
    void configure_safety_registers();
    void refresh_status_from_rtl();
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_VERILATOR_SAFETY_BRIDGE_HPP
