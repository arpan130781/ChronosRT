#ifndef CHRONOS_COSIM_VIRTUAL_TIME_SYNC_HPP
#define CHRONOS_COSIM_VIRTUAL_TIME_SYNC_HPP

#include <cstdint>
#include <optional>

namespace chronos::cosim {

enum class CoSimMode : std::uint8_t {
    CycleAccurate = 0U,     ///< Every single clk_sys edge evaluated (e.g. 25 MHz, zero skipped cycles)
    HybridScaledClock = 1U  ///< Explicitly scaled virtual RTL clock preserving tick granularity (e.g. 10 kHz)
};

enum class CoSimBusMode : std::uint8_t {
    MmioDirect = 0U, ///< Single-cycle CHRONOS_COSIM MMIO register interface
    SpiMode0 = 1U    ///< Bit-level 24-bit SPI Mode-0 transaction over spi_cs_n/sclk/mosi/miso
};

struct TimeSyncConfig {
    CoSimMode mode = CoSimMode::CycleAccurate;
    CoSimBusMode bus_mode = CoSimBusMode::MmioDirect;
    std::uint64_t clk_freq_hz = 25'000'000ULL;
    std::uint32_t tick_ce_div = 25'000U;
};

struct TimeSyncStats {
    std::uint64_t total_cycles = 0U;
    std::int64_t virtual_time_ns = 0;
    std::int64_t rtl_time_ns = 0;
    std::int64_t max_alignment_error_ns = 0;
    std::uint64_t event_transitions = 0U;
};

/**
 * @brief Exact integer 128-bit rational bridge mapping virtual nanoseconds <-> RTL clock cycles.
 *
 * Avoids cumulative floating-point drift when synchronizing discrete-event timestamps (t_ns)
 * with fixed-period RTL clock cycles (k / clk_freq_hz).
 */
class VirtualTimeSync {
  public:
    explicit VirtualTimeSync(TimeSyncConfig cfg = TimeSyncConfig{});

    static void validate_config(const TimeSyncConfig& cfg);

    void reset() noexcept;

    /// Floor number of RTL clock cycles completed by timestamp t_ns.
    [[nodiscard]] std::uint64_t cycles_for_ns(std::int64_t t_ns) const;

    /// Integer nanosecond timestamp (floored) for RTL cycle k.
    /// Throws std::overflow_error if result exceeds signed 64-bit nanosecond range.
    [[nodiscard]] std::int64_t ns_for_cycles(std::uint64_t cycles) const;

    /// Nominal RTL tick period in nanoseconds (tick_ce_div / clk_freq_hz).
    [[nodiscard]] std::int64_t tick_period_ns() const noexcept;

    /// Nominal clock period in nanoseconds.
    [[nodiscard]] double clk_period_ns_exact() const noexcept;

    /// Convert real duration seconds into exact integer RTL ticks; throws std::out_of_range
    /// if the duration overflows 16-bit ticks or rounds below 1 tick (unless allow_zero).
    [[nodiscard]] std::uint16_t seconds_to_ticks(double duration_s, bool allow_zero = false) const;

    /// Non-throwing tick range check returning an empty optional if unrepresentable.
    [[nodiscard]] std::optional<std::uint16_t> try_seconds_to_ticks(
        double duration_s, bool allow_zero = false) const noexcept;

    [[nodiscard]] double min_representable_timeout_s(bool allow_zero = false) const noexcept;
    [[nodiscard]] double max_representable_timeout_s() const noexcept;

    /// Return cycles needed from current RTL clock to reach >= target_ns (0 if already past).
    [[nodiscard]] std::uint64_t plan_cycles_to_ns(std::int64_t target_ns) const;

    /// Advance RTL clock count after stepping hardware edges.
    void record_rtl_cycles(std::uint64_t executed_cycles);

    /// Commit completed transaction: sets virtual_time_ns = rtl_time_ns = ns_for_cycles(total_cycles)
    /// so RTL outputs are never observable prior to their completion cycle timestamp.
    void commit_transaction(std::int64_t arrival_time_ns);

    [[nodiscard]] const TimeSyncConfig& config() const noexcept { return config_; }
    [[nodiscard]] const TimeSyncStats& stats() const noexcept { return stats_; }

  private:
    TimeSyncConfig config_;
    TimeSyncStats stats_;
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_VIRTUAL_TIME_SYNC_HPP
