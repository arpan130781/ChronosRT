#ifndef CHRONOS_NETWORK_VIRTUAL_UART_CHANNEL_HPP
#define CHRONOS_NETWORK_VIRTUAL_UART_CHANNEL_HPP

#include "chronos/core/simulation_clock.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace chronos::network {

struct UartConfig {
    std::uint32_t baud_rate = 115'200U;
    std::uint8_t bits_per_frame = 10U; ///< 8N1 = 1 start + 8 data + 1 stop
};

/**
 * @brief Virtual UART telemetry serialization channel modeling baud-rate serialization latency.
 */
class VirtualUartChannel {
  public:
    explicit VirtualUartChannel(UartConfig cfg = UartConfig{});

    /// Compute serialization duration [ns] for byte_count bytes on an 8N1 UART link.
    [[nodiscard]] core::SimTimeNs serialization_delay_ns(std::size_t byte_count) const;

    /// Queue a telemetry string starting at now_ns; returns TX completion timestamp [ns].
    core::SimTimeNs transmit(const std::string& payload, core::SimTimeNs now_ns);

    void reset();

    [[nodiscard]] core::SimTimeNs busy_until_ns() const noexcept { return busy_until_ns_; }
    [[nodiscard]] std::uint64_t total_bytes_sent() const noexcept { return total_bytes_sent_; }

  private:
    UartConfig cfg_;
    core::SimTimeNs busy_until_ns_ = 0;
    std::uint64_t total_bytes_sent_ = 0U;
};

} // namespace chronos::network

#endif // CHRONOS_NETWORK_VIRTUAL_UART_CHANNEL_HPP
