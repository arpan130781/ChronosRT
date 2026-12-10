#include "chronos/network/virtual_uart_channel.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chronos::network {

VirtualUartChannel::VirtualUartChannel(UartConfig cfg) : cfg_(cfg) {
    if (cfg_.baud_rate == 0U || cfg_.bits_per_frame == 0U) {
        throw std::invalid_argument("UART baud_rate and bits_per_frame must be positive");
    }
}

core::SimTimeNs VirtualUartChannel::serialization_delay_ns(std::size_t byte_count) const {
    const double total_bits =
        static_cast<double>(byte_count) * static_cast<double>(cfg_.bits_per_frame);
    const double ns = (total_bits * 1'000'000'000.0) / static_cast<double>(cfg_.baud_rate);
    return static_cast<core::SimTimeNs>(std::llround(ns));
}

core::SimTimeNs VirtualUartChannel::transmit(const std::string& payload, core::SimTimeNs now_ns) {
    if (now_ns < 0) {
        throw std::invalid_argument("UART transmit timestamp must be non-negative");
    }
    const core::SimTimeNs start_ns = std::max(now_ns, busy_until_ns_);
    const core::SimTimeNs done_ns = start_ns + serialization_delay_ns(payload.size());
    busy_until_ns_ = done_ns;
    total_bytes_sent_ += payload.size();
    return done_ns;
}

void VirtualUartChannel::reset() {
    busy_until_ns_ = 0;
    total_bytes_sent_ = 0U;
}

} // namespace chronos::network
