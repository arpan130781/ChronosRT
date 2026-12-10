#ifndef CHRONOS_VIS_TCP_SERVER_HPP
#define CHRONOS_VIS_TCP_SERVER_HPP

#include "chronos/vis/live_session.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace chronos::vis {

/**
 * @brief Lightweight POSIX loopback TCP JSON server exposing LiveSimulationSession
 *        to external viewers (such as the JavaFX dashboard) over newline-delimited JSON.
 */
class TcpTelemetryServer {
  public:
    TcpTelemetryServer(LiveSimulationSession& session, std::uint16_t port = 9090U);
    ~TcpTelemetryServer();

    TcpTelemetryServer(const TcpTelemetryServer&) = delete;
    TcpTelemetryServer& operator=(const TcpTelemetryServer&) = delete;

    void start();
    void stop();

    [[nodiscard]] std::uint16_t bound_port() const noexcept { return bound_port_.load(); }
    [[nodiscard]] bool is_running() const noexcept { return running_.load(); }
    [[nodiscard]] std::size_t client_count() const;

  private:
    void server_loop();
    void broadcast_line(const std::string& json_line);
    static void close_fd(int& fd) noexcept;

    LiveSimulationSession& session_;
    std::uint16_t requested_port_ = 9090U;
    std::atomic<std::uint16_t> bound_port_{0U};
    std::atomic<bool> running_{false};

    int listen_fd_ = -1;
    std::thread server_thread_{};

    mutable std::mutex clients_mtx_{};
    struct ClientConn {
        int fd = -1;
        std::string rx_buffer{};
    };
    std::vector<ClientConn> clients_{};
};

} // namespace chronos::vis

#endif // CHRONOS_VIS_TCP_SERVER_HPP
