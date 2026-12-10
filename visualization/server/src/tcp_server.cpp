#include "chronos/vis/tcp_server.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace chronos::vis {

namespace {

bool set_nonblocking(int fd) noexcept {
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

void suppress_sigpipe(int fd) noexcept {
#ifdef SO_NOSIGPIPE
    int yes = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#else
    (void)fd;
#endif
}

bool send_all(int fd, const char* data, std::size_t len) noexcept {
    std::size_t sent = 0U;
    while (sent < len) {
#ifdef MSG_NOSIGNAL
        const ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
#else
        const ssize_t n = send(fd, data + sent, len - sent, 0);
#endif
        if (n > 0) {
            sent += static_cast<std::size_t>(n);
        } else if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (errno != EINTR) {
                return false;
            }
        } else {
            return false;
        }
    }
    return true;
}

} // namespace

TcpTelemetryServer::TcpTelemetryServer(LiveSimulationSession& session, std::uint16_t port)
    : session_(session), requested_port_(port) {}

TcpTelemetryServer::~TcpTelemetryServer() { stop(); }

void TcpTelemetryServer::close_fd(int& fd) noexcept {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

void TcpTelemetryServer::start() {
    if (running_.load()) {
        return;
    }

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        throw std::runtime_error(std::string("Failed to create TCP socket: ") + std::strerror(errno));
    }

    int yes = 1;
    (void)setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    suppress_sigpipe(listen_fd_);
    set_nonblocking(listen_fd_);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(requested_port_);

    if (::bind(listen_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        const std::string err = std::strerror(errno);
        close_fd(listen_fd_);
        throw std::runtime_error("Failed to bind 127.0.0.1 TCP socket: " + err);
    }

    socklen_t addr_len = sizeof(addr);
    if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &addr_len) == 0) {
        bound_port_.store(ntohs(addr.sin_port));
    }

    if (::listen(listen_fd_, 8) < 0) {
        const std::string err = std::strerror(errno);
        close_fd(listen_fd_);
        throw std::runtime_error("Failed to listen on TCP socket: " + err);
    }

    session_.set_telemetry_callback([this](const LiveTelemetrySnapshot& snap) {
        broadcast_line(snap.to_json_line());
    });

    running_.store(true);
    server_thread_ = std::thread(&TcpTelemetryServer::server_loop, this);
}

void TcpTelemetryServer::stop() {
    running_.store(false);
    session_.set_telemetry_callback(nullptr);
    if (server_thread_.joinable()) {
        server_thread_.join();
    }
    close_fd(listen_fd_);
    std::lock_guard<std::mutex> lk(clients_mtx_);
    for (auto& c : clients_) {
        close_fd(c.fd);
    }
    clients_.clear();
}

std::size_t TcpTelemetryServer::client_count() const {
    std::lock_guard<std::mutex> lk(clients_mtx_);
    return clients_.size();
}

void TcpTelemetryServer::broadcast_line(const std::string& json_line) {
    std::lock_guard<std::mutex> lk(clients_mtx_);
    for (auto it = clients_.begin(); it != clients_.end();) {
        if (it->fd < 0 || !send_all(it->fd, json_line.data(), json_line.size())) {
            close_fd(it->fd);
            it = clients_.erase(it);
        } else {
            ++it;
        }
    }
}

void TcpTelemetryServer::server_loop() {
    char buf[2048];
    while (running_.load()) {
        std::vector<pollfd> pfds;
        pfds.push_back(pollfd{listen_fd_, POLLIN, 0});
        {
            std::lock_guard<std::mutex> lk(clients_mtx_);
            for (const auto& c : clients_) {
                if (c.fd >= 0) {
                    pfds.push_back(pollfd{c.fd, POLLIN, 0});
                }
            }
        }

        const int rc = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), 25);
        if (rc <= 0) {
            continue;
        }

        // Accept new client connections and push current telemetry snapshot immediately
        if ((pfds[0].revents & POLLIN) != 0) {
            for (;;) {
                sockaddr_in cli_addr{};
                socklen_t cli_len = sizeof(cli_addr);
                const int cfd = ::accept(
                    listen_fd_, reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
                if (cfd < 0) {
                    break;
                }
                int nodelay = 1;
                (void)setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                suppress_sigpipe(cfd);
                set_nonblocking(cfd);

                const std::string init_line = session_.current_snapshot().to_json_line();
                if (send_all(cfd, init_line.data(), init_line.size())) {
                    std::lock_guard<std::mutex> lk(clients_mtx_);
                    clients_.push_back(ClientConn{cfd, {}});
                } else {
                    int tmp = cfd;
                    close_fd(tmp);
                }
            }
        }

        // Collect inbound command lines from ready sockets outside lock during processing
        std::vector<std::string> pending_commands;
        {
            std::lock_guard<std::mutex> lk(clients_mtx_);
            for (std::size_t idx = 1U; idx < pfds.size(); ++idx) {
                if ((pfds[idx].revents & (POLLIN | POLLERR | POLLHUP)) == 0) {
                    continue;
                }
                const int target_fd = pfds[idx].fd;
                auto it = std::find_if(clients_.begin(), clients_.end(), [target_fd](const ClientConn& c) {
                    return c.fd == target_fd;
                });
                if (it == clients_.end()) {
                    continue;
                }
                bool drop_client = (pfds[idx].revents & (POLLERR | POLLHUP)) != 0;
                for (;;) {
                    const ssize_t n = ::recv(target_fd, buf, sizeof(buf), 0);
                    if (n > 0) {
                        it->rx_buffer.append(buf, static_cast<std::size_t>(n));
                    } else if (n == 0) {
                        drop_client = true;
                        break;
                    } else {
                        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                            drop_client = true;
                        }
                        break;
                    }
                }
                std::size_t pos = 0U;
                while ((pos = it->rx_buffer.find('\n')) != std::string::npos) {
                    std::string line = it->rx_buffer.substr(0U, pos);
                    it->rx_buffer.erase(0U, pos + 1U);
                    if (!line.empty() && line.back() == '\r') {
                        line.pop_back();
                    }
                    if (!line.empty()) {
                        pending_commands.push_back(std::move(line));
                    }
                }
                if (drop_client) {
                    close_fd(it->fd);
                    clients_.erase(it);
                }
            }
        }

        for (const auto& cmd_line : pending_commands) {
            (void)session_.apply_command_json(cmd_line);
        }
    }
}

} // namespace chronos::vis
