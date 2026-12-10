#include "chronos/vis/live_session.hpp"
#include "chronos/vis/tcp_server.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_terminate_requested{false};

void handle_signal(int) { g_terminate_requested.store(true); }

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    std::uint16_t port = 9090U;
    double duration_s = 3600.0;
    bool auto_start = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) {
            port = static_cast<std::uint16_t>(std::stoi(argv[++i]));
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_s = std::stod(argv[++i]);
        } else if (arg == "--auto-start") {
            auto_start = true;
        }
    }

    chronos::vis::LiveSimulationSession session(duration_s);
    chronos::vis::TcpTelemetryServer server(session, port);
    server.start();

    std::cout << "CHRONOS_TCP_LISTENING 127.0.0.1:" << server.bound_port() << std::endl;

    if (auto_start) {
        session.start();
    }

    while (!g_terminate_requested.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    session.stop();
    server.stop();
    return 0;
}
