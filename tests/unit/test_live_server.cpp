#include "chronos/vis/live_session.hpp"
#include "chronos/vis/tcp_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

namespace {

int connect_loopback(std::uint16_t port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    REQUIRE(::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0);
    return fd;
}

void send_line(int fd, const std::string& line) {
    const std::string payload = line + "\n";
    const ssize_t n = ::send(fd, payload.data(), payload.size(), 0);
    REQUIRE(n == static_cast<ssize_t>(payload.size()));
}

nlohmann::json wait_for_json_matching(int fd,
                                      std::string& rx_buf,
                                      const std::function<bool(const nlohmann::json&)>& pred,
                                      int timeout_ms = 5000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    char tmp[2048];
    while (std::chrono::steady_clock::now() < deadline) {
        std::size_t pos = 0U;
        while ((pos = rx_buf.find('\n')) != std::string::npos) {
            std::string line = rx_buf.substr(0U, pos);
            rx_buf.erase(0U, pos + 1U);
            if (line.empty()) {
                continue;
            }
            const auto j = nlohmann::json::parse(line);
            if (pred(j)) {
                return j;
            }
        }
        pollfd pfd{fd, POLLIN, 0};
        const int rc = ::poll(&pfd, 1, 20);
        if (rc > 0 && (pfd.revents & POLLIN) != 0) {
            const ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
            if (n > 0) {
                rx_buf.append(tmp, static_cast<std::size_t>(n));
            }
        }
    }
    FAIL("Timed out waiting for matching TCP JSON telemetry packet");
    return nlohmann::json{};
}

} // namespace

TEST_CASE("TcpTelemetryServer streams live DEVS telemetry and applies fault/control JSON commands",
          "[visualization][tcp]") {
    chronos::vis::LiveSimulationSession session(30.0);
    chronos::vis::TcpTelemetryServer server(session, 0U);
    server.start();
    REQUIRE(server.bound_port() > 0U);

    const int cli = connect_loopback(server.bound_port());
    std::string rx_buf;

    // Initial idle snapshot delivered immediately on connect
    const auto init_msg = wait_for_json_matching(
        cli, rx_buf, [](const nlohmann::json& j) { return j.value("type", "") == "telemetry"; });
    REQUIRE_FALSE(init_msg.at("running").get<bool>());

    // Accelerate to 20x speed and start simulation
    send_line(cli, R"({"cmd":"set_speed","value":20.0})");
    send_line(cli, R"({"cmd":"start"})");
    const auto sp_ack = wait_for_json_matching(
        cli,
        rx_buf,
        [](const nlohmann::json& j) {
            return j.value("running", false) && j.value("sim_time_s", 0.0) >= 0.20;
        });
    REQUIRE(sp_ack.at("safety_state").get<std::string>() == "NORMAL");

    // Change setpoint and inject SensorDisconnect fault
    send_line(cli, R"({"cmd":"set_setpoint","value":39.5})");
    send_line(cli, R"({"cmd":"inject_fault","fault":"sensor_disconnect"})");
    const auto fail_msg = wait_for_json_matching(
        cli,
        rx_buf,
        [](const nlohmann::json& j) {
            return j.value("safety_state", "") == "FAIL_SAFE" &&
                   j.value("override_active", false);
        });
    REQUIRE(fail_msg.at("setpoint_c").get<double>() == Catch::Approx(39.5));
    REQUIRE(fail_msg.at("eff_duty").get<double>() == Catch::Approx(1.0));

    // Clear faults and verify recovery to NORMAL
    send_line(cli, R"({"cmd":"clear_faults"})");
    const auto rec_msg = wait_for_json_matching(
        cli,
        rx_buf,
        [](const nlohmann::json& j) {
            return j.value("safety_state", "") == "NORMAL" &&
                   !j.value("override_active", true);
        });
    REQUIRE(rec_msg.at("watchdog_ok").get<bool>());

    // Stop cleanly
    send_line(cli, R"({"cmd":"stop"})");
    const auto stop_msg = wait_for_json_matching(
        cli, rx_buf, [](const nlohmann::json& j) { return !j.value("running", true); });
    REQUIRE_FALSE(stop_msg.at("running").get<bool>());

    ::close(cli);
    server.stop();
}
