#include <chrono>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#if CHRONOS_HAS_NLOHMANN_JSON
#include <nlohmann/json.hpp>
#endif

namespace {

constexpr int16_t kTempInvalidQ88 = std::numeric_limits<int16_t>::min(); // 0x8000 (-128.0 C)

int16_t encode_q8_8(double temp_c) {
    const double scaled = temp_c * 256.0;
    const double rounded = (scaled >= 0.0) ? (scaled + 0.5) : (scaled - 0.5);
    return static_cast<int16_t>(rounded);
}

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error("Assertion failed: " + message);
    }
}

void verify_fixed_point_contract() {
    require(encode_q8_8(25.0) == 0x1900, "25.0 C must encode to 0x1900");
    require(encode_q8_8(35.0) == 0x2300, "35.0 C must encode to 0x2300");
    require(encode_q8_8(45.0) == 0x2D00, "45.0 C must encode to 0x2D00");
    require(encode_q8_8(55.0) == 0x3700, "55.0 C must encode to 0x3700");
    require(encode_q8_8(-10.5) == static_cast<int16_t>(-2688), "-10.5 C signed Q8.8 check");
    require(static_cast<uint16_t>(kTempInvalidQ88) == 0x8000U, "Invalid sentinel must be 0x8000");
}

void verify_monotonic_clock() {
    using Clock = std::chrono::steady_clock;
    static_assert(Clock::is_steady, "Host pacing requires a monotonic steady_clock");

    const auto t0 = Clock::now();
    volatile std::int64_t accum = 0;
    for (int i = 0; i < 10000; ++i) {
        accum += i;
    }
    const auto t1 = Clock::now();
    const auto dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
    require(dt_ns >= 0, "Monotonic clock delta must be non-negative");
    std::cout << "[INFO] Host steady_clock smoke delta: " << dt_ns << " ns (accum=" << accum
              << ")\n";
}

void verify_json_if_present() {
#if CHRONOS_HAS_NLOHMANN_JSON
    const auto cfg = nlohmann::json::parse(R"({"project":"ChronosRT","phase":0,"setpoint_c":35.0})");
    require(cfg.at("project") == "ChronosRT", "JSON project key check");
    require(cfg.at("phase").get<int>() == 0, "JSON phase key check");
    std::cout << "[INFO] nlohmann_json available and verified.\n";
#else
    std::cout << "[INFO] nlohmann_json not linked in Phase 0 probe.\n";
#endif
}

} // namespace

int main() {
    try {
        require(sizeof(std::int64_t) == 8, "int64_t must be 8 bytes");
        verify_fixed_point_contract();
        verify_monotonic_clock();
        verify_json_if_present();
        std::cout << "[PASS] ChronosRT Phase 0 environment smoke tests passed.\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[FAIL] " << ex.what() << '\n';
        return 1;
    }
}
