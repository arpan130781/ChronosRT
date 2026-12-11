#ifndef CHRONOS_CORE_PROVENANCE_HPP
#define CHRONOS_CORE_PROVENANCE_HPP

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace chronos::core {

/**
 * @brief Minimal pure ISO C++17 SHA-256 + canonical provenance metadata helper.
 *
 * Ensures every executed experiment records an immutable run_id, execution timestamp,
 * canonical input config_hash (strictly independent of runtime outputs), separated
 * result_hash over raw output artifacts, source revision, dirty working-tree hash,
 * and actual compiler/simulator versions.
 */
class Sha256 {
  public:
    Sha256() { reset(); }

    void reset() noexcept {
        state_ = {0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
                  0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U};
        bit_len_ = 0ULL;
        buf_len_ = 0U;
    }

    void update(const void* data, std::size_t len) noexcept {
        const auto* bytes = static_cast<const std::uint8_t*>(data);
        for (std::size_t i = 0U; i < len; ++i) {
            buf_[buf_len_++] = bytes[i];
            if (buf_len_ == 64U) {
                compress(buf_.data());
                bit_len_ += 512ULL;
                buf_len_ = 0U;
            }
        }
    }

    void update(std::string_view sv) noexcept {
        update(sv.data(), sv.size());
    }

    [[nodiscard]] std::string final_hex() {
        bit_len_ += static_cast<std::uint64_t>(buf_len_) * 8ULL;
        buf_[buf_len_++] = 0x80U;
        if (buf_len_ > 56U) {
            while (buf_len_ < 64U) {
                buf_[buf_len_++] = 0x00U;
            }
            compress(buf_.data());
            buf_len_ = 0U;
        }
        while (buf_len_ < 56U) {
            buf_[buf_len_++] = 0x00U;
        }
        for (int shift = 56; shift >= 0; shift -= 8) {
            buf_[buf_len_++] = static_cast<std::uint8_t>((bit_len_ >> static_cast<unsigned>(shift)) & 0xFFULL);
        }
        compress(buf_.data());

        std::ostringstream oss;
        oss << std::hex << std::setfill('0');
        for (const std::uint32_t w : state_) {
            oss << std::setw(8) << w;
        }
        return oss.str();
    }

    [[nodiscard]] static std::string hash_string(std::string_view sv) {
        Sha256 h;
        h.update(sv);
        return h.final_hex();
    }

    [[nodiscard]] static std::string hash_file(const std::filesystem::path& path) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs) {
            return {};
        }
        Sha256 h;
        std::array<char, 8192> chunk{};
        while (ifs.good()) {
            ifs.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
            const auto n = ifs.gcount();
            if (n > 0) {
                h.update(chunk.data(), static_cast<std::size_t>(n));
            }
        }
        return h.final_hex();
    }

  private:
    static constexpr std::array<std::uint32_t, 64> kRoundConstants = {
        0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U,
        0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU,
        0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU,
        0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
        0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
        0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
        0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U,
        0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
        0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U,
        0xc67178f2U};

    [[nodiscard]] static constexpr std::uint32_t rotr(std::uint32_t x, unsigned n) noexcept {
        return (x >> n) | (x << (32U - n));
    }

    void compress(const std::uint8_t* block) noexcept {
        std::array<std::uint32_t, 64> w{};
        for (std::size_t i = 0U; i < 16U; ++i) {
            w[i] = (static_cast<std::uint32_t>(block[i * 4U]) << 24U) |
                   (static_cast<std::uint32_t>(block[i * 4U + 1U]) << 16U) |
                   (static_cast<std::uint32_t>(block[i * 4U + 2U]) << 8U) |
                   static_cast<std::uint32_t>(block[i * 4U + 3U]);
        }
        for (std::size_t i = 16U; i < 64U; ++i) {
            const std::uint32_t s0 = rotr(w[i - 15U], 7U) ^ rotr(w[i - 15U], 18U) ^ (w[i - 15U] >> 3U);
            const std::uint32_t s1 = rotr(w[i - 2U], 17U) ^ rotr(w[i - 2U], 19U) ^ (w[i - 2U] >> 10U);
            w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
        }

        std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
        std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
        for (std::size_t i = 0U; i < 64U; ++i) {
            const std::uint32_t S1 = rotr(e, 6U) ^ rotr(e, 11U) ^ rotr(e, 25U);
            const std::uint32_t ch = (e & f) ^ ((~e) & g);
            const std::uint32_t temp1 = h + S1 + ch + kRoundConstants[i] + w[i];
            const std::uint32_t S0 = rotr(a, 2U) ^ rotr(a, 13U) ^ rotr(a, 22U);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = S0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
    }

    std::array<std::uint32_t, 8> state_{};
    std::uint64_t bit_len_ = 0ULL;
    std::array<std::uint8_t, 64> buf_{};
    std::size_t buf_len_ = 0U;
};

struct SourceProvenance {
    std::string source_revision = "unknown";
    bool working_tree_dirty = false;
    std::string source_tree_hash = "unknown";
    std::string compiler_version =
#ifdef CHRONOS_COMPILER_VERSION_STR
        CHRONOS_COMPILER_VERSION_STR;
#else
        "unknown";
#endif
    std::string simulator_version =
#ifdef CHRONOS_VERILATOR_VERSION_STR
        std::string("Cadmium v2 | ") + CHRONOS_VERILATOR_VERSION_STR;
#else
        "Cadmium v2 (Verilator unavailable)";
#endif
};

[[nodiscard]] inline std::string run_trimmed_cmd(const char* cmd) {
    std::string out;
#if defined(__unix__) || defined(__APPLE__)
    FILE* pipe = popen(cmd, "r");
    if (!pipe) {
        return out;
    }
    std::array<char, 512> buf{};
    while (std::fgets(buf.data(), static_cast<int>(buf.size()), pipe) != nullptr) {
        out.append(buf.data());
    }
    pclose(pipe);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r' || out.back() == ' ')) {
        out.pop_back();
    }
#else
    (void)cmd;
#endif
    return out;
}

[[nodiscard]] inline SourceProvenance capture_source_provenance() {
    SourceProvenance p;
    const std::string rev = run_trimmed_cmd("git rev-parse --short=12 HEAD 2>/dev/null");
    if (!rev.empty()) {
        p.source_revision = rev;
    }
    const std::string status_out = run_trimmed_cmd(
        "git status --porcelain -- . ':(exclude)results' ':(exclude)build' "
        "':(exclude).venv' ':(exclude)third_party' ':(exclude)visualization/javafx/build' 2>/dev/null");
    p.working_tree_dirty = !status_out.empty();
    if (p.working_tree_dirty) {
        const std::string diff_out = run_trimmed_cmd(
            "git diff HEAD -- . ':(exclude)results' ':(exclude)build' "
            "':(exclude).venv' ':(exclude)third_party' ':(exclude)visualization/javafx/build' 2>/dev/null");
        const std::string untracked_raw = run_trimmed_cmd(
            "git ls-files --others --exclude-standard -- . ':(exclude)results' ':(exclude)build' "
            "':(exclude).venv' ':(exclude)third_party' ':(exclude)visualization/javafx/build' "
            "':(exclude)*.zip' 2>/dev/null");
        std::vector<std::string> untracked_paths;
        std::istringstream iss(untracked_raw);
        std::string line;
        while (std::getline(iss, line)) {
            if (!line.empty()) {
                untracked_paths.push_back(line);
            }
        }
        std::sort(untracked_paths.begin(), untracked_paths.end());
        std::string untracked_hashes;
        for (const auto& up : untracked_paths) {
            untracked_hashes += up + ":" + Sha256::hash_file(up) + "\n";
        }
        const std::string combined = status_out + "\n" + diff_out + "\n" + untracked_hashes;
        p.source_tree_hash = "dirty:" + Sha256::hash_string(combined).substr(0U, 16U);
    } else if (!rev.empty()) {
        p.source_tree_hash = "clean:" + rev;
    }
    return p;
}

[[nodiscard]] inline std::string utc_timestamp_iso8601() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_utc{};
#if defined(_WIN32)
    gmtime_s(&tm_utc, &tt);
#else
    gmtime_r(&tt, &tm_utc);
#endif
    std::array<char, 32> buf{};
    std::strftime(buf.data(), buf.size(), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
    return std::string(buf.data());
}

[[nodiscard]] inline std::string make_experiment_run_id(std::string_view experiment_id,
                                                      std::string_view config_hash,
                                                      std::uint64_t seed) {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_utc{};
#if defined(_WIN32)
    gmtime_s(&tm_utc, &tt);
#else
    gmtime_r(&tt, &tm_utc);
#endif
    std::array<char, 24> ts_buf{};
    std::strftime(ts_buf.data(), ts_buf.size(), "%Y%m%dT%H%M%SZ", &tm_utc);
    const auto ns_part =
        std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    const std::string salt = std::string(experiment_id) + ":" + std::string(config_hash) + ":" +
                             std::to_string(seed) + ":" + std::to_string(ns_part);
    return std::string("chronos-") + ts_buf.data() + "-" +
           Sha256::hash_string(salt).substr(0U, 8U);
}

[[nodiscard]] inline std::string compute_file_bundle_hash(
    const std::vector<std::filesystem::path>& files) {
    std::vector<std::string> sorted_entries;
    sorted_entries.reserve(files.size());
    for (const auto& f : files) {
        sorted_entries.push_back(f.filename().string() + ":" + Sha256::hash_file(f));
    }
    std::sort(sorted_entries.begin(), sorted_entries.end());
    std::string combined;
    for (const auto& e : sorted_entries) {
        combined += e + "\n";
    }
    return Sha256::hash_string(combined).substr(0U, 16U);
}

} // namespace chronos::core

#endif // CHRONOS_CORE_PROVENANCE_HPP
