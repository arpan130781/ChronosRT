#ifndef CHRONOS_DEVS_FAULT_TRACKER_HPP
#define CHRONOS_DEVS_FAULT_TRACKER_HPP

#include <algorithm>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

namespace chronos::devs {

/**
 * @brief Fault-ID reference-counted active flag tracker so restoring one fault
 *        never cancels a distinct concurrent fault targeting the same component.
 */
class ActiveFaultSet {
  public:
    void activate(std::uint32_t fault_id) { ids_.insert(fault_id); }

    void deactivate(std::uint32_t fault_id) {
        if (fault_id == 0U) {
            ids_.clear();
            return;
        }
        ids_.erase(fault_id);
    }

    void clear() noexcept { ids_.clear(); }

    [[nodiscard]] bool contains(std::uint32_t fault_id) const noexcept {
        return ids_.find(fault_id) != ids_.end();
    }

    [[nodiscard]] bool active() const noexcept { return !ids_.empty(); }

  private:
    std::set<std::uint32_t> ids_{};
};

/**
 * @brief Fault-ID keyed parameter map for additive or override fault magnitudes
 *        (bias, extra delay, jitter ceiling) across concurrent injections.
 */
class ActiveFaultParamMap {
  public:
    void set(std::uint32_t fault_id, double value) {
        for (auto& entry : entries_) {
            if (entry.first == fault_id) {
                entry.second = value;
                return;
            }
        }
        entries_.emplace_back(fault_id, value);
    }

    void remove(std::uint32_t fault_id) {
        if (fault_id == 0U) {
            entries_.clear();
            return;
        }
        entries_.erase(std::remove_if(entries_.begin(),
                                      entries_.end(),
                                      [fault_id](const auto& item) {
                                          return item.first == fault_id;
                                      }),
                       entries_.end());
    }

    void clear() noexcept { entries_.clear(); }

    [[nodiscard]] bool contains(std::uint32_t fault_id) const noexcept {
        for (const auto& entry : entries_) {
            if (entry.first == fault_id) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] bool active() const noexcept { return !entries_.empty(); }

    [[nodiscard]] double sum() const noexcept {
        double total = 0.0;
        for (const auto& entry : entries_) {
            total += entry.second;
        }
        return total;
    }

    [[nodiscard]] double max_or(double fallback) const noexcept {
        if (entries_.empty()) {
            return fallback;
        }
        double best = entries_.front().second;
        for (const auto& entry : entries_) {
            best = std::max(best, entry.second);
        }
        return best;
    }

    [[nodiscard]] double latest_or(double fallback) const noexcept {
        return entries_.empty() ? fallback : entries_.back().second;
    }

  private:
    std::vector<std::pair<std::uint32_t, double>> entries_{};
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_FAULT_TRACKER_HPP
