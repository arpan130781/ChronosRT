#ifndef CHRONOS_CORE_EVENT_LOGGER_HPP
#define CHRONOS_CORE_EVENT_LOGGER_HPP

#include "chronos/core/event.hpp"

#include <cstddef>
#include <fstream>
#include <string>
#include <vector>

namespace chronos::core {

enum class TraceDisposition {
    Scheduled,
    Dispatched,
    Cancelled,
    AbortedZeno
};

[[nodiscard]] const char* to_string(TraceDisposition disposition) noexcept;

struct TraceEntry {
    SequenceId sequence_id = 0;
    SimTimeNs timestamp_ns = 0;
    EventId event_id = 0;
    std::int32_t priority = 0;
    std::string source_model;
    std::string target_model;
    std::string target_port;
    std::string event_type;
    std::string payload;
    TraceDisposition disposition = TraceDisposition::Dispatched;
};

/**
 * @brief RAII simulation event logger supporting in-memory traces and CSV export.
 */
class EventLogger {
  public:
    explicit EventLogger(bool retain_in_memory = true,
                         std::size_t max_in_memory_entries = 200'000U);

    ~EventLogger();

    EventLogger(const EventLogger&) = delete;
    EventLogger& operator=(const EventLogger&) = delete;

    /// Open a CSV log file (truncates existing) and write header row.
    void open_csv(const std::string& filepath);

    /// Flush and close any open CSV file.
    void close_csv();

    /// Record a trace entry for an event lifecycle transition.
    void record(const Event& event, TraceDisposition disposition);

    /// Record a manual lifecycle anomaly (e.g., Zeno loop abort) at a timestamp.
    void record_custom(SimTimeNs timestamp_ns,
                       const std::string& model_id,
                       const std::string& event_type,
                       const std::string& detail,
                       TraceDisposition disposition);

    void clear();

    [[nodiscard]] const std::vector<TraceEntry>& entries() const noexcept { return entries_; }
    [[nodiscard]] std::size_t total_logged() const noexcept { return total_logged_; }

  private:
    void write_csv_row(const TraceEntry& entry);

    bool retain_in_memory_;
    std::size_t max_in_memory_entries_;
    std::size_t total_logged_ = 0U;
    std::vector<TraceEntry> entries_;
    std::ofstream csv_file_;
};

} // namespace chronos::core

#endif // CHRONOS_CORE_EVENT_LOGGER_HPP
