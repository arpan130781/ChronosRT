#include "chronos/core/event_logger.hpp"

#include <stdexcept>

namespace chronos::core {

namespace {

std::string csv_escape(const std::string& value) {
    if (value.find_first_of(",\"\n\r") == std::string::npos) {
        return value;
    }
    std::string escaped = "\"";
    for (const char ch : value) {
        if (ch == '"') {
            escaped += "\"\"";
        } else {
            escaped += ch;
        }
    }
    escaped += '"';
    return escaped;
}

} // namespace

const char* to_string(TraceDisposition disposition) noexcept {
    switch (disposition) {
    case TraceDisposition::Scheduled:
        return "SCHEDULED";
    case TraceDisposition::Dispatched:
        return "DISPATCHED";
    case TraceDisposition::Cancelled:
        return "CANCELLED";
    case TraceDisposition::AbortedZeno:
        return "ABORTED_ZENO";
    }
    return "UNKNOWN";
}

EventLogger::EventLogger(bool retain_in_memory, std::size_t max_in_memory_entries)
    : retain_in_memory_(retain_in_memory), max_in_memory_entries_(max_in_memory_entries) {}

EventLogger::~EventLogger() {
    close_csv();
}

void EventLogger::open_csv(const std::string& filepath) {
    close_csv();
    csv_file_.open(filepath, std::ios::out | std::ios::trunc);
    if (!csv_file_.is_open()) {
        throw std::runtime_error("failed to open event log CSV file: " + filepath);
    }
    csv_file_ << "sequence_id,timestamp_ns,event_id,priority,source_model,target_model,"
                 "target_port,event_type,payload,disposition\n";
}

void EventLogger::close_csv() {
    if (csv_file_.is_open()) {
        csv_file_.flush();
        csv_file_.close();
    }
}

void EventLogger::record(const Event& event, TraceDisposition disposition) {
    TraceEntry entry{event.sequence_id,
                     event.timestamp_ns,
                     event.id,
                     event.priority,
                     event.source_model,
                     event.target_model,
                     event.target_port,
                     event.event_type,
                     format_payload(event.payload),
                     disposition};
    ++total_logged_;
    if (retain_in_memory_ && entries_.size() < max_in_memory_entries_) {
        entries_.push_back(entry);
    }
    write_csv_row(entry);
}

void EventLogger::record_custom(SimTimeNs timestamp_ns,
                                const std::string& model_id,
                                const std::string& event_type,
                                const std::string& detail,
                                TraceDisposition disposition) {
    TraceEntry entry{0U,
                     timestamp_ns,
                     0U,
                     0,
                     model_id,
                     model_id,
                     "",
                     event_type,
                     detail,
                     disposition};
    ++total_logged_;
    if (retain_in_memory_ && entries_.size() < max_in_memory_entries_) {
        entries_.push_back(entry);
    }
    write_csv_row(entry);
}

void EventLogger::clear() {
    entries_.clear();
    total_logged_ = 0U;
}

void EventLogger::write_csv_row(const TraceEntry& entry) {
    if (!csv_file_.is_open()) {
        return;
    }
    csv_file_ << entry.sequence_id << ',' << entry.timestamp_ns << ',' << entry.event_id << ','
              << entry.priority << ',' << csv_escape(entry.source_model) << ','
              << csv_escape(entry.target_model) << ',' << csv_escape(entry.target_port) << ','
              << csv_escape(entry.event_type) << ',' << csv_escape(entry.payload) << ','
              << to_string(entry.disposition) << '\n';
}

} // namespace chronos::core
