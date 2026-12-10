#ifndef CHRONOS_CORE_MESSAGE_BUS_HPP
#define CHRONOS_CORE_MESSAGE_BUS_HPP

#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace chronos::core {

/// Directed connection endpoint identifying a model instance and port name.
struct PortEndpoint {
    std::string model_id;
    std::string port_name;

    [[nodiscard]] bool operator==(const PortEndpoint& other) const noexcept {
        return model_id == other.model_id && port_name == other.port_name;
    }
};

/**
 * @brief Explicit static routing table mapping source output ports to target input ports.
 */
class MessageBus {
  public:
    /// Register a directed route from source to target; throws if route already exists.
    void connect(const PortEndpoint& source, const PortEndpoint& target);

    /// Look up all connected destination endpoints for a source port.
    [[nodiscard]] const std::vector<PortEndpoint>& targets_for(
        const std::string& source_model,
        const std::string& source_port) const;

    void clear();

  private:
    static std::string make_key(const std::string& model_id, const std::string& port_name);

    std::unordered_map<std::string, std::vector<PortEndpoint>> routes_;
};

} // namespace chronos::core

#endif // CHRONOS_CORE_MESSAGE_BUS_HPP
