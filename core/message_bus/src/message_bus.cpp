#include "chronos/core/message_bus.hpp"

#include <algorithm>
#include <stdexcept>

namespace chronos::core {

std::string MessageBus::make_key(const std::string& model_id, const std::string& port_name) {
    return model_id + '\x1f' + port_name;
}

void MessageBus::connect(const PortEndpoint& source, const PortEndpoint& target) {
    if (source.model_id.empty() || source.port_name.empty() || target.model_id.empty() ||
        target.port_name.empty()) {
        throw std::invalid_argument("MessageBus endpoints must have non-empty model_id and port");
    }
    auto& dests = routes_[make_key(source.model_id, source.port_name)];
    if (std::find(dests.begin(), dests.end(), target) != dests.end()) {
        throw std::invalid_argument("duplicate MessageBus route from " + source.model_id + "." +
                                    source.port_name + " to " + target.model_id + "." +
                                    target.port_name);
    }
    dests.push_back(target);
}

const std::vector<PortEndpoint>& MessageBus::targets_for(const std::string& source_model,
                                                         const std::string& source_port) const {
    static const std::vector<PortEndpoint> kEmpty;
    const auto it = routes_.find(make_key(source_model, source_port));
    return (it == routes_.end()) ? kEmpty : it->second;
}

void MessageBus::clear() {
    routes_.clear();
}

} // namespace chronos::core
