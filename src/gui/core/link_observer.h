#pragma once
#include <string>

#include "core/protocol.h"

namespace pendulum::gui {
// Watches what PendulumLink sends and receives (heartbeats excluded); times are link seconds.
class ILinkObserver {
  public:
    ILinkObserver() = default;
    ILinkObserver(const ILinkObserver&) = delete;
    ILinkObserver& operator=(const ILinkObserver&) = delete;
    ILinkObserver(ILinkObserver&&) = delete;
    ILinkObserver& operator=(ILinkObserver&&) = delete;
    virtual ~ILinkObserver() = default;

    // The port opened; source is "simulation" or "serial:<port>". Optional to handle.
    virtual void on_link_opened(const std::string& source, double time_seconds) {
        static_cast<void>(source);
        static_cast<void>(time_seconds);
    }
    virtual void on_telemetry(const Telemetry& telemetry) = 0;
    virtual void on_command_sent(const Command& command, double time_seconds) = 0;
    virtual void on_ack(const Ack& ack, double time_seconds) = 0;
    virtual void on_mode(PendulumMode mode, double time_seconds) = 0;
    virtual void on_fault(const std::string& fault_name, double time_seconds) = 0;
    // The port was closed, by the operator or because it failed.
    virtual void on_link_closed(double time_seconds) = 0;
};
} // namespace pendulum::gui
