#pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <unordered_map>

#include "core/link_observer.h"
#include "core/session_data.h"

namespace pendulum::gui {
// Keeps the whole live session in memory (the link's ring buffer only holds the last seconds).
class SessionLog final : public ILinkObserver {
  public:
    static constexpr std::size_t kMaximumSamples = 360000; // two hours at 50 Hz
    static constexpr std::size_t kMaximumEvents = 100000;
    // Mode, fault, emergency stop, controller and link events may use this many slots beyond
    // what routine events can fill, so a flood of drive / set_target lines never hides them.
    static constexpr std::size_t kReservedImportantEvents = 10000;

    // A different source than the log holds clears it: runs from the simulator and from a rig
    // are never mixed.
    void on_link_opened(const std::string& source, double time_seconds) override;
    void on_telemetry(const Telemetry& telemetry) override;
    void on_command_sent(const Command& command, double time_seconds) override;
    void on_ack(const Ack& ack, double time_seconds) override;
    void on_mode(PendulumMode mode, double time_seconds) override;
    void on_fault(const std::string& fault_name, double time_seconds) override;
    void on_link_closed(double time_seconds) override;

    void clear();
    [[nodiscard]] const SessionData& data() const { return data_; }
    // True once the size limits stopped the log from growing.
    [[nodiscard]] bool is_full() const { return is_full_; }

  private:
    // Consecutive drive / set_target lines (and their acks) of one kind keep only the first and
    // the latest command and ack of the streak.
    struct Streak {
        CommandKind kind{CommandKind::Drive};
        std::optional<std::size_t> last_command_index;
        std::optional<std::size_t> last_ack_index;
        bool has_command{false};
        bool has_ack{false};
    };

    void add_event(double time_seconds, SessionEventPayload payload, bool is_important);
    void add_routine_command(const Command& command, double time_seconds);
    void add_routine_ack(const Ack& ack, CommandKind kind, double time_seconds);

    SessionData data_;
    std::optional<Streak> streak_;
    std::unordered_map<int, CommandKind> routine_command_kinds_; // sent, not yet acked

    bool is_full_{false};
};
} // namespace pendulum::gui
