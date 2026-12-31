#include "display/display_session.hpp"

#include "config/device_configuration.hpp"
#include "controller/usb_c_controller.hpp"
#include "hardware/ps5.hpp"

namespace usbc::display {
namespace {

using controller::UsbCController;
using hardware::delay_ms;
using hardware::monotonic_ms;
using hardware::notify;
using hardware::DisplayHardware;

constexpr unsigned TrainingTimeoutSeconds = 10;
constexpr unsigned ReceiverPollMs = 500;
constexpr unsigned MonitorPollMs = 1000;

} // namespace

bool DisplaySession::stop(const char* reason) {
    report_.write("stop=%s\n", reason);
    static_cast<void>(report_.flush());
    return false;
}

bool DisplaySession::run(std::optional<std::string_view> configuration_path) {
    if (display_.current_route() != DisplayRoute::Hdmi)
        return stop("hdmi_not_selected");
    if (!display_.hdmi_ready())
        return stop("unknown_hdmi_baseline");

    SupportedDevices devices{};
    if (!config::DeviceConfiguration::load(report_, configuration_path, devices))
        return stop("invalid_configuration");

    const auto setup = controller_.configure(devices);
    if (setup == SetupResult::NormalModeUnconfirmed)
        return stop("normal_mode_unconfirmed");
    if (setup == SetupResult::Failed)
        return stop("controller_setup_failed");

    if (setup == SetupResult::EmptyPort)
        notify("USB-C configured. Connect your DisplayPort adapter to the front 10Gbps port.");

    const unsigned timeout_seconds = setup == SetupResult::EmptyPort ? 60U : 30U;
    Receiver receiver{};
    if (!wait_for_receiver(receiver, timeout_seconds)) return false;

    return activate_usb(receiver);
}

bool DisplaySession::wait_for_receiver(Receiver& receiver, unsigned timeout_seconds) {
    report_.write("waiting_for_display timeout_seconds=%u\n", timeout_seconds);
    if (!report_.flush()) return stop("report_write_failed");
    const auto started = monotonic_ms();
    if (started < 0) return stop("clock_read_failed");
    auto previous = started;

    for (;;) {
        const auto link = display_.read_receiver(receiver);
        if (link == LinkState::Error) return stop("receiver_read_failed");
        if (link == LinkState::Ready && receiver.valid()) return true;

        const auto now = monotonic_ms();
        if (now < previous) return stop("clock_read_failed");
        if (now - started >= static_cast<int64_t>(timeout_seconds) * 1000)
            return stop("display_timeout");
        previous = now;
        if (!delay_ms(ReceiverPollMs)) return stop("receiver_wait_failed");
    }
}

bool DisplaySession::receiver_matches(const Receiver& expected) {
    Receiver current{};
    return display_.read_receiver(current) == LinkState::Ready &&
           current.valid() && current == expected;
}

bool DisplaySession::wait_for_route(DisplayRoute expected) {
    unsigned matching_samples = 0;
    for (unsigned sample = 0; sample < 6; ++sample) {
        if (!delay_ms(500)) return false;
        const auto route = display_.current_route();
        matching_samples = route == expected ? matching_samples + 1 : 0;
        if (matching_samples == 2) return true;
    }
    return false;
}

bool DisplaySession::activate_usb(const Receiver& receiver) {
    if (!receiver_matches(receiver)) return stop("receiver_changed_before_switch");
    if (display_.current_route() != DisplayRoute::Hdmi || !display_.hdmi_ready())
        return stop("hdmi_baseline_changed");
    if (!report_.flush()) return stop("report_write_failed");

    const int result = display_.select_route(DisplayRoute::UsbC);
    report_.write("request=usb_c result=0x%08x\n", static_cast<unsigned>(result));
    if (wait_for_route(DisplayRoute::UsbC)) return monitor_usb();

    restore_hdmi();
    return stop("usb_c_selection_failed");
}

bool DisplaySession::monitor_usb() {
    report_.write("state=monitoring_usb_c\n");
    static_cast<void>(report_.flush());
    notify("USB-C selected. Monitoring the display link.");

    constexpr unsigned UnreadySampleLimit = TrainingTimeoutSeconds * 1000 / MonitorPollMs;
    unsigned unready_samples = 0;
    for (;;) {
        if (!delay_ms(MonitorPollMs)) return stop("monitor_wait_failed");
        if (display_.current_route() == DisplayRoute::Hdmi) {
            report_.write("monitor=finished reason=hdmi_already_selected\n");
            return true;
        }

        Receiver current{};
        const auto link = display_.read_receiver(current);
        if (link == LinkState::Disconnected) {
            report_.write("recovery_reason=usb_c_disconnected\n");
            break;
        }
        if (link == LinkState::Ready && current.valid()) {
            unready_samples = 0;
            continue;
        }

        if (++unready_samples >= UnreadySampleLimit) {
            report_.write("recovery_reason=usb_c_link_failed\n");
            break;
        }
    }
    return restore_hdmi();
}

bool DisplaySession::restore_hdmi() {
    const int result = display_.select_route(DisplayRoute::Hdmi);
    const bool restored = wait_for_route(DisplayRoute::Hdmi);
    report_.write("request=hdmi result=0x%08x recovery=%s\n",
                  static_cast<unsigned>(result), restored ? "verified" : "unconfirmed");
    static_cast<void>(report_.flush());
    notify(restored ? "HDMI selected." : "HDMI recovery unconfirmed. Check the payload report.");
    return restored;
}

} // namespace usbc::display