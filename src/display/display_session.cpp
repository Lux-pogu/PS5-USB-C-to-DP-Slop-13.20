#include "display/display_session.hpp"

#include "config/device_configuration.hpp"
#include "controller/usb_c_controller.hpp"
#include "core/file_descriptor.hpp"
#include "hardware/ps5.hpp"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <new>
#include <sys/ioctl.h>
#include <sys/sysctl.h>

extern "C" int sceVideoOutSysGetPipelineStatus(void*, void*);
extern "C" int sceKernelSendNotificationRequest(int, void*, size_t, int);

namespace usbc::display {
namespace {

using hardware::delay_ms;
using hardware::monotonic_ms;

constexpr unsigned TrainingTimeoutSeconds = 10;
constexpr unsigned ReceiverPollMs = 500;
constexpr unsigned MonitorPollMs = 1000;
constexpr unsigned TestMonitorSeconds = 20;
constexpr unsigned HeartbeatIntervalSeconds = 2;

struct AvQuery {
    uint32_t port;
    uint32_t reserved;
    void* result;
};

struct EdidQuery {
    uint64_t port;
    uint8_t* data;
    uint8_t* count;
};

struct PipelineQuery {
    uint32_t kind;
    uint32_t reserved1;
    uint32_t reserved2;
    uint32_t bytes;
    uint32_t* reply;
    uint64_t reserved3;
};

struct PortState {
    uint8_t port{};
    uint8_t connection{};
    uint8_t type{};
    uint8_t vconn{};
    uint8_t power{};
    uint8_t mux{};
    uint8_t orientation{};
    uint8_t alternate_mode{};
    uint8_t pin_assignment{};
    uint8_t hotplug_detect{};
    uint8_t reserved[2]{};
};

constexpr auto GetConnection = _IOWR(0x9a, 0x20, AvQuery);
constexpr auto GetEdid = _IOWR(0x9a, 0x2b, EdidQuery);
constexpr auto GetTraining = _IOWR(0x9a, 0x2d, AvQuery);
constexpr auto GetPipeline = _IOW(0x82, 0x18, PipelineQuery);
constexpr auto GetState = _IOWR(0xb9, 13, PortState);
static_assert(GetConnection == 0xc0109a20UL && GetEdid == 0xc0189a2bUL &&
              GetTraining == 0xc0109a2dUL && GetPipeline == 0x80208218UL &&
              sizeof(PortState) == 12 && GetState == 0xc00cb90dUL);

int logged_notify(Report& report, const char* tag, const char* message) {
    struct Notification {
        char reserved[45]{};
        char text[3075]{};
    } notification;
    std::snprintf(notification.text, sizeof notification.text, "%s", message);
    report.write("notify_call=%s\n", tag);
    static_cast<void>(report.flush());
    const int rc = sceKernelSendNotificationRequest(0, &notification, sizeof notification, 0);
    report.write("notify_done=%s rc=0x%08x\n", tag, static_cast<unsigned>(rc));
    static_cast<void>(report.flush());
    return rc;
}

char edid_mfr_char(unsigned code) {
    return (code >= 1 && code <= 26) ? static_cast<char>('A' + code - 1) : '?';
}

void log_edid_summary(Report& report, const uint8_t* edid, uint8_t blocks) {
    if (blocks == 0) return;
    const unsigned mfr = (static_cast<unsigned>(edid[8]) << 8) | edid[9];
    const unsigned prod = static_cast<unsigned>(edid[10]) | (static_cast<unsigned>(edid[11]) << 8);
    char name[14]{};
    for (unsigned offset = 54; offset <= 108; offset += 18) {
        if (edid[offset] == 0 && edid[offset + 1] == 0 &&
            edid[offset + 2] == 0 && edid[offset + 3] == 0xfc) {
            unsigned out = 0;
            for (unsigned i = 5; i < 18 && out < 13; ++i) {
                const uint8_t ch = edid[offset + i];
                if (ch == 0x0a || ch == 0x00) break;
                name[out++] = (ch >= 32 && ch <= 126) ? static_cast<char>(ch) : '?';
            }
            while (out > 0 && name[out - 1] == ' ') name[--out] = '\0';
            break;
        }
    }
    report.write("edid blocks=%u mfr=%c%c%c prod=0x%04x name=%s\n",
                 blocks,
                 edid_mfr_char((mfr >> 10) & 0x1f),
                 edid_mfr_char((mfr >> 5) & 0x1f),
                 edid_mfr_char(mfr & 0x1f),
                 prod,
                 name[0] ? name : "none");
}

void log_hw_state(Report& report, const char* phase, bool include_edid) {
    alignas(32) uint32_t vflags[8]{UINT32_MAX, UINT32_MAX};
    const int vrc = sceVideoOutSysGetPipelineStatus(vflags, nullptr);
    report.write("diag=%s vout rc=%d f=%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x\n",
                 phase, vrc,
                 vflags[0], vflags[1], vflags[2], vflags[3],
                 vflags[4], vflags[5], vflags[6], vflags[7]);

    FileDescriptor dce{open("/dev/dce", O_RDONLY)};
    if (dce.valid()) {
        alignas(16) uint32_t status[4]{0, UINT32_MAX, UINT32_MAX, 0};
        const PipelineQuery query{29, 0, 0, sizeof status, status, 0};
        const int rc = ioctl(dce.get(), GetPipeline, &query);
        const int err = rc != 0 ? errno : 0;
        report.write("diag=%s dce rc=%d errno=%d status=%u,%u,%u,%u\n",
                     phase, rc, err, status[0], status[1], status[2], status[3]);
    } else {
        report.write("diag=%s dce open_errno=%d\n", phase, errno);
    }

    FileDescriptor av{open("/dev/av_control", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    if (av.valid()) {
        uint32_t c0 = UINT32_MAX;
        uint32_t c1 = UINT32_MAX;
        const AvQuery q0{0, 0, &c0};
        const AvQuery q1{1, 0, &c1};
        const int r0 = ioctl(av.get(), GetConnection, &q0);
        const int r1 = ioctl(av.get(), GetConnection, &q1);
        report.write("diag=%s av p0_rc=%d p0=%u p1_rc=%d p1=%u\n",
                     phase, r0, c0, r1, c1);
        if (r1 == 0 && c1 == 1) {
            alignas(32) uint32_t tr[16]{};
            const AvQuery qt{1, 0, tr};
            const int trc = ioctl(av.get(), GetTraining, &qt);
            const int terr = trc != 0 ? errno : 0;
            report.write("diag=%s train rc=%d errno=%d t=%u,%u,%u,%u,%u,%u\n",
                         phase, trc, terr, tr[0], tr[1], tr[2], tr[3], tr[4], tr[5]);
            if (include_edid) {
                alignas(32) uint8_t edid_blocks[1024]{};
                uint8_t block_count = 0;
                const EdidQuery qe{1, edid_blocks, &block_count};
                const int erc = ioctl(av.get(), GetEdid, &qe);
                const int eerr = erc != 0 ? errno : 0;
                report.write("diag=%s edid_rc=%d errno=%d blocks=%u\n",
                             phase, erc, eerr, block_count);
                if (erc == 0 && block_count > 0 && block_count <= 4)
                    log_edid_summary(report, edid_blocks, block_count);
            }
        }
    } else {
        report.write("diag=%s av open_errno=%d\n", phase, errno);
    }

    FileDescriptor usbc{open("/dev/usbc", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    if (usbc.valid()) {
        PortState state{};
        const int rc = ioctl(usbc.get(), GetState, &state);
        const int err = rc != 0 ? errno : 0;
        report.write("diag=%s usbc rc=%d errno=%d conn=%u type=%u vconn=%u power=%u mux=%u orient=%u alt=%u pin=%u hpd=%u\n",
                     phase, rc, err, state.connection, state.type, state.vconn,
                     state.power, state.mux, state.orientation, state.alternate_mode,
                     state.pin_assignment, state.hotplug_detect);
    } else {
        report.write("diag=%s usbc open_errno=%d\n", phase, errno);
    }
    static_cast<void>(report.flush());
}

constexpr size_t MaxMsgbufSize = 1024 * 1024;

struct MsgbufSnapshot {
    std::unique_ptr<char[]> data;
    size_t size = 0;
};

MsgbufSnapshot read_msgbuf() {
    MsgbufSnapshot snap;
    size_t size = 0;
    if (sysctlbyname("kern.msgbuf", nullptr, &size, nullptr, 0) != 0 ||
        size == 0 || size > MaxMsgbufSize)
        return snap;
    std::unique_ptr<char[]> buf{new (std::nothrow) char[size]};
    if (!buf) return snap;
    size_t read_size = size;
    if (sysctlbyname("kern.msgbuf", buf.get(), &read_size, nullptr, 0) != 0 ||
        read_size == 0 || read_size > size)
        return snap;
    snap.data = std::move(buf);
    snap.size = read_size;
    return snap;
}

std::string_view trim_nulls_end(const MsgbufSnapshot& snap) {
    if (!snap.data) return {};
    size_t len = snap.size;
    while (len > 0 && (snap.data[len - 1] == '\0' || snap.data[len - 1] == '\n' || snap.data[len - 1] == '\r'))
        --len;
    return {snap.data.get(), len};
}

void write_sanitized_line(Report& report, const char* tag, std::string_view line) {
    char out[241]{};
    size_t n = 0;
    for (char ch : line) {
        if (n >= sizeof(out) - 1) break;
        const unsigned char u = static_cast<unsigned char>(ch);
        if (u == '\r' || u == '\n') continue;
        out[n++] = (u >= 32 && u <= 126) ? ch : '.';
    }
    if (n > 0) report.write("klog_%s=%s\n", tag, out);
}

void log_new_klog(Report& report, const char* tag, const MsgbufSnapshot& before, const MsgbufSnapshot& after) {
    const std::string_view b = trim_nulls_end(before);
    const std::string_view a = trim_nulls_end(after);
    if (a.empty()) {
        report.write("klog_%s_status=unavailable\n", tag);
        return;
    }

    size_t start = a.size();
    if (b.empty()) {
        start = a.size() > 2048 ? a.size() - 2048 : 0;
    } else if (a.size() >= b.size() && a.substr(0, b.size()) == b) {
        start = b.size();
    } else {
        // Circular buffer rolled: match the trailing anchor of `before` inside `after`.
        const size_t anchor_len = b.size() > 128 ? 128 : b.size();
        const std::string_view anchor = b.substr(b.size() - anchor_len);
        const size_t found = a.rfind(anchor);
        if (found != std::string_view::npos)
            start = found + anchor_len;
        else
            start = a.size() > 4096 ? a.size() - 4096 : 0;
    }

    if (start >= a.size()) {
        report.write("klog_%s_new_bytes=0\n", tag);
        static_cast<void>(report.flush());
        return;
    }

    std::string_view diff = a.substr(start);
    report.write("klog_%s_new_bytes=%zu\n", tag, diff.size());
    unsigned emitted = 0;
    constexpr unsigned MaxLines = 60;
    while (!diff.empty() && emitted < MaxLines) {
        const size_t nl = diff.find('\n');
        const std::string_view line = (nl == std::string_view::npos) ? diff : diff.substr(0, nl);
        if (!line.empty()) {
            write_sanitized_line(report, tag, line);
            ++emitted;
        }
        if (nl == std::string_view::npos) break;
        diff.remove_prefix(nl + 1);
    }
    if (!diff.empty()) report.write("klog_%s_truncated=1\n", tag);
    static_cast<void>(report.flush());
}

void log_full_training(Report& report, const char* tag) {
    FileDescriptor av{open("/dev/av_control", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    if (!av.valid()) return;
    alignas(32) uint32_t tr[16]{};
    const AvQuery qt{1, 0, tr};
    if (ioctl(av.get(), GetTraining, &qt) == 0) {
        report.write("train16_%s=%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                     tag, tr[0], tr[1], tr[2], tr[3], tr[4], tr[5], tr[6], tr[7],
                     tr[8], tr[9], tr[10], tr[11], tr[12], tr[13], tr[14], tr[15]);
        static_cast<void>(report.flush());
    }
}

MsgbufSnapshot g_klog_start;
MsgbufSnapshot g_klog_before_switch;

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

    g_klog_start = read_msgbuf();
    report_.write("klog_start_bytes=%zu\n", g_klog_start.size);

    const auto setup = controller_.configure(devices);
    if (setup == SetupResult::NormalModeUnconfirmed)
        return stop("normal_mode_unconfirmed");
    if (setup == SetupResult::Failed)
        return stop("controller_setup_failed");

    if (setup == SetupResult::EmptyPort)
        static_cast<void>(logged_notify(report_, "empty_port",
            "USB-C configured. Connect your DisplayPort adapter to the front 10Gbps port."));

    const unsigned timeout_seconds = setup == SetupResult::EmptyPort ? 60U : 30U;
    Receiver receiver{};
    if (!wait_for_receiver(receiver, timeout_seconds)) return false;

    report_.write("receiver_ready lanes=%u rate=%u\n",
                  static_cast<unsigned>(receiver.lanes),
                  static_cast<unsigned>(receiver.rate));
    log_hw_state(report_, "before_switch", true);
    log_full_training(report_, "before_switch");
    g_klog_before_switch = read_msgbuf();
    log_new_klog(report_, "setup", g_klog_start, g_klog_before_switch);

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
    static_cast<void>(report_.flush());
    log_hw_state(report_, "after_switch_0ms", false);

    if (wait_for_route(DisplayRoute::UsbC)) {
        log_hw_state(report_, "after_route_confirmed", false);
        log_full_training(report_, "after_switch");
        const auto after_switch = read_msgbuf();
        log_new_klog(report_, "switch", g_klog_before_switch, after_switch);
        return monitor_usb();
    }

    log_hw_state(report_, "route_confirm_failed", false);
    restore_hdmi();
    return stop("usb_c_selection_failed");
}

bool DisplaySession::monitor_usb() {
    report_.write("state=monitoring_usb_c diag_limit_s=%u\n", TestMonitorSeconds);
    static_cast<void>(report_.flush());
    static_cast<void>(logged_notify(report_, "monitoring",
        "USB-C selected. Monitoring the display link."));

    constexpr unsigned UnreadySampleLimit = TrainingTimeoutSeconds * 1000 / MonitorPollMs;
    unsigned unready_samples = 0;
    bool timed_out = true;
    for (unsigned elapsed = 1; elapsed <= TestMonitorSeconds; ++elapsed) {
        if (!delay_ms(MonitorPollMs)) return stop("monitor_wait_failed");
        if (display_.current_route() == DisplayRoute::Hdmi) {
            report_.write("monitor=finished reason=hdmi_already_selected sec=%u\n", elapsed);
            log_hw_state(report_, "hdmi_already_selected", false);
            return true;
        }

        Receiver current{};
        const auto link = display_.read_receiver(current);
        if (elapsed % HeartbeatIntervalSeconds == 0) {
            report_.write("heartbeat sec=%u link=%d lanes=%u rate=%u\n",
                          elapsed, static_cast<int>(link),
                          static_cast<unsigned>(current.lanes),
                          static_cast<unsigned>(current.rate));
            log_hw_state(report_, "heartbeat", false);
        }

        if (link == LinkState::Disconnected) {
            report_.write("recovery_reason=usb_c_disconnected sec=%u\n", elapsed);
            timed_out = false;
            break;
        }
        if (link == LinkState::Ready && current.valid()) {
            unready_samples = 0;
            continue;
        }

        if (++unready_samples >= UnreadySampleLimit) {
            report_.write("recovery_reason=usb_c_link_failed sec=%u\n", elapsed);
            timed_out = false;
            break;
        }
    }
    if (timed_out) report_.write("recovery_reason=diag_timeout_%us\n", TestMonitorSeconds);
    return restore_hdmi();
}

bool DisplaySession::restore_hdmi() {
    const int result = display_.select_route(DisplayRoute::Hdmi);
    const bool restored = wait_for_route(DisplayRoute::Hdmi);
    report_.write("request=hdmi result=0x%08x recovery=%s\n",
                  static_cast<unsigned>(result), restored ? "verified" : "unconfirmed");
    log_hw_state(report_, "after_hdmi", false);
    const auto after_hdmi = read_msgbuf();
    log_new_klog(report_, "hdmi", g_klog_before_switch, after_hdmi);
    static_cast<void>(logged_notify(report_, "restore_hdmi",
        restored ? "HDMI selected." : "HDMI recovery unconfirmed. Check the payload report."));
    return restored;
}

} // namespace usbc::display