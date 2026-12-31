#include "controller/usb_c_controller.hpp"

#include "hardware/ps5.hpp"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <new>
#include <string_view>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysctl.h>

extern "C" int sceVideoOutSysGetPipelineStatus(void*, void*);

namespace usbc::controller {
namespace {

using hardware::DisplayHardware;
using hardware::delay_ms;
using hardware::monotonic_ms;

struct PortList {
    uint8_t count;
    uint8_t reserved[3];
    uint8_t entries[4][4];
};

struct PortModeRequest {
    uint8_t port;
    uint8_t mode;
    uint8_t reserved[2];
};

struct ConnectionQuery {
    uint32_t port;
    uint32_t reserved;
    uint32_t* result;
};

struct ProbeEdidQuery {
    uint64_t port;
    uint8_t* data;
    uint8_t* count;
};

struct ProbePipelineQuery {
    uint32_t kind;
    uint32_t reserved1;
    uint32_t reserved2;
    uint32_t bytes;
    uint32_t* reply;
    uint64_t reserved3;
};

constexpr auto GetPorts = _IOR(0xb9, 2, PortList);
constexpr auto SetPortMode = _IOW(0xb9, 14, PortModeRequest);
constexpr auto GetPortMode = _IOWR(0xb9, 15, PortModeRequest);
constexpr auto SetSupportedDevices = _IOW(0xb9, 23, SupportedDevices);
constexpr auto GetConnection = _IOWR(0x9a, 0x20, ConnectionQuery);
constexpr auto ProbeGetEdid = _IOWR(0x9a, 0x2b, ProbeEdidQuery);
constexpr auto ProbeGetTraining = _IOWR(0x9a, 0x2d, ConnectionQuery);
constexpr auto ProbeGetPipeline = _IOW(0x82, 0x18, ProbePipelineQuery);
static_assert(GetPorts == 0x4014b902UL && SetPortMode == 0x8004b90eUL &&
              GetPortMode == 0xc004b90fUL && SetSupportedDevices == 0x8064b917UL &&
              GetConnection == 0xc0109a20UL && ProbeGetEdid == 0xc0189a2bUL &&
              ProbeGetTraining == 0xc0109a2dUL && ProbeGetPipeline == 0x80208218UL);
static_assert(offsetof(PortModeRequest, mode) == 1);

constexpr unsigned SampleIntervalMs = 250;
constexpr unsigned InitialSamples = 5;
constexpr unsigned AfterRegistrationSamples = 16;
constexpr unsigned NormalModeSamples = 8;
constexpr int64_t InitialObservationLimitMs = 3000;
constexpr int64_t AfterRegistrationLimitMs = 6000;

bool known_controller() {
    struct VersionField {
        const char* name;
        uint32_t value;
    };
    constexpr VersionField ExpectedVersion[]{
        {"major", 1}, {"minor", 24}, {"branch", 4},
        {"revision", 9182}, {"modify", 32}, {"edition", 69},
    };
    for (const auto& field : ExpectedVersion) {
        char key[64];
        std::snprintf(key, sizeof key, "machdep.aeolia.emc.version.%s", field.name);
        uint32_t value = 0;
        size_t size = sizeof value;
        if (sysctlbyname(key, &value, &size, nullptr, 0) != 0 ||
            size != sizeof value || value != field.value) return false;
    }
    return true;
}

struct StartupHistory {
    bool error = false;
    bool version_found = false;
    int version = 0;
};

int hex_digit(char character) {
    if (character >= '0' && character <= '9') return character - '0';
    if (character >= 'a' && character <= 'f') return character - 'a' + 10;
    if (character >= 'A' && character <= 'F') return character - 'A' + 10;
    return -1;
}

int hex_byte(std::string_view text) {
    const int high = hex_digit(text[0]);
    const int low = hex_digit(text[1]);
    return high < 0 || low < 0 ? -1 : high * 16 + low;
}

// Inspect only USB-C diagnostics. The kernel log is never copied into a report.
StartupHistory inspect_startup(std::string_view messages) {
    constexpr std::string_view VersionPrefix = "[USBC] GET_VERSION [OK] ";
    constexpr std::string_view VersionSuffix = " => USBC version(OK)";
    constexpr std::string_view VersionError = "[USBC][ERR] GET_VERSION [NG]";
    constexpr std::string_view ListError = "[USBC][ERR] SET_SUPPORTED_DEVICE_LIST [NG]";
    StartupHistory history;

    while (!messages.empty()) {
        const auto position = messages.find('[');
        if (position == std::string_view::npos) break;
        messages.remove_prefix(position);
        if (messages.starts_with(VersionError) || messages.starts_with(ListError)) {
            history.error = true;
        } else if (messages.starts_with(VersionPrefix)) {
            const auto version = messages.substr(VersionPrefix.size());
            const auto end = 5 + VersionSuffix.size();
            if (version.size() <= end || version[2] != '.' ||
                !version.substr(5).starts_with(VersionSuffix) ||
                (version[end] != '\r' && version[end] != '\n' && version[end] != '\0')) {
                history.error = true;
                break;
            }
            const int major = hex_byte(version);
            const int minor = hex_byte(version.substr(3));
            const int code = major * 256 + minor;
            if (major < 0 || minor < 0 || (history.version_found && history.version != code))
                history.error = true;
            history.version = code;
            history.version_found = true;
        }
        messages.remove_prefix(1);
    }
    return history;
}

bool startup_allows_configuration(Report& report) {
    size_t size = 0;
    constexpr size_t MaximumLogSize = 1024 * 1024;
    if (sysctlbyname("kern.msgbuf", nullptr, &size, nullptr, 0) != 0 ||
        size == 0 || size > MaximumLogSize) return false;

    const size_t capacity = size;
    std::unique_ptr<char[]> messages{new (std::nothrow) char[capacity]};
    if (!messages) return false;
    if (sysctlbyname("kern.msgbuf", messages.get(), &size, nullptr, 0) != 0 ||
        size == 0 || size > capacity) return false;

    const auto history = inspect_startup({messages.get(), size});
    report.write("service_version_logged=%d\n", history.version_found);
    // Boot messages roll off. An absent version leaves validation to the driver;
    // an explicit failure, conflicting version, or old service blocks writes.
    return !history.error && (!history.version_found || history.version >= 0x0103);
}

void sanitize_ascii(std::string_view input, char* out, size_t out_size) {
    size_t written = 0;
    for (const char ch : input) {
        if (written + 1 >= out_size) break;
        const auto uch = static_cast<unsigned char>(ch);
        out[written++] = (uch >= 0x20 && uch <= 0x7e) ? ch : '.';
    }
    out[written] = '\0';
}

void log_emc_and_os(Report& report) {
    constexpr const char* Fields[]{
        "major", "minor", "branch", "revision", "modify", "edition",
    };
    for (const char* name : Fields) {
        char key[64];
        std::snprintf(key, sizeof key, "machdep.aeolia.emc.version.%s", name);
        uint32_t value = 0;
        size_t size = sizeof value;
        const int rc = sysctlbyname(key, &value, &size, nullptr, 0);
        const int err = rc != 0 ? errno : 0;
        report.write("emc.%s rc=%d errno=%d size=%zu value=%u\n", name, rc, err, size, value);
    }

    char osrel[64]{};
    size_t osrel_size = sizeof(osrel) - 1;
    const int rc = sysctlbyname("kern.osrelease", osrel, &osrel_size, nullptr, 0);
    const int err = rc != 0 ? errno : 0;
    char safe[64]{};
    if (rc == 0) sanitize_ascii({osrel, osrel_size}, safe, sizeof safe);
    report.write("osrelease rc=%d errno=%d size=%zu value=%s\n", rc, err, osrel_size, safe);
}

void log_usbc_msgbuf(Report& report) {
    size_t size = 0;
    constexpr size_t MaximumLogSize = 1024 * 1024;
    const int size_rc = sysctlbyname("kern.msgbuf", nullptr, &size, nullptr, 0);
    const int size_err = size_rc != 0 ? errno : 0;
    report.write("msgbuf_size rc=%d errno=%d size=%zu\n", size_rc, size_err, size);
    if (size_rc != 0 || size == 0 || size > MaximumLogSize) return;

    const size_t capacity = size;
    std::unique_ptr<char[]> buffer{new (std::nothrow) char[capacity]};
    if (!buffer) return;
    const int read_rc = sysctlbyname("kern.msgbuf", buffer.get(), &size, nullptr, 0);
    const int read_err = read_rc != 0 ? errno : 0;
    if (read_rc != 0 || size == 0 || size > capacity) {
        report.write("msgbuf_read rc=%d errno=%d size=%zu\n", read_rc, read_err, size);
        return;
    }

    std::string_view remaining{buffer.get(), size};
    // Ring buffer: keep the newest matches, where attach events appear.
    constexpr unsigned MaxLines = 60;
    std::string_view lines[MaxLines];
    unsigned matched = 0;
    while (!remaining.empty()) {
        const auto sep = remaining.find_first_of("\r\n\0", 0, 3);
        const auto line = remaining.substr(0, sep);
        if (line.find("USBC") != std::string_view::npos ||
            line.find("usbc") != std::string_view::npos) {
            lines[matched++ % MaxLines] = line;
        }
        if (sep == std::string_view::npos) break;
        remaining.remove_prefix(sep + 1);
    }
    for (unsigned i = matched > MaxLines ? matched - MaxLines : 0; i < matched; ++i) {
        char safe[161]{};
        sanitize_ascii(lines[i % MaxLines], safe, sizeof safe);
        report.write("msgbuf_usbc=%s\n", safe);
    }
    report.write("msgbuf_usbc_lines=%u\n", matched);
}

void log_dce_and_videoout(Report& report) {
    alignas(32) uint32_t flags[8]{
        UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX,
        UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX,
    };
    const int vo_rc = sceVideoOutSysGetPipelineStatus(flags, nullptr);
    report.write("videoout_pipeline rc=%d flags=%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x\n",
                 vo_rc, flags[0], flags[1], flags[2], flags[3],
                 flags[4], flags[5], flags[6], flags[7]);

    FileDescriptor dce{open("/dev/dce", O_RDONLY)};
    const int open_err = dce.valid() ? 0 : errno;
    report.write("dce_open valid=%d errno=%d\n", dce.valid() ? 1 : 0, open_err);
    if (!dce.valid()) return;

    alignas(16) uint32_t status[4]{0, UINT32_MAX, UINT32_MAX, 0};
    const ProbePipelineQuery query{29, 0, 0, sizeof status, status, 0};
    const int ioctl_rc = ioctl(dce.get(), ProbeGetPipeline, &query);
    const int ioctl_err = ioctl_rc != 0 ? errno : 0;
    report.write("dce_pipeline rc=%d errno=%d status=%u,%u,%u,%u\n",
                 ioctl_rc, ioctl_err, status[0], status[1], status[2], status[3]);
    static_cast<void>(dce.close());
}

void log_av_control(Report& report) {
    FileDescriptor av{open("/dev/av_control", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    const int open_err = av.valid() ? 0 : errno;
    report.write("av_open valid=%d errno=%d\n", av.valid() ? 1 : 0, open_err);
    if (!av.valid()) return;

    for (uint32_t port = 0; port <= 1; ++port) {
        uint32_t state = UINT32_MAX;
        const ConnectionQuery query{port, 0, &state};
        const int rc = ioctl(av.get(), GetConnection, &query);
        const int err = rc != 0 ? errno : 0;
        report.write("av_conn port=%u rc=%d errno=%d state=%u\n", port, rc, err, state);

        if (port == 1 && rc == 0 && state == 1) {
            alignas(32) uint8_t edid_blocks[1024]{};
            uint8_t block_count = 0;
            const ProbeEdidQuery edid{1, edid_blocks, &block_count};
            const int edid_rc = ioctl(av.get(), ProbeGetEdid, &edid);
            const int edid_err = edid_rc != 0 ? errno : 0;
            report.write("av_edid port=1 rc=%d errno=%d blocks=%u\n",
                         edid_rc, edid_err, static_cast<unsigned>(block_count));

            alignas(32) uint32_t training[16]{};
            const ConnectionQuery tq{1, 0, training};
            const int tr_rc = ioctl(av.get(), ProbeGetTraining, &tq);
            const int tr_err = tr_rc != 0 ? errno : 0;
            report.write("av_training port=1 rc=%d errno=%d lanes=%u rate=%u\n",
                         tr_rc, tr_err, training[0], training[1]);
        }
    }
    static_cast<void>(av.close());
}

} // namespace

// Native front-port status. These are controller codes, not bools. The driver
// has separate codes for disconnected, attached, and negotiating states.
struct UsbCController::PortState {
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

    bool operator==(const PortState&) const = default;
};

// One port observation: the controller state together with the AV receiver
// connection read from /dev/av_control.
struct UsbCController::PortSample {
    PortState state;
    bool video_connected;
};

bool UsbCController::open_devices() {
    controller_ = FileDescriptor{open("/dev/usbc", O_RDWR | O_NONBLOCK | O_NOFOLLOW)};
    if (!controller_.valid()) {
        report_.write("open_usbc_errno=%d\n", errno);
        return false;
    }
    av_control_ = FileDescriptor{open("/dev/av_control", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    struct stat attributes{};
    if (!av_control_.valid() || fstat(controller_.get(), &attributes) != 0 ||
        !S_ISCHR(attributes.st_mode) || (attributes.st_mode & 0777) != 0600) {
        report_.write("setup=unexpected_device\n");
        return false;
    }
    if (display_.current_route() != DisplayRoute::Hdmi || !display_.hdmi_ready()) {
        report_.write("setup=route_changed\n");
        return false;
    }

    constexpr PortList expected{.count = 1, .reserved = {}, .entries = {{0, 1, 0, 0}}};
    PortList ports{};
    if (ioctl(controller_.get(), GetPorts, &ports) != 0 ||
        std::memcmp(&ports, &expected, sizeof ports) != 0) {
        report_.write("port_error=layout\n");
        return false;
    }
    return true;
}

std::optional<UsbCController::Mode> UsbCController::read_mode() const {
    PortModeRequest request{};
    if (ioctl(controller_.get(), GetPortMode, &request) != 0 ||
        request.port != 0 || request.reserved[0] != 0 || request.reserved[1] != 0)
        return std::nullopt;
    return static_cast<Mode>(request.mode);
}

std::optional<UsbCController::PortSample> UsbCController::read_sample() const {
    PortState state{};
    constexpr auto GetState = _IOWR(0xb9, 13, PortState);
    static_assert(sizeof(PortState) == 12 && GetState == 0xc00cb90dUL);
    if (ioctl(controller_.get(), GetState, &state) != 0) return std::nullopt;

    uint32_t connection = UINT32_MAX;
    const ConnectionQuery query{1, 0, &connection};
    if (ioctl(av_control_.get(), GetConnection, &query) != 0 || connection > 1)
        return std::nullopt;
    return PortSample{state, connection == 1};
}

int UsbCController::set_mode(Mode mode) const {
    const PortModeRequest request{0, static_cast<uint8_t>(mode), {0, 0}};
    return ioctl(controller_.get(), SetPortMode, &request);
}

SetupResult UsbCController::classify(const PortState& state, bool video_connected) {
    if (state.port != 0 || state.reserved[0] != 0 || state.reserved[1] != 0)
        return SetupResult::Failed;
    if (video_connected || state.alternate_mode == 2) return SetupResult::LinkTraining;

    constexpr PortState empty{
        .port = 0, .connection = 1, .type = 0, .vconn = 1, .power = 1,
        .mux = 1, .orientation = 1, .alternate_mode = 1,
        .pin_assignment = 1, .hotplug_detect = 1, .reserved = {},
    };
    const PortState attached{
        .port = 0, .connection = 3, .type = 1, .vconn = 1, .power = 2,
        .mux = 2, .orientation = state.orientation, .alternate_mode = 1,
        .pin_assignment = 1, .hotplug_detect = 1, .reserved = {},
    };
    if (state == empty) return SetupResult::EmptyPort;
    if ((state.orientation == 1 || state.orientation == 2) && state == attached)
        return SetupResult::AdapterAttached;
    return SetupResult::Failed;
}

void UsbCController::log_port(unsigned sample, const PortState& state, bool video_connected) const {
    report_.write("sample=%u conn=%u type=%u vconn=%u power=%u mux=%u orientation=%u "
                  "alt=%u pin=%u hpd=%u av=%d\n", sample, state.connection, state.type,
                  state.vconn, state.power, state.mux, state.orientation,
                  state.alternate_mode, state.pin_assignment, state.hotplug_detect, video_connected);
}

SetupResult UsbCController::observe_port(PortState& initial, Observation phase) {
    const bool after_registration = phase == Observation::AfterRegistration;
    const unsigned samples = after_registration ? AfterRegistrationSamples : InitialSamples;
    const int64_t limit = after_registration ? AfterRegistrationLimitMs : InitialObservationLimitMs;
    const int64_t start = monotonic_ms();
    if (start < 0) return SetupResult::Failed;

    int64_t first_sample = -1;
    int64_t last_sample = start;
    SetupResult result = SetupResult::Failed;
    for (unsigned sample = 0; sample < samples; ++sample) {
        if ((sample > 0 || after_registration) && !delay_ms(SampleIntervalMs))
            return SetupResult::Failed;

        const auto mode = read_mode();
        if (!mode) {
            report_.write("port_error=mode_read_failed\n");
            return SetupResult::Failed;
        }
        if (*mode != Mode::Normal) {
            report_.write("port_error=not_normal_mode\n");
            return SetupResult::Failed;
        }

        const auto reading = read_sample();
        if (!reading) {
            report_.write("port_error=state_read_failed\n");
            return SetupResult::Failed;
        }

        result = classify(reading->state, reading->video_connected);
        if (!after_registration && sample == 0) initial = reading->state;
        const bool changed = reading->state != initial;
        if (!after_registration || sample == 0 || sample == samples - 1 || changed || reading->video_connected)
            log_port(sample + (after_registration ? InitialSamples + 1 : 1),
                     reading->state, reading->video_connected);
        if (result == SetupResult::LinkTraining) return result;
        if (changed || result == SetupResult::Failed) {
            report_.write("port_error=changed_or_unknown\n");
            return SetupResult::Failed;
        }

        const int64_t now = monotonic_ms();
        if (now < last_sample || now - start > limit) return SetupResult::Failed;
        if (sample == 0) first_sample = now;
        last_sample = now;
    }
    return last_sample - first_sample >= 1000 ? result : SetupResult::Failed;
}

SetupResult UsbCController::recheck_before_write(const PortState& initial) {
    if (!report_.flush()) return SetupResult::Failed;
    if (display_.current_route() != DisplayRoute::Hdmi) {
        report_.write("port_error=hdmi_not_selected\n");
        return SetupResult::Failed;
    }
    if (!display_.hdmi_ready()) {
        report_.write("port_error=hdmi_baseline_changed\n");
        return SetupResult::Failed;
    }
    const auto mode = read_mode();
    if (!mode) {
        report_.write("port_error=mode_read_failed\n");
        return SetupResult::Failed;
    }
    if (*mode != Mode::Normal) {
        report_.write("port_error=not_normal_mode\n");
        return SetupResult::Failed;
    }
    const auto reading = read_sample();
    if (!reading) {
        report_.write("port_error=state_read_failed\n");
        return SetupResult::Failed;
    }
    const auto result = classify(reading->state, reading->video_connected);
    if (result == SetupResult::LinkTraining) return result;
    if (reading->state != initial) {
        report_.write("port_error=attachment_changed\n");
        return SetupResult::Failed;
    }
    return result;
}

SetupResult UsbCController::reconnect_adapter() {
    const int detect = set_mode(Mode::DetectOnly);
    const int detect_error = detect != 0 ? errno : 0;
    const bool waited = detect == 0 && delay_ms(1000);
    int normal = set_mode(Mode::Normal);
    const int normal_error = normal != 0 ? errno : 0;
    bool retried = normal != 0;
    if (retried) {
        (void)delay_ms(SampleIntervalMs);
        normal = set_mode(Mode::Normal);
    }

    unsigned last_mode = 0;
    bool verified = false;
    for (unsigned sample = 0; sample < NormalModeSamples; ++sample) {
        (void)delay_ms(SampleIntervalMs);
        const auto observed = read_mode();
        if (!observed) continue;
        last_mode = static_cast<unsigned>(*observed);
        if (*observed == Mode::Normal) {
            verified = true;
            break;
        }
        if (*observed == Mode::DetectOnly && sample >= 3 && sample < NormalModeSamples - 1 && !retried) {
            retried = true;
            normal = set_mode(Mode::Normal);
        }
    }
    report_.write("request=detect mode=3 rc=%d errno=%d waited=%d\n", detect, detect_error, waited);
    report_.write("request=normal mode=5 rc=%d first_errno=%d retried=%d\n", normal, normal_error, retried);
    report_.write("verified_normal=%d last_mode=%u\n", verified, last_mode);
    if (!verified) return SetupResult::NormalModeUnconfirmed;
    return detect != 0 || normal != 0 || !waited ? SetupResult::Failed : SetupResult::AdapterAttached;
}

SetupResult UsbCController::prepare(const SupportedDevices& devices) {
    PortState initial{};
    auto result = observe_port(initial, Observation::BeforeRegistration);
    if (result == SetupResult::LinkTraining) report_.write("setup=link_starting no_write=1\n");
    if (result != SetupResult::AdapterAttached && result != SetupResult::EmptyPort) return result;
    report_.write("setup=%s\n", result == SetupResult::EmptyPort ? "empty" : "attached");

    const auto checked = recheck_before_write(initial);
    if (checked != result) return checked;
    SupportedDevices request = devices;
    const int status = ioctl(controller_.get(), SetSupportedDevices, &request);
    const int error = status != 0 ? errno : 0;
    report_.write("list_request=%d errno=%d readback=unavailable\n", status, error);
    if (status != 0) return SetupResult::Failed;

    if (result == SetupResult::AdapterAttached)
        result = observe_port(initial, Observation::AfterRegistration);
    if (result != SetupResult::AdapterAttached) return result;
    result = recheck_before_write(initial);
    return result == SetupResult::AdapterAttached ? reconnect_adapter() : result;
}

SetupResult UsbCController::configure(const SupportedDevices& devices) {
    static_cast<void>(devices);
    report_.write("probe_mode=read_only\n");
    log_emc_and_os(report_);
    report_.write("known_controller_1160=%d\n", known_controller() ? 1 : 0);
    report_.write("startup_allows_config=%d\n", startup_allows_configuration(report_) ? 1 : 0);
    static_cast<void>(report_.flush());
    log_usbc_msgbuf(report_);
    static_cast<void>(report_.flush());
    log_dce_and_videoout(report_);
    static_cast<void>(report_.flush());
    log_av_control(report_);
    static_cast<void>(report_.flush());

    FileDescriptor usbc_ro{open("/dev/usbc", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    const int ro_err = usbc_ro.valid() ? 0 : errno;
    report_.write("usbc_open_ro valid=%d errno=%d\n", usbc_ro.valid() ? 1 : 0, ro_err);
    static_cast<void>(usbc_ro.close());

    FileDescriptor usbc{open("/dev/usbc", O_RDWR | O_NONBLOCK | O_NOFOLLOW)};
    const int rw_err = usbc.valid() ? 0 : errno;
    report_.write("usbc_open_rw valid=%d errno=%d\n", usbc.valid() ? 1 : 0, rw_err);
    if (!usbc.valid()) {
        usbc = FileDescriptor{open("/dev/usbc", O_RDONLY | O_NONBLOCK | O_NOFOLLOW)};
    }
    if (!usbc.valid()) return SetupResult::Failed;

    struct stat attrs{};
    const int st_rc = fstat(usbc.get(), &attrs);
    const int st_err = st_rc != 0 ? errno : 0;
    report_.write("usbc_fstat rc=%d errno=%d is_chr=%d mode=0%o\n",
                  st_rc, st_err, st_rc == 0 && S_ISCHR(attrs.st_mode) ? 1 : 0,
                  st_rc == 0 ? static_cast<unsigned>(attrs.st_mode & 0777) : 0U);

    PortList ports{};
    const int gp_rc = ioctl(usbc.get(), GetPorts, &ports);
    const int gp_err = gp_rc != 0 ? errno : 0;
    report_.write("get_ports rc=%d errno=%d count=%u e0=%u,%u,%u,%u e1=%u,%u,%u,%u e2=%u,%u,%u,%u e3=%u,%u,%u,%u\n",
                  gp_rc, gp_err, ports.count,
                  ports.entries[0][0], ports.entries[0][1], ports.entries[0][2], ports.entries[0][3],
                  ports.entries[1][0], ports.entries[1][1], ports.entries[1][2], ports.entries[1][3],
                  ports.entries[2][0], ports.entries[2][1], ports.entries[2][2], ports.entries[2][3],
                  ports.entries[3][0], ports.entries[3][1], ports.entries[3][2], ports.entries[3][3]);

    const bool valid_port_count = gp_rc == 0 && ports.count > 0 && ports.count <= 4;
    const unsigned port_count = valid_port_count ? static_cast<unsigned>(ports.count) : 1U;
    for (unsigned p = 0; p < port_count; ++p) {
        const uint8_t port_id = valid_port_count ? ports.entries[p][0] : 0;

        PortModeRequest mode_req{};
        mode_req.port = port_id;
        const int gm_rc = ioctl(usbc.get(), GetPortMode, &mode_req);
        const int gm_err = gm_rc != 0 ? errno : 0;
        report_.write("get_port_mode idx=%u req_port=%u rc=%d errno=%d port=%u mode=%u r0=%u r1=%u\n",
                      p, static_cast<unsigned>(port_id), gm_rc, gm_err,
                      mode_req.port, mode_req.mode,
                      mode_req.reserved[0], mode_req.reserved[1]);

        PortState state{};
        state.port = port_id;
        constexpr auto GetState = _IOWR(0xb9, 13, PortState);
        static_assert(sizeof(PortState) == 12 && GetState == 0xc00cb90dUL);
        const int gs_rc = ioctl(usbc.get(), GetState, &state);
        const int gs_err = gs_rc != 0 ? errno : 0;
        report_.write("get_state idx=%u req_port=%u rc=%d errno=%d port=%u conn=%u type=%u vconn=%u power=%u "
                      "mux=%u orientation=%u alt=%u pin=%u hpd=%u r0=%u r1=%u\n",
                      p, static_cast<unsigned>(port_id), gs_rc, gs_err,
                      state.port, state.connection, state.type, state.vconn,
                      state.power, state.mux, state.orientation, state.alternate_mode,
                      state.pin_assignment, state.hotplug_detect,
                      state.reserved[0], state.reserved[1]);
    }

    static_cast<void>(usbc.close());
    static_cast<void>(report_.flush());
    return SetupResult::Failed;
}

} // namespace usbc::controller