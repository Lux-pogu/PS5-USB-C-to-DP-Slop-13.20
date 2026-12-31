#include "config/device_configuration.hpp"

#include "core/file_descriptor.hpp"

#include <array>
#include <cerrno>
#include <charconv>
#include <string_view>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace usbc::config {
namespace {

constexpr size_t MaxConfigBytes = 1024;
constexpr unsigned ReferenceDeviceCount = 3;
constexpr unsigned MaxCustomDevices = 5;

// Reference entries from ps5-linux/ps5-linux-patches at 9bad84f9.
// This replaces the controller's list; its original entries cannot be read back.
constexpr SupportedDevices ReferenceDevices{
    .count = ReferenceDeviceCount,
    .entries = {
        {0x054c, 0x0cde, 0x0cde, 0, 2},
        {0x054c, 0x0d6b, 0x0d75, 0, 0},
        {0x05e3, 0x0000, 0xffff, 0, 0},
    },
};
// Anker 6-in-1 USB-C hub (Steam Deck edition). PD identity read from its
// own ID Header / Product VDOs (id_header=0x6c60048d, product=0x52120100),
// via /sys/class/typec on a rooted Pixel 9 Pro XL - not the 05e3:0626
// Genesys Logic ID the same hub reports for its separate USB data chip.
constexpr SupportedDevice DefaultAdapter{0x048d, 0x5212, 0x5212, 0, 0};

bool read_configuration(Report& report, std::string_view path,
                        std::array<char, MaxConfigBytes + 1>& buffer,
                        std::string_view& text) {
    FileDescriptor file(::open(path.data(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK));
    if (!file.valid()) {
        report.write("config_error=open path=%.*s errno=%d\n",
                     static_cast<int>(path.size()), path.data(), errno);
        return false;
    }

    struct stat status{};
    if (::fstat(file.get(), &status) != 0 || !S_ISREG(status.st_mode) ||
        status.st_size <= 0 || status.st_size > static_cast<off_t>(MaxConfigBytes)) {
        report.write("config_error=expected_regular_file bytes=1..%zu\n", MaxConfigBytes);
        return false;
    }

    size_t length = 0;
    while (length < buffer.size()) {
        const ssize_t received = ::read(file.get(), buffer.data() + length,
                                        buffer.size() - length);
        if (received < 0) {
            if (errno == EINTR) continue;
            report.write("config_error=read errno=%d\n", errno);
            return false;
        }
        if (received == 0) break;
        length += static_cast<size_t>(received);
    }

    // The extra byte detects growth beyond the limit. Reading to EOF also
    // catches a file that shrank or grew after the initial size check.
    if (length != static_cast<size_t>(status.st_size)) {
        report.write("config_error=file_size_changed\n");
        return false;
    }
    if (!file.close()) {
        report.write("config_error=close errno=%d\n", errno);
        return false;
    }

    text = {buffer.data(), length};
    if (text.find('\0') != std::string_view::npos) {
        report.write("config_error=embedded_null\n");
        return false;
    }
    return true;
}

std::string_view trim_line(std::string_view line) {
    line = line.substr(0, line.find('#'));
    const auto first = line.find_first_not_of(" \t\r");
    if (first == std::string_view::npos) return {};
    const auto last = line.find_last_not_of(" \t\r");
    return line.substr(first, last - first + 1);
}

bool parse_hex_id(std::string_view text, uint16_t& id) {
    if (text.size() != 4 || text.starts_with("0x")) return false;
    unsigned value = 0;
    const auto [parsed, error] = std::from_chars(text.data(), text.data() + text.size(), value, 16);
    if (error != std::errc{} || parsed != text.data() + text.size()) return false;
    id = static_cast<uint16_t>(value);
    return true;
}

bool add_adapter(Report& report, std::string_view line, unsigned line_number,
                 SupportedDevices& devices) {
    if (line.size() != 9 || line[4] != ':') {
        report.write("config_error=expected_VID:PID line=%u\n", line_number);
        return false;
    }
    if (devices.count == ReferenceDeviceCount + MaxCustomDevices) {
        report.write("config_error=too_many_adapters line=%u maximum=%u\n",
                     line_number, MaxCustomDevices);
        return false;
    }

    uint16_t vendor{}, product{};
    if (!parse_hex_id(line.substr(0, 4), vendor) ||
        !parse_hex_id(line.substr(5, 4), product) || vendor == 0 || vendor == 0xffff) {
        report.write("config_error=invalid_id line=%u\n", line_number);
        return false;
    }
    for (unsigned index = 0; index < devices.count; ++index) {
        const auto& device = devices.entries[index];
        if (device.vendor_id == vendor && product >= device.product_min &&
            product <= device.product_max) {
            report.write("config_error=already_covered line=%u adapter=%04x:%04x\n",
                         line_number, vendor, product);
            return false;
        }
    }

    devices.entries[devices.count++] = {vendor, product, product, 0, 0};
    report.write("configured_adapter=%04x:%04x\n", vendor, product);
    return true;
}

} // namespace

bool DeviceConfiguration::load(Report& report, std::optional<std::string_view> path,
                               SupportedDevices& devices) {
    auto configured = ReferenceDevices;
    if (!path) {
        configured.entries[configured.count++] = DefaultAdapter;
        report.write("configuration=builtin adapter=048d:5212\n");
        devices = configured;
        return true;
    }

    std::array<char, MaxConfigBytes + 1> buffer{};
    std::string_view text;
    if (!read_configuration(report, *path, buffer, text)) return false;

    unsigned line_number = 0;
    while (!text.empty()) {
        const auto newline = text.find('\n');
        const auto line = trim_line(text.substr(0, newline));
        ++line_number;
        if (!line.empty() && !add_adapter(report, line, line_number, configured)) return false;
        if (newline == std::string_view::npos) break;
        text.remove_prefix(newline + 1);
    }

    if (configured.count == ReferenceDeviceCount) {
        report.write("config_error=no_adapters\n");
        return false;
    }
    devices = configured;
    return true;
}

} // namespace usbc::config