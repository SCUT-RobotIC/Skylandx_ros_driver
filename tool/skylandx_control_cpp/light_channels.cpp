#include "light_channels.h"

#include <algorithm>
#include <iostream>
#include <numeric>
#include <stdexcept>

namespace skylandx {
namespace {
constexpr uint16_t kUplinkKey = 0x0043;
constexpr uint16_t kChannel0Bit = 0x0040;
constexpr uint16_t kChannel1Bit = 0x0080;
constexpr uint16_t kLightMask = kChannel0Bit | kChannel1Bit;
constexpr std::size_t kUpperHeaderSize = 29;
constexpr std::size_t kUpperParameterSize = 512;
constexpr uint8_t kWrite = 0, kRead = 1, kSaveUpper = 2, kApply = 6;

Bytes parameter_index(uint16_t index) {
    Bytes value;
    append_u16(value, index);
    return value;
}

uint16_t checksum(const Bytes& bytes, std::size_t size) {
    return static_cast<uint16_t>(std::accumulate(bytes.begin(), bytes.begin() + size, 0u));
}

// 内层帧沿用独立长度和 16 位字节和，外层控制帧仍由 UDP 控制工具封装。
Bytes upper_request(uint8_t method, const Bytes& data) {
    Bytes body(4, 2);
    append_u16(body, static_cast<uint16_t>(kUpperHeaderSize + data.size() + 2));
    body.insert(body.end(), {0, 1, 0x20, 0x24, 0x09, 0x11});
    body.insert(body.end(), 16, 0);
    body.push_back(method);
    body.insert(body.end(), data.begin(), data.end());
    append_u16(body, checksum(body, body.size()));
    return body;
}

Bytes upper_data(const Bytes& ack, uint8_t method, std::size_t expected_size) {
    const auto error = upper_error(ack.data(), ack.size());
    if (!error.empty()) throw std::runtime_error(error);
    if (ack.size() != kUpperHeaderSize + expected_size + 2) {
        throw std::runtime_error("Invalid upper ACK length");
    }
    if (!valid_upper_ack_header(ack.data(), ack.size()) || ack[28] != method) {
        throw std::runtime_error("Invalid upper ACK header");
    }
    const auto footer = ack.size() - 2;
    if (!upper_checksum_matches(ack.data(), ack.size()) && !upper_checksum_matches(ack.data(), ack.size(), true)) {
        throw std::runtime_error("Upper ACK checksum mismatch");
    }
    return Bytes(ack.begin() + kUpperHeaderSize, ack.begin() + footer);
}

void print_channels(std::ostream& out, const char* label, uint16_t enables) {
    out << label << " channel0=" << ((enables & kChannel0Bit) ? "on" : "off")
        << " channel1=" << ((enables & kChannel1Bit) ? "on" : "off") << std::endl;
}
}  // namespace

Bytes make_uplink_request(bool enabled) {
    Bytes body{1, 0, 0, 0};
    append_item(body, kUplinkKey, Bytes{static_cast<uint8_t>(enabled)});
    return body;
}

void run_light_channels(const Exchange& exchange, int timeout_ms,
                        std::optional<LightChannels> desired, std::ostream& out) {
    const auto uplink = [&](bool enabled) {
        return exchange(kConfigure, make_uplink_request(enabled), timeout_ms);
    };
    const Bytes success{0, 0, 0};
    const auto upper = [&](uint8_t method, const Bytes& data, std::size_t ack_size) {
        const auto timeout = method == kSaveUpper ? std::max(10000, timeout_ms) : timeout_ms;
        return upper_data(exchange(kUpperControl, upper_request(method, data), timeout), method, ack_size);
    };
    const auto read = [&]() {
        auto data = upper(kRead, parameter_index(0), 2 + kUpperParameterSize);
        if (read_u16(data.data()) != 0) throw std::runtime_error("Unexpected upper parameter number");
        data.erase(data.begin(), data.begin() + 2);
        return data;
    };

    std::string phase = "open_uplink";
    std::string failure;
    bool close_uplink = true;
    try {
        const auto ack = uplink(true);
        if (ack != success) {
            close_uplink = ack.size() != success.size();
            throw std::runtime_error("Uplink switch rejected or malformed ACK: " + hex(ack));
        }
        phase = desired ? "read_baseline" : "read_channels";
        const auto original = read();
        const auto before = read_u16(original.data());
        if (desired) {
            print_channels(out, "before", before);
            const uint16_t bits = (desired->channel0 ? kChannel0Bit : 0) |
                                  (desired->channel1 ? kChannel1Bit : 0);
            const uint16_t requested = (before & ~kLightMask) | bits;
            print_channels(out, "requested", requested);
            // 只修改出光位，保留参数块的其余位和字节。
            auto write = parameter_index(0);
            append_u16(write, requested);
            write.insert(write.end(), original.begin() + 2, original.end());
            phase = "write_parameter_0";
            if (upper(kWrite, write, 3) != Bytes{0, 0, 1}) {
                throw std::runtime_error("Upper parameter 0 write was rejected");
            }
            // 出光设置只修改顶部参数 0，因此只提交这一块。
            phase = "save_parameter_0";
            if (upper(kSaveUpper, parameter_index(0), 3) != Bytes{0, 0, 1}) {
                throw std::runtime_error("Upper parameter 0 Save was rejected");
            }
            phase = "apply_parameters";
            if (upper(kApply, {}, 1) != Bytes{1}) {
                throw std::runtime_error("Applying upper parameters was rejected");
            }
            phase = "readback";
            const auto actual = read();
            const auto enables = read_u16(actual.data());
            print_channels(out, "readback", enables);
            if ((enables & kLightMask) != bits) {
                throw std::runtime_error("Readback differs from requested light switches");
            }
        } else {
            print_channels(out, "readback", before);
        }
    } catch (const std::exception& error) {
        failure = phase + ": " + error.what();
    }
    // 开启 ACK 丢失时设备可能已切换，结束时也尝试关闭上行光通信。
    if (close_uplink) {
        try {
            const auto ack = uplink(false);
            if (ack != success) {
                throw std::runtime_error("Uplink switch rejected or malformed ACK: " + hex(ack));
            }
        } catch (const std::exception& error) {
            if (!failure.empty()) failure += " | ";
            failure += std::string("close_uplink: ") + error.what();
        }
    }
    if (!failure.empty()) throw std::runtime_error(failure);
    out << (desired ? "[OK] saved_and_read_back" : "[OK] Light channels read") << '\n';
}

}  // namespace skylandx
