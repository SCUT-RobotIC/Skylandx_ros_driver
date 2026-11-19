#include "protocol.h"

#include <cctype>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace skylandx {
namespace {
// CRC16/CCITT-FALSE：初值 0xFFFF，多项式 0x1021，不反射、不做最终异或。
// 控制头只取前 18 字节计算，排除 CRC 字段本身及后面的命令体。
uint16_t crc16(const uint8_t* data, std::size_t size) {
    uint16_t crc = 0xffff;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// CRC32：使用反射多项式 0xEDB88320，初值及最终异或均为 0xFFFFFFFF。
// 此处用于控制命令体；空命令体的协议值由组包函数显式写为 0。
uint32_t crc32(const uint8_t* data, std::size_t size, uint32_t initial = 0xffffffff) {
    uint32_t crc = initial;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xedb88320 : crc >> 1;
        }
    }
    return ~crc;
}
}  // namespace

uint16_t read_u16(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) | static_cast<uint16_t>(data[1] << 8);
}

uint32_t read_u32(const uint8_t* data) {
    return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
}

void append_u16(Bytes& data, uint16_t value) {
    data.push_back(static_cast<uint8_t>(value));
    data.push_back(static_cast<uint8_t>(value >> 8));
}

void append_u32(Bytes& data, uint32_t value) {
    for (int shift = 0; shift < 32; shift += 8) {
        data.push_back(static_cast<uint8_t>(value >> shift));
    }
}

void append_item(Bytes& data, uint16_t key, const Bytes& value) {
    // 预留控制头、4 字节参数前缀和 4 字节 KeyValue 头；总长在最终组包时再检查。
    if (value.size() > kMaxPacketSize - kHeaderSize - 8) {
        throw std::runtime_error("Key value exceeds control packet limit");
    }
    append_u16(data, key);
    append_u16(data, static_cast<uint16_t>(value.size()));
    data.insert(data.end(), value.begin(), value.end());
}

// 封装控制头和 CRC / Pack the control header and CRCs.
Bytes make_packet(uint32_t sequence, uint16_t command, const Bytes& payload) {
    if (command != kConfigure && command != kQuery && command != kSave && command != kUpperControl) {
        throw std::runtime_error("Command not enabled");
    }
    if (payload.size() > kMaxPacketSize - kHeaderSize) {
        throw std::runtime_error("Control packet exceeds 1400 bytes");
    }
    // 头字段偏移：0=SOF，1=版本，2=总长，4=序号，8=命令 ID。
    // 后续偏移：10=命令类型，11=发送方，12..17=保留，18=CRC16，20=CRC32。
    Bytes packet{0xaa, 0x00};
    append_u16(packet, static_cast<uint16_t>(kHeaderSize + payload.size()));
    append_u32(packet, sequence);
    append_u16(packet, command);
    packet.insert(packet.end(), 8, 0);  // REQ=0、主机=0，随后 6 字节保留位清零。
    // 此时恰好有 18 字节；先计算头校验，再追加命令体校验和命令体。
    append_u16(packet, crc16(packet.data(), packet.size()));
    append_u32(packet, payload.empty() ? 0 : crc32(payload.data(), payload.size()));
    packet.insert(packet.end(), payload.begin(), payload.end());
    return packet;
}

// 校验完整控制帧 / Validate a complete control frame.
bool valid_packet(const uint8_t* packet, std::size_t size) {
    // 先核对最小长度再访问头字段；声明总长必须与本次实际收到的 UDP 长度一致。
    if (size < kHeaderSize || size > kMaxPacketSize || packet[0] != 0xaa || packet[1] != 0 ||
        read_u16(packet + 2) != size || read_u16(packet + 18) != crc16(packet, 18)) {
        return false;
    }
    // 控制包的 CRC32 仅覆盖命令体，不覆盖头部；空命令体要求校验字段为 0。
    const auto* body = packet + kHeaderSize;
    const auto payload_size = size - kHeaderSize;
    const auto expected = read_u32(packet + 20);
    const auto standard = crc32(body, payload_size);
    if (expected == standard) return true;

    // 实测顶部 ACK 的 CRC32 加入最后一个字节两次，内层求和少算一个字节。
    return payload_size > 0 && read_u16(packet + 8) == kUpperControl && packet[10] == 1 && packet[11] == 1 &&
           expected == crc32(body + payload_size - 1, 1, ~standard) &&
           ((valid_upper_ack_header(body, payload_size) && upper_checksum_matches(body, payload_size, true)) ||
            !upper_error(body, payload_size).empty());
}

bool valid_upper_ack_header(const uint8_t* body, std::size_t size) {
    if (size != 32 && size != 34 && size != 545) return false;
    if (read_u32(body) != 0x02020202 || read_u16(body + 4) != size) return false;
    switch (body[28]) {
        case 0:  // 写入
        case 2:  // 保存
            return size == 34;
        case 1: return size == 545;  // 读取
        case 6: return size == 32;   // 执行
        default: return false;
    }
}

bool upper_checksum_matches(const uint8_t* body, std::size_t size, bool single_byte_short) {
    const auto excluded = single_byte_short ? 3u : 2u;
    if (size < excluded) return false;
    const auto sum = std::accumulate(body, body + size - excluded, 0u);
    return read_u16(body + size - 2) == static_cast<uint16_t>(sum);
}

std::string upper_error(const uint8_t* body, std::size_t size) {
    if (size == 1) return "Upper command returned status 0x" + hex(body, size);
    if (size == 14 || size == 15) {
        const std::string text(reinterpret_cast<const char*>(body), size);
        if (text == "RECEIVE TIMEOU" || text == "RECEIVE TIMEOUT") {
            return "Device reported an upper receive timeout";
        }
    }
    return {};
}

std::string hex(const uint8_t* data, std::size_t size) {
    std::ostringstream out;
    out << std::hex << std::setfill('0');
    for (std::size_t i = 0; i < size; ++i) {
        if (i) out << ' ';
        out << std::setw(2) << static_cast<unsigned>(data[i]);
    }
    return out.str();
}

std::string hex(const Bytes& data) { return hex(data.data(), data.size()); }

}  // namespace skylandx
