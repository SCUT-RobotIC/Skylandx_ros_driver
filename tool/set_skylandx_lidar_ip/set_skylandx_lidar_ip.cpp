#include <arpa/inet.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

constexpr uint16_t kDiscoveryPort = 56000;
constexpr uint16_t kHostCommandPort = 56101;
constexpr uint16_t kSearchCommand = 0x0000;
constexpr uint16_t kWorkModeControlCommand = 0x0100;
constexpr uint16_t kSaveCommand = 0x0210;
constexpr std::size_t kHeaderSize = 24;

struct Device {
    std::string ip;
    std::string serial;
    uint16_t command_port = 0;
};

bool parse_ipv4(const std::string &text, std::array<uint8_t, 4> &bytes) {
    in_addr address{};
    if (inet_pton(AF_INET, text.c_str(), &address) != 1) {
        return false;
    }
    const auto *raw = reinterpret_cast<const uint8_t *>(&address.s_addr);
    std::copy(raw, raw + bytes.size(), bytes.begin());
    return true;
}

bool is_ipv4(const std::string &text) {
    in_addr address{};
    return inet_pton(AF_INET, text.c_str(), &address) == 1;
}

bool save_discovered_target_ip(const std::string &ip) {
    const std::string config_path = "config.yaml";
    const std::string temporary_path = config_path + ".tmp";
    std::ifstream input(config_path);
    if (!input) {
        std::cerr << "[ERROR] Could not open relative config path: " << config_path << std::endl;
        return false;
    }

    std::vector<std::string> lines;
    std::string line;
    bool key_found = false;
    while (std::getline(input, line)) {
        const std::size_t separator = line.find(':');
        if (separator != std::string::npos) {
            const std::string key = line.substr(0, separator);
            const std::size_t first = key.find_first_not_of(" \t");
            const std::size_t last = key.find_last_not_of(" \t");
            if (first != std::string::npos && key.substr(first, last - first + 1) == "target_lidar_ip") {
                line = "target_lidar_ip: " + ip;
                key_found = true;
            }
        }
        lines.push_back(line);
    }
    if (!input.eof() || !key_found) {
        std::cerr << "[ERROR] Could not read target_lidar_ip from relative config path: "
                  << config_path << std::endl;
        return false;
    }

    std::ofstream output(temporary_path, std::ios::trunc);
    if (!output) {
        std::cerr << "[ERROR] Could not write temporary config file: " << temporary_path << std::endl;
        return false;
    }
    for (const auto &config_line : lines) {
        output << config_line << '\n';
    }
    output.close();
    if (!output || std::rename(temporary_path.c_str(), config_path.c_str()) != 0) {
        std::remove(temporary_path.c_str());
        std::cerr << "[ERROR] Could not save discovered target IP to " << config_path << std::endl;
        return false;
    }
    return true;
}

bool is_valid_netmask(const std::array<uint8_t, 4> &mask) {
    const uint32_t value = (static_cast<uint32_t>(mask[0]) << 24) |
                           (static_cast<uint32_t>(mask[1]) << 16) |
                           (static_cast<uint32_t>(mask[2]) << 8) |
                           static_cast<uint32_t>(mask[3]);
    if (value == 0 || value == 0xffffffff) {
        return false;
    }
    const uint32_t inverse = ~value;
    return (inverse & (inverse + 1)) == 0;
}

uint16_t read_u16_le(const uint8_t *data) {
    return static_cast<uint16_t>(data[0]) |
           static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);
}

uint32_t read_u32_le(const uint8_t *data) {
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

void append_u16_le(std::vector<uint8_t> &packet, uint16_t value) {
    packet.push_back(static_cast<uint8_t>(value & 0xff));
    packet.push_back(static_cast<uint8_t>(value >> 8));
}

void append_u32_le(std::vector<uint8_t> &packet, uint32_t value) {
    packet.push_back(static_cast<uint8_t>(value & 0xff));
    packet.push_back(static_cast<uint8_t>((value >> 8) & 0xff));
    packet.push_back(static_cast<uint8_t>((value >> 16) & 0xff));
    packet.push_back(static_cast<uint8_t>((value >> 24) & 0xff));
}

uint16_t crc16_ccitt(const uint8_t *data, std::size_t size) {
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

uint32_t crc32_ieee(const uint8_t *data, std::size_t size) {
    uint32_t crc = 0xffffffff;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xedb88320 : crc >> 1;
        }
    }
    return ~crc;
}

std::vector<uint8_t> make_packet(uint32_t sequence, uint16_t command, uint8_t command_type,
                                uint8_t sender_type, const std::vector<uint8_t> &payload) {
    std::vector<uint8_t> packet;
    packet.reserve(kHeaderSize + payload.size());
    packet.push_back(0xaa);
    packet.push_back(0x00);
    append_u16_le(packet, static_cast<uint16_t>(kHeaderSize + payload.size()));
    append_u32_le(packet, sequence);
    append_u16_le(packet, command);
    packet.push_back(command_type);
    packet.push_back(sender_type);
    packet.insert(packet.end(), 6, 0);
    append_u16_le(packet, crc16_ccitt(packet.data(), packet.size()));
    append_u32_le(packet, payload.empty() ? 0 : crc32_ieee(payload.data(), payload.size()));
    packet.insert(packet.end(), payload.begin(), payload.end());
    return packet;
}

bool validate_packet(const uint8_t *packet, std::size_t size) {
    if (size < kHeaderSize || packet[0] != 0xaa || packet[1] != 0x00 ||
        read_u16_le(packet + 2) != size || crc16_ccitt(packet, 18) != read_u16_le(packet + 18)) {
        return false;
    }
    const std::size_t payload_size = size - kHeaderSize;
    const uint32_t payload_crc = payload_size == 0 ? 0 : crc32_ieee(packet + kHeaderSize, payload_size);
    return payload_crc == read_u32_le(packet + 20);
}

bool send_packet(int socket_fd, const std::string &ip, uint16_t port,
                 const std::vector<uint8_t> &packet, const std::string &source_ip = {}) {
    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &destination.sin_addr) != 1) {
        return false;
    }
    ssize_t sent = -1;
    if (source_ip.empty()) {
        sent = sendto(socket_fd, packet.data(), packet.size(), 0,
                      reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
    } else {
        in_addr source_address{};
        if (inet_pton(AF_INET, source_ip.c_str(), &source_address) != 1) {
            return false;
        }
        iovec payload{};
        payload.iov_base = const_cast<uint8_t *>(packet.data());
        payload.iov_len = packet.size();
        std::array<uint8_t, CMSG_SPACE(sizeof(in_pktinfo))> control{};
        msghdr message{};
        message.msg_name = &destination;
        message.msg_namelen = sizeof(destination);
        message.msg_iov = &payload;
        message.msg_iovlen = 1;
        message.msg_control = control.data();
        message.msg_controllen = control.size();
        cmsghdr *control_header = CMSG_FIRSTHDR(&message);
        control_header->cmsg_level = IPPROTO_IP;
        control_header->cmsg_type = IP_PKTINFO;
        control_header->cmsg_len = CMSG_LEN(sizeof(in_pktinfo));
        auto *packet_info = reinterpret_cast<in_pktinfo *>(CMSG_DATA(control_header));
        packet_info->ipi_spec_dst = source_address;
        sent = sendmsg(socket_fd, &message, 0);
    }
    return sent == static_cast<ssize_t>(packet.size());
}

bool wait_for_response(int socket_fd, const std::string &expected_ip, uint16_t expected_port,
                       uint32_t expected_sequence, uint16_t expected_command,
                       std::vector<uint8_t> &response, int timeout_seconds) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_seconds);
    std::array<uint8_t, 2048> buffer{};
    while (std::chrono::steady_clock::now() < deadline) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        timeval timeout{};
        timeout.tv_sec = static_cast<time_t>(remaining.count() / 1000);
        timeout.tv_usec = static_cast<suseconds_t>((remaining.count() % 1000) * 1000);
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(socket_fd, &read_fds);
        const int ready = select(socket_fd + 1, &read_fds, nullptr, nullptr, &timeout);
        if (ready <= 0) {
            continue;
        }

        sockaddr_in sender{};
        socklen_t sender_size = sizeof(sender);
        const ssize_t received = recvfrom(socket_fd, buffer.data(), buffer.size(), 0,
                                          reinterpret_cast<sockaddr *>(&sender), &sender_size);
        if (received < static_cast<ssize_t>(kHeaderSize) || !validate_packet(buffer.data(), received)) {
            continue;
        }
        char sender_ip[INET_ADDRSTRLEN]{};
        if (inet_ntop(AF_INET, &sender.sin_addr, sender_ip, sizeof(sender_ip)) == nullptr ||
            expected_ip != sender_ip || ntohs(sender.sin_port) != expected_port ||
            buffer[11] != 1 || read_u32_le(buffer.data() + 4) != expected_sequence ||
            read_u16_le(buffer.data() + 8) != expected_command || buffer[10] != 1) {
            continue;
        }
        response.assign(buffer.begin(), buffer.begin() + received);
        return true;
    }
    return false;
}

std::vector<uint8_t> make_ip_config_payload(const std::array<uint8_t, 4> &ip,
                                            const std::array<uint8_t, 4> &mask,
                                            const std::array<uint8_t, 4> &gateway) {
    std::vector<uint8_t> payload;
    payload.reserve(20);
    append_u16_le(payload, 1);      // One key/value item.
    append_u16_le(payload, 0);      // Work mode reserved field.
    append_u16_le(payload, 0x0004); // kKeyLidarIpCfg.
    append_u16_le(payload, 12);
    payload.insert(payload.end(), ip.begin(), ip.end());
    payload.insert(payload.end(), mask.begin(), mask.end());
    payload.insert(payload.end(), gateway.begin(), gateway.end());
    return payload;
}

bool discover_target(int socket_fd, const std::string &host_ip,
                     const std::string &target_ip, Device &target,
                     int timeout_seconds = 4, bool diagnostics = true) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_seconds);
    uint32_t sequence = 1;
    const std::string broadcast_ip = "255.255.255.255";
    std::array<uint8_t, 1024> buffer{};
    auto next_probe = std::chrono::steady_clock::time_point::min();

    while (std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_probe) {
            const auto probe = make_packet(sequence++, kSearchCommand, 0, 0, {});
            if (!send_packet(socket_fd, broadcast_ip, kDiscoveryPort, probe, host_ip)) {
                std::cerr << "[ERROR] Could not broadcast the LiDAR discovery request." << std::endl;
                return false;
            }
            next_probe = now + std::chrono::milliseconds(500);
        }

        const auto wait_until = std::min(next_probe, deadline);
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            wait_until - std::chrono::steady_clock::now());
        timeval timeout{};
        timeout.tv_sec = static_cast<time_t>(remaining.count() / 1000);
        timeout.tv_usec = static_cast<suseconds_t>((remaining.count() % 1000) * 1000);
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(socket_fd, &read_fds);
        const int ready = select(socket_fd + 1, &read_fds, nullptr, nullptr, &timeout);
        if (ready <= 0) {
            continue;
        }

        sockaddr_in sender{};
        socklen_t sender_size = sizeof(sender);
        const ssize_t received = recvfrom(socket_fd, buffer.data(), buffer.size(), 0,
                                          reinterpret_cast<sockaddr *>(&sender), &sender_size);
        char sender_ip[INET_ADDRSTRLEN]{};
        if (inet_ntop(AF_INET, &sender.sin_addr, sender_ip, sizeof(sender_ip)) == nullptr) {
            continue;
        }
        if (diagnostics) {
            std::cerr << "[DEBUG] Discovery received UDP packet from " << sender_ip << ":"
                      << ntohs(sender.sin_port) << ", " << received << " bytes." << std::endl;
        }
        if (received < static_cast<ssize_t>(kHeaderSize + 24)) {
            if (diagnostics) std::cerr << "[DEBUG] Ignoring discovery packet: too short." << std::endl;
            continue;
        }
        if (!validate_packet(buffer.data(), received)) {
            if (diagnostics) std::cerr << "[DEBUG] Ignoring discovery packet: invalid length or CRC." << std::endl;
            continue;
        }
        if (read_u16_le(buffer.data() + 8) != kSearchCommand || buffer[10] != 1 || buffer[11] != 1) {
            if (diagnostics) {
                std::cerr << "[DEBUG] Ignoring discovery packet: command=" << read_u16_le(buffer.data() + 8)
                          << ", command_type=" << static_cast<unsigned int>(buffer[10])
                          << ", sender_type=" << static_cast<unsigned int>(buffer[11]) << "." << std::endl;
            }
            continue;
        }

        const uint8_t *data = buffer.data() + kHeaderSize;
        if (data[0] != 0) {
            if (diagnostics) {
                std::cerr << "[DEBUG] Ignoring discovery packet: device status="
                          << static_cast<unsigned int>(data[0]) << "." << std::endl;
            }
            continue;
        }
        char reported_ip[INET_ADDRSTRLEN]{};
        in_addr reported_address{};
        std::memcpy(&reported_address.s_addr, data + 18, 4);
        if (inet_ntop(AF_INET, &reported_address, reported_ip, sizeof(reported_ip)) == nullptr ||
            (!target_ip.empty() && target_ip != reported_ip)) {
            if (diagnostics) {
                std::cerr << "[DEBUG] Ignoring discovery packet: reported LiDAR IP is " << reported_ip
                          << (target_ip.empty() ? "." : ", expected " + target_ip + ".") << std::endl;
            }
            continue;
        }

        if (std::string(reported_ip) != std::string(sender_ip)) {
            if (diagnostics) {
                std::cerr << "[DEBUG] Ignoring discovery packet: source IP is " << sender_ip
                          << ", reported IP is " << reported_ip << "." << std::endl;
            }
            continue;
        }

        target.ip = reported_ip;
        target.serial.assign(reinterpret_cast<const char *>(data + 2), 16);
        while (!target.serial.empty() && target.serial.back() == '\0') {
            target.serial.pop_back();
        }
        target.command_port = read_u16_le(data + 22);
        if (diagnostics && target.command_port == 0) {
            std::cerr << "[DEBUG] Ignoring discovery packet: command port is zero." << std::endl;
        }
        return target.command_port != 0;
    }
    return false;
}

int open_bound_udp_socket(const std::string &host_ip, uint16_t port, bool broadcast) {
    const int socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd < 0) {
        return -1;
    }
    if (broadcast) {
        const int enabled = 1;
        if (setsockopt(socket_fd, SOL_SOCKET, SO_BROADCAST, &enabled, sizeof(enabled)) != 0) {
            close(socket_fd);
            return -1;
        }
    }
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(port);
    if (inet_pton(AF_INET, host_ip.c_str(), &local.sin_addr) != 1 ||
        bind(socket_fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0) {
        close(socket_fd);
        return -1;
    }
    return socket_fd;
}

} // namespace

int main(int argc, char **argv) {
    std::string host_ip;
    std::string target_ip;
    std::string new_ip;
    std::string netmask;
    std::string gateway;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--host-ip" && i + 1 < argc) host_ip = argv[++i];
        else if (arg == "--target-ip" && i + 1 < argc) target_ip = argv[++i];
        else if (arg == "--new-ip" && i + 1 < argc) new_ip = argv[++i];
        else if (arg == "--netmask" && i + 1 < argc) netmask = argv[++i];
        else if (arg == "--gateway" && i + 1 < argc) gateway = argv[++i];
        else if (arg == "--help" || arg == "-h") {
            std::cout << "[INFO] Usage: " << argv[0]
                      << " --host-ip IPv4 --target-ip IPv4 --new-ip IPv4 --netmask IPv4 --gateway IPv4\n";
            return 0;
        } else {
            std::cerr << "[ERROR] Unknown or incomplete argument: " << arg << std::endl;
            return 2;
        }
    }

    std::array<uint8_t, 4> new_bytes{}, mask_bytes{}, gateway_bytes{};
    if (!is_ipv4(host_ip) || (!target_ip.empty() && !is_ipv4(target_ip)) || !parse_ipv4(new_ip, new_bytes) ||
        !parse_ipv4(netmask, mask_bytes) ||
        !parse_ipv4(gateway, gateway_bytes) || (!target_ip.empty() && target_ip == new_ip) ||
        target_ip == "0.0.0.0" || target_ip == "255.255.255.255" ||
        new_ip == "0.0.0.0" || new_ip == "255.255.255.255" ||
        new_ip == host_ip || !is_valid_netmask(mask_bytes)) {
        std::cerr << "[ERROR] Invalid IP configuration. Set host_ip, target_lidar_ip, new_lidar_ip, netmask, and gateway in config.yaml."
                  << std::endl;
        return 2;
    }

    // The device replies to 255.255.255.255, so bind INADDR_ANY to receive its broadcast.
    const int discovery_socket = open_bound_udp_socket("0.0.0.0", kDiscoveryPort, true);
    if (discovery_socket < 0) {
        std::cerr << "[ERROR] Could not bind the discovery socket to 0.0.0.0:" << kDiscoveryPort
                  << ". Check the host IP and whether another Skylandx SDK process is using the port." << std::endl;
        return 1;
    }

    std::cout << (target_ip.empty() ? "[INFO] No target_lidar_ip configured; discovering a LiDAR.\n"
                                   : "[INFO] Discovering configured target " + target_ip + ".\n");
    Device target;
    const bool found = discover_target(discovery_socket, host_ip, target_ip, target);
    close(discovery_socket);
    if (!found) {
        std::cerr << "[ERROR] LiDAR was not discovered or did not report a command port"
                  << (target_ip.empty() ? "." : ": " + target_ip + ".") << std::endl;
        return 1;
    }

    if (target_ip.empty()) {
        if (!save_discovered_target_ip(target.ip)) {
            return 1;
        }
        std::cout << "[OK] Discovered current LiDAR IP saved to relative config.yaml: "
                  << target.ip << std::endl;
        if (target.ip == new_ip) {
            std::cerr << "[ERROR] Discovered LiDAR IP already matches new_lidar_ip: " << new_ip << std::endl;
            return 2;
        }
    }

    std::cout << "[OK] Found LiDAR " << target.ip;
    if (!target.serial.empty()) {
        std::cout << " (SN " << target.serial << ")";
    }
    std::cout << ". Requesting IP change to " << new_ip << "." << std::endl;

    const int command_socket = open_bound_udp_socket(host_ip, kHostCommandPort, false);
    if (command_socket < 0) {
        std::cerr << "[ERROR] Could not bind the command socket to " << host_ip << ":" << kHostCommandPort
                  << ". Stop any other Skylandx control client and retry." << std::endl;
        return 1;
    }

    constexpr uint32_t kSetIpSequence = 1;
    const auto config_payload = make_ip_config_payload(new_bytes, mask_bytes, gateway_bytes);
    const auto config_packet = make_packet(kSetIpSequence, kWorkModeControlCommand, 0, 0, config_payload);
    std::cout << "[INFO] Sending IP configuration request." << std::endl;
    if (!send_packet(command_socket, target.ip, target.command_port, config_packet)) {
        close(command_socket);
        std::cerr << "[ERROR] Could not send the IP configuration request." << std::endl;
        return 1;
    }

    std::vector<uint8_t> response;
    if (!wait_for_response(command_socket, target.ip, target.command_port, kSetIpSequence,
                           kWorkModeControlCommand, response, 5)) {
        close(command_socket);
        std::cerr << "[ERROR] No acknowledgement received for the IP configuration request." << std::endl;
        return 1;
    }
    if (response.size() < kHeaderSize + 3) {
        close(command_socket);
        std::cerr << "[ERROR] LiDAR returned an invalid IP configuration response (too short)." << std::endl;
        return 1;
    }

    const uint8_t ret_code = response[kHeaderSize];
    const uint16_t error_key = read_u16_le(response.data() + kHeaderSize + 1);
    std::cout << "[INFO] IP configuration response: ret_code="
              << static_cast<unsigned int>(ret_code)
              << ", error_key=" << error_key << std::endl;
    if (ret_code != 0 || error_key != 0) {
        close(command_socket);
        std::cerr << "[ERROR] LiDAR rejected the IP configuration request (ret_code="
                  << static_cast<unsigned int>(ret_code)
                  << ", error_key=" << error_key << ")." << std::endl;
        return 1;
    }

    constexpr uint32_t kSaveSequence = 2;
    const auto save_packet = make_packet(kSaveSequence, kSaveCommand, 0, 0, {});
    std::cout << "[INFO] Sending Save command." << std::endl;
    if (!send_packet(command_socket, target.ip, target.command_port, save_packet)) {
        close(command_socket);
        std::cerr << "[ERROR] IP configuration was acknowledged, but could not send the Save command." << std::endl;
        return 1;
    }

    if (!wait_for_response(command_socket, target.ip, target.command_port, kSaveSequence,
                           kSaveCommand, response, 5)) {
        close(command_socket);
        std::cerr << "[ERROR] IP configuration was acknowledged, but no acknowledgement was received for Save." << std::endl;
        return 1;
    }
    if (response.size() < kHeaderSize + 1) {
        close(command_socket);
        std::cerr << "[ERROR] LiDAR returned an invalid Save response (too short)." << std::endl;
        return 1;
    }

    const uint8_t save_ret_code = response[kHeaderSize];
    std::cout << "[INFO] Save response: ret_code="
              << static_cast<unsigned int>(save_ret_code) << std::endl;
    if (save_ret_code != 0) {
        close(command_socket);
        std::cerr << "[ERROR] LiDAR rejected the Save command (ret_code="
                  << static_cast<unsigned int>(save_ret_code) << ")." << std::endl;
        return 1;
    }

    close(command_socket);
    std::cout << "[OK] IP configuration acknowledged and saved: " << target.ip
              << " -> " << new_ip << ". Need reboot to take effect." << std::endl;
    return 0;
}
