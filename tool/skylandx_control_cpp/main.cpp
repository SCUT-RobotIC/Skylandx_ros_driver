// 按 YAML 命令执行通用参数收发或出光通道读写。
#include "protocol.h"
#include "parameters.h"
#include "light_channels.h"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using skylandx::Bytes;
// 使用单调时钟计算截止时间，避免系统校时影响 ACK 的等待窗口。
using Clock = std::chrono::steady_clock;

// 统一将校验失败转为异常，由 main 按配置阶段或执行阶段返回不同退出码。
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

// 检查映射类型、重复字段和拼写；allowed 为空时允许任意命令名称，但仍拒绝重名。
void check_map(const YAML::Node& node, const std::set<std::string>& allowed,
               const std::string& context) {
    require(node.IsMap(), context + " must be a mapping");
    std::set<std::string> seen;
    for (const auto& item : node) {
        const auto name = item.first.as<std::string>();
        require(seen.insert(name).second, "Duplicate field in " + context + ": " + name);
        require(allowed.empty() || allowed.count(name), "Unknown field in " + context + ": " + name);
    }
}

// 缺省或 null 使用回退值；需要必填的字段由调用方进一步检查。
std::string text(const YAML::Node& node, const std::string& key,
                 const std::string& fallback = "") {
    const auto value = node[key];
    if (!value || value.IsNull()) return fallback;
    require(value.IsScalar(), key + " must be a scalar");
    return value.as<std::string>();
}

// 显式支持十进制和 0x 十六进制，不把带前导 0 的端口误读成八进制。
// 先检查字符再转换，拒绝负数、符号和尾随文本，避免整数被截断后发送。
uint32_t number(const YAML::Node& value, uint32_t maximum, const std::string& field) {
    require(value && value.IsScalar(), "Missing or invalid " + field);
    const auto str = value.as<std::string>();
    const bool is_hex = str.size() > 2 && str[0] == '0' && (str[1] == 'x' || str[1] == 'X');
    const auto digits = is_hex ? str.substr(2) : str;
    require(!digits.empty() && digits.find_first_not_of(is_hex ? "0123456789abcdefABCDEF" :
                                                               "0123456789") == std::string::npos,
            field + " must be an unsigned decimal or 0x-prefixed integer");
    const auto result = std::stoull(digits, nullptr, is_hex ? 16 : 10);
    require(result <= maximum, field + " is out of range");
    return static_cast<uint32_t>(result);
}

// 默认值只用于字段未提供时；显式填写的非法值必须报错。
uint32_t optional_number(const YAML::Node& node, const std::string& key,
                         uint32_t fallback, uint32_t maximum) {
    return node[key] ? number(node[key], maximum, key) : fallback;
}

// 不接受端口 0，避免由系统随机分配端口而偏离设备约定的回包路径。
uint16_t port(const YAML::Node& node, const std::string& key, uint16_t fallback = 0) {
    const auto value = optional_number(node, key, fallback, 65535);
    require(value > 0, key + " must be between 1 and 65535");
    return static_cast<uint16_t>(value);
}

// 编码单播 IPv4 / Encode a unicast IPv4 address.
Bytes ipv4(const std::string& str, const std::string& field) {
    in_addr address{};
    require(inet_pton(AF_INET,str.c_str(),&address)==1,"Invalid IPv4: "+field);
    const auto value=ntohl(address.s_addr);
    require(value!=0 && value!=0xffffffff && (value&0xf0000000)!=0xe0000000,"Invalid IPv4: "+field);
    const auto* bytes=reinterpret_cast<const uint8_t*>(&address.s_addr);return Bytes(bytes,bytes+4);
}

// bytes 须指向至少 4 个字节；用于解码网络字段和格式化实际发送方地址。
std::string ip_string(const uint8_t* bytes) {
    char buffer[INET_ADDRSTRLEN]{};
    require(inet_ntop(AF_INET, bytes, buffer, sizeof(buffer)) != nullptr, "Cannot format IPv4");
    return buffer;
}

// 控制连接配置 / Control connection settings.
struct Connection {
    std::string host, target;
    uint16_t command_port, local_port;
    int timeout_ms;
};
Connection connection(const YAML::Node& node) {
    check_map(node,{"host_ip","target_ip","command_port","local_port","timeout_ms"},"connection");
    Connection c{};c.host=text(node,"host_ip");c.target=text(node,"target_ip");
    ipv4(c.host,"host_ip");ipv4(c.target,"target_ip");
    require(c.host!=c.target,"Host and target IP must differ");
    c.command_port=port(node,"command_port",56100);c.local_port=port(node,"local_port",56101);
    c.timeout_ms=static_cast<int>(optional_number(node,"timeout_ms",1000,60000));
    require(c.timeout_ms>0,"timeout_ms must be 1..60000");return c;
}

// payload 仅包含命令体；序号、协议头和 CRC 在所有参数校验完成后统一生成。
struct Request {
    std::string type;
    uint16_t command = 0;
    Bytes payload;
};

// 命令编码 / Encode a selected command.
Request request(const YAML::Node& node, const Connection& c) {
    Request r;r.type=text(node,"type");
    if(r.type=="save") { check_map(node,{"type"},r.type);r.command=skylandx::kSave; }
    else if(r.type=="query") {
        check_map(node,{"type","keys"},r.type);r.command=skylandx::kQuery;
        const auto keys=skylandx::query_keys(node["keys"]);
        skylandx::append_u16(r.payload,static_cast<uint16_t>(keys.size()));skylandx::append_u16(r.payload,0);
        for(const auto key:keys) skylandx::append_u16(r.payload,key);
    } else if(r.type=="set_parameters") {
        check_map(node,{"type","parameters"},r.type);r.command=skylandx::kConfigure;
        r.payload=skylandx::encode_parameters(node["parameters"],c.host);
    } else if(r.type=="set_network") {
        check_map(node,{"type","state","pointcloud","imu"},r.type);
        YAML::Node params(YAML::NodeType::Map);
        for(const auto& pair:std::vector<std::pair<std::string,std::string>>{
            {"state","state_receiver"},{"pointcloud","pointcloud_receiver"},{"imu","imu_receiver"}})
            if(node[pair.first]) params[pair.second]=node[pair.first];
        r.command=skylandx::kConfigure;r.payload=skylandx::encode_parameters(params,c.host);
    } else if(r.type=="set_imu_send") {
        check_map(node,{"type","enabled"},r.type);
        require(node["enabled"] && node["enabled"].IsScalar(),"Missing enabled boolean");
        YAML::Node params;params["imu_send"]=node["enabled"];
        r.command=skylandx::kConfigure;r.payload=skylandx::encode_parameters(params,c.host);
    } else throw std::runtime_error("Unknown command type: "+r.type);
    return r;
}

// 以对象生命周期管理 UDP 描述符；异常退出同样关闭 socket，禁止复制避免重复关闭。
// 管理 UDP socket / Manage the UDP socket.
class Socket {
public:
    Socket(const std::string& ip, uint16_t port_number) {
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        require(fd_ >= 0, "Cannot create UDP socket: " + std::string(std::strerror(errno)));
        sockaddr_in local{};
        local.sin_family = AF_INET;
        // socket 地址中的端口使用网络字节序，与命令体内部的小端端口编码不同。
        local.sin_port = htons(port_number);
        inet_pton(AF_INET, ip.c_str(), &local.sin_addr);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) < 0) {
            const std::string reason = std::strerror(errno);
            close(fd_);
            throw std::runtime_error("Cannot bind " + ip + ":" + std::to_string(port_number) +
                                     ": " + reason);
        }
    }
    ~Socket() { close(fd_); }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    int fd() const { return fd_; }

    void send(const Bytes& packet, const std::string& ip, uint16_t port_number,
              const std::string& source_ip) const {
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        destination.sin_port = htons(port_number);
        inet_pton(AF_INET, ip.c_str(), &destination.sin_addr);
        (void)source_ip;
        const auto sent = sendto(fd_, packet.data(), packet.size(), 0,
                                 reinterpret_cast<const sockaddr*>(&destination), sizeof(destination));
        require(sent == static_cast<ssize_t>(packet.size()),
                "UDP send failed: " + std::string(std::strerror(errno)));
    }
private:
    int fd_ = -1;
};

// 截止时间由整次请求统一给定：忽略无关包或被信号打断都不能重新获得完整超时时间。
// 返回 false 代表窗口已结束；socket 错误通过异常报告。
// 按截止时间接收 / Receive until the deadline.
bool receive(const Socket& socket, Clock::time_point deadline, Bytes& packet, sockaddr_in& sender) {
    while (true) {
        const auto now = Clock::now();
        if (now >= deadline) return false;
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
        pollfd descriptor{socket.fd(), POLLIN, 0};
        // 毫秒取整后保留 1 ms，避免剩余不足 1 ms 时不断进行零等待轮询。
        const int ready = poll(&descriptor, 1, static_cast<int>(remaining.count()) + 1);
        if (ready < 0 && errno == EINTR) continue;
        require(ready >= 0, "UDP poll failed: " + std::string(std::strerror(errno)));
        if (ready == 0) return false;
        require(!(descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)), "UDP socket error");
        if (!(descriptor.revents & POLLIN)) continue;
        // 缓冲区容纳完整 UDP 数据报，避免超长包被截断后误认为合法控制帧。
        std::array<uint8_t, 65536> buffer{};
        socklen_t size = sizeof(sender);
        // poll 之后仍采用非阻塞读取，保证瞬时无数据时不会越过统一截止时间阻塞。
        const auto length = recvfrom(socket.fd(), buffer.data(), buffer.size(), MSG_DONTWAIT,
                                     reinterpret_cast<sockaddr*>(&sender), &size);
        if (length < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        require(length >= 0, "UDP receive failed: " + std::string(std::strerror(errno)));
        packet.assign(buffer.begin(), buffer.begin() + length);
        return true;
    }
}

// 所有 Key 都输出原始十六进制值；已知网络 Key 再追加可读地址及端口。
void print_key(uint16_t key, const uint8_t* value, std::size_t size) {
    std::cout << "key=0x" << std::hex << std::setw(4) << std::setfill('0') << key << std::dec
              << " length=" << size << " value=" << skylandx::hex(value, size);
    if (key == 4) {
        require(size == 12, "Invalid network IP value length");
        std::cout << " ip=" << ip_string(value) << " netmask=" << ip_string(value + 4)
                  << " gateway=" << ip_string(value + 8);
    } else if (key >= 5 && key <= 7) {
        require(size == 8, "Invalid receiver address value length");
        std::cout << " ip=" << ip_string(value) << " host_port=" << skylandx::read_u16(value + 4)
                  << " trailing_u16=" << skylandx::read_u16(value + 6);
    }
    std::cout << '\n';
}

// 调用前已完成帧校验和请求匹配；此处检查业务体长度、返回码及可变长参数。
// 解析设备响应 / Decode device responses.
void decode_response(const Request& r, const Bytes& packet) {
    const auto* body = packet.data() + skylandx::kHeaderSize;
    const auto size = packet.size() - skylandx::kHeaderSize;
    require(size >= 1, "Malformed ACK: missing ret_code");
    std::cout << "ret_code=" << static_cast<unsigned>(body[0]);
    if (r.command == skylandx::kConfigure) {
        // 设置 ACK 固定为 ret_code:u8 + error_key:u16，两者均为 0 才报告成功。
        require(size == 3, "Malformed configuration ACK: expected 3-byte body");
        const auto error_key = skylandx::read_u16(body + 1);
        std::cout << " error_key=0x" << std::hex << std::setw(4) << std::setfill('0')
                  << error_key << std::dec << std::endl;
        require(body[0] == 0 && error_key == 0, "Device rejected configuration");
    } else {
        std::cout << std::endl;
        require(body[0] == 0, "Device returned nonzero ret_code");
        if (r.command == skylandx::kQuery) {
            // 查询 ACK 前缀为 ret_code:u8 + key_num:u16，随后逐条解析 KeyValue。
            require(size >= 3, "Malformed query ACK: missing key count");
            const auto count = skylandx::read_u16(body + 1);
            struct Item { uint16_t key; std::size_t offset; std::size_t length; };
            std::vector<Item> items;
            std::set<uint16_t> seen;
            std::set<uint16_t> expected;
            for(std::size_t i=4;i<r.payload.size();i+=2) expected.insert(skylandx::read_u16(r.payload.data()+i));
            require(count==expected.size(),"Query count mismatch");
            std::size_t offset = 3;
            // 使用实际返回的 Key 和长度，不假设与请求顺序一致，也不依赖固定 ACK 总长。
            for (uint16_t i = 0; i < count; ++i) {
                require(size - offset >= 4, "Truncated query KeyValue header");
                const auto key = skylandx::read_u16(body + offset);
                const auto length = skylandx::read_u16(body + offset + 2);
                offset += 4;
                require(length <= size - offset, "Truncated query KeyValue value");
                require(seen.insert(key).second && expected.count(key), "Unexpected query key");
                require(length==skylandx::parameter_size(key),"Invalid parameter length");
                items.push_back({key, offset, length});
                offset += length;
            }
            // 全部边界和重复 Key 检查完成后再逐条展示，避免把截断数据当成完整结果。
            require(offset == size, "Unexpected trailing bytes in query ACK");
            for (const auto& item : items) print_key(item.key, body + item.offset, item.length);
        } else {
            require(size == 1, "Malformed ACK: expected 1-byte body");
        }
    }
    std::cout << "[OK] Command acknowledged by device.\n";
}

// 发送请求并匹配 ACK。顶部通道的多步操作复用同一个 socket，逐条匹配序号。
Bytes exchange_packet(const Connection& c, const Socket& socket, uint16_t command,
                      uint32_t sequence, const Bytes& packet, int timeout_ms) {
    socket.send(packet, c.target, c.command_port, c.host);
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    unsigned ignored = 0;
    Bytes response;
    sockaddr_in sender{};
    while (receive(socket, deadline, response, sender)) {
        // 先校验完整帧，再读取偏移字段；仅接收对应请求的设备 ACK 和预期源端口。
        if (!skylandx::valid_packet(response.data(), response.size()) || response[10] != 1 ||
            response[11] != 1 || skylandx::read_u16(response.data() + 8) != command ||
            skylandx::read_u32(response.data() + 4) != sequence ||
            ntohs(sender.sin_port) != c.command_port) {
            ++ignored;
            continue;
        }
        const auto source = ip_string(reinterpret_cast<const uint8_t*>(&sender.sin_addr.s_addr));
        if(source!=c.target) { ++ignored;continue; }
        return response;
    }
    // 请求可能已经执行但 ACK 丢失，因此超时只能说明结果未确认，不能声称设备未执行。
    throw std::runtime_error("ACK timeout. Execution result is unconfirmed / 执行结果未确认. Ignored " +
                             std::to_string(ignored) + " invalid or unrelated packet(s).");
}

int line_mode(const YAML::Node& node, const Connection& connection, bool dry_run,
              bool& executing) {
    const auto type = text(node, "type");
    std::optional<skylandx::LightChannels> desired;
    if (type == "set_line_mode") {
        check_map(node, {"type", "channel0", "channel1", "local_port"}, type);
        require(node["channel0"].IsScalar() && node["channel1"].IsScalar(),
                "set_line_mode requires channel0 and channel1 booleans");
        desired = skylandx::LightChannels{node["channel0"].as<bool>(), node["channel1"].as<bool>()};
    } else {
        check_map(node, {"type", "local_port"}, type);
    }
    auto c = connection;
    c.local_port = port(node, "local_port", 56101);
    if (dry_run) {
        const auto packet = skylandx::make_packet(1, skylandx::kConfigure,
                                                  skylandx::make_uplink_request(true));
        std::cout << "command=" << type << " source=" << c.host << ':' << c.local_port
                  << " destination=" << c.target << ':' << c.command_port << '\n'
                  << "packet_hex: " << skylandx::hex(packet) << '\n'
                  << "steps: open_uplink -> read_parameter_0";
        if (desired) {
            std::cout << " -> write_parameter_0 -> save_parameter_0 -> apply_parameters -> readback";
        }
        std::cout << " -> close_uplink\n";
        if (desired) {
            std::cout << "requested channel0=" << (desired->channel0 ? "on" : "off")
                      << " channel1=" << (desired->channel1 ? "on" : "off") << '\n';
        }
        return 0;
    }
    executing = true;
    Socket socket(c.host, c.local_port);
    uint32_t sequence = static_cast<uint32_t>(Clock::now().time_since_epoch().count()) ^
                        static_cast<uint32_t>(getpid());
    const auto exchange = [&](uint16_t command, const Bytes& payload, int timeout) {
        ++sequence;
        const auto request = skylandx::make_packet(sequence, command, payload);
        const auto ack = exchange_packet(c, socket, command, sequence, request, timeout);
        return Bytes(ack.begin() + skylandx::kHeaderSize, ack.end());
    };
    skylandx::run_light_channels(exchange, c.timeout_ms, desired, std::cout);
    return 0;
}

void help(const char* program) {
    std::cout << "SkylandX C++ UDP control tool\nUsage: " << program
              << " [--config PATH] --command NAME [--dry-run]\n"
              << "  --list       List configured command names and types\n"
              << "  --list-parameters  List all control/status keys and encodings\n"
              << "  --dry-run    Validate selected command and preview its packet or steps\n"
              << "  --help, -h   Show this help\n"
              << "Default config: " << SKYLANDX_DEFAULT_CONFIG << '\n';
}
}  // namespace

// 命令行入口 / Command-line entry point.
int main(int argc, char** argv) {
    // 创建 socket 前的错误返回 2；进入实际执行后的错误返回 1。
    bool executing = false;
    try {
        std::string config = SKYLANDX_DEFAULT_CONFIG;
        std::string command;
        bool dry_run = false;
        bool list = false;
        bool list_parameters = false;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") { help(argv[0]); return 0; }
            if (arg == "--dry-run") dry_run = true;
            else if (arg == "--list") list = true;
            else if (arg == "--list-parameters") list_parameters = true;
            else if ((arg == "--config" || arg == "--command") && i + 1 < argc) {
                if (arg == "--config") config = argv[++i];
                else command = argv[++i];
            } else throw std::runtime_error("Unknown or incomplete argument: " + arg);
        }
        require(!(list && list_parameters), "Choose either --list or --list-parameters");
        require(!((list || list_parameters) && (!command.empty() || dry_run)),
                "Listing cannot be combined with --command/--dry-run");
        if (list_parameters) { skylandx::list_parameters(std::cout); return 0; }
        // 不选择命令时只显示帮助，既不要求配置文件存在，也不会触发网络操作。
        if (command.empty() && !list) { help(argv[0]); return 0; }
        const auto root = YAML::LoadFile(config);
        check_map(root, {"connection", "commands"}, "config");
        const auto commands = root["commands"];
        check_map(commands, {}, "commands");
        if (list) {
            for (const auto& item : commands) {
                std::cout << item.first.as<std::string>() << ": " << text(item.second, "type") << '\n';
            }
            return 0;
        }
        // 只校验被选中的命令参数，其他条目可以独立编辑，不会被顺序执行。
        const auto selected = commands[command];
        require(selected && selected.IsMap(), "Unknown or invalid command name: " + command);
        const auto c = connection(root["connection"]);
        const auto type = text(selected, "type");
        if (type == "query_line_mode" || type == "set_line_mode") {
            return line_mode(selected, c, dry_run, executing);
        }
        const auto r = request(selected, c);
        // 预览固定序号便于逐字节对照；发送时结合单调时钟和进程号降低旧 ACK 误匹配概率。
        const uint32_t sequence = dry_run ? 1 :
            (static_cast<uint32_t>(Clock::now().time_since_epoch().count()) ^
             static_cast<uint32_t>(getpid()));
        const auto packet = skylandx::make_packet(sequence, r.command, r.payload);
        std::cout << "command=" << command << " type=" << r.type << " cmd_id=0x"
                  << std::hex << std::setw(4) << std::setfill('0') << r.command << std::dec
                  << " sequence=" << sequence << " length=" << packet.size() << '\n';
        std::cout << "source=" << c.host << ':' << c.local_port
                  << " destination=" << c.target << ':' << c.command_port
                  << " timeout_ms=" << c.timeout_ms << '\n';
        std::cout << "parameters:\n" << selected << "\npacket_hex: " << skylandx::hex(packet) << std::endl;
        if (dry_run) return 0;  // 在网络入口前返回，严格保证预览不创建 socket。
        executing = true;
        Socket socket(c.host, c.local_port);
        decode_response(r, exchange_packet(c, socket, r.command, sequence, packet, c.timeout_ms));
        return 0;
    } catch (const YAML::Exception& error) {
        std::cerr << "[ERROR] YAML: " << error.what() << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "[ERROR] " << error.what() << '\n';
        return executing ? 1 : 2;
    }
}
