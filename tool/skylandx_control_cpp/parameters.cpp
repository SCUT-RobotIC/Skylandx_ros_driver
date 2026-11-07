#include "parameters.h"
#include <arpa/inet.h>
#include <iomanip>
#include <ostream>
#include <set>
#include <stdexcept>
namespace skylandx {
namespace {
struct Parameter { const char* name; uint16_t key; std::size_t size; bool writable; };
const std::vector<Parameter> kParameters{
    {"point_format", 0x0000, 1, false},
    {"scan_pattern", 0x0001, 1, false},
    {"lidar_network", 0x0004, 12, false},
    {"state_receiver", 0x0005, 8, true},
    {"pointcloud_receiver", 0x0006, 8, true},
    {"imu_receiver", 0x0007, 8, true},
    {"installation", 0x0012, 24, false},
    {"fov0", 0x0015, 20, false},
    {"fov1", 0x0016, 20, false},
    {"fov_enable", 0x0017, 1, false},
    {"detect_mode", 0x0018, 1, false},
    {"function_io", 0x0019, 4, false},
    {"work_mode", 0x001a, 1, false},
    {"imu_send", 0x001c, 1, true},
    {"serial_number", 0x8000, 16, false},
    {"firmware_version", 0x8002, 4, false},
    {"loader_version", 0x8003, 4, false},
    {"hardware_version", 0x8004, 4, false},
    {"mac_address", 0x8005, 6, false},
    {"current_work_state", 0x8006, 1, false},
    {"core_temperature", 0x8007, 4, false},
    {"power_up_count", 0x8008, 4, false},
    {"local_time", 0x8009, 8, false},
    {"last_sync_time", 0x800a, 8, false},
    {"time_offset", 0x800b, 8, false},
    {"time_sync_type", 0x800c, 1, false},
    {"diagnostic_status", 0x800e, 2, false},
    {"firmware_type", 0x8010, 1, false},
    {"health_codes", 0x8011, 32, false},
};
void ensure(bool ok, const std::string& message) { if (!ok) throw std::runtime_error(message); }
const Parameter* by_name(const std::string& name) {
    for (const auto& p : kParameters) if (name == p.name) return &p;
    return nullptr;
}
const Parameter* by_key(uint16_t key) {
    for (const auto& p : kParameters) if (key == p.key) return &p;
    return nullptr;
}
uint16_t number(const YAML::Node& node) {
    ensure(node && node.IsScalar(), "Expected uint16 key or port");
    const auto text = node.as<std::string>();
    const bool hex = text.size() > 2 && (text.substr(0,2)=="0x" || text.substr(0,2)=="0X");
    const auto digits = hex ? text.substr(2) : text;
    ensure(!digits.empty() && digits.find_first_not_of(hex ? "0123456789abcdefABCDEF" : "0123456789")==std::string::npos,
           "Expected decimal or hexadecimal uint16");
    const auto value = std::stoull(digits,nullptr,hex?16:10);
    ensure(value <= 65535, "uint16 out of range");
    return static_cast<uint16_t>(value);
}
Bytes receiver(const YAML::Node& node) {
    ensure(node.IsMap() && node.size()==2, "Receiver requires ip and host_port");
    std::set<std::string> fields;
    for (const auto& pair : node) ensure(fields.insert(pair.first.as<std::string>()).second, "Duplicate receiver field");
    ensure(fields==std::set<std::string>{"ip","host_port"}, "Receiver requires ip and host_port");
    in_addr address{};
    ensure(node["ip"].IsScalar() && inet_pton(AF_INET,node["ip"].as<std::string>().c_str(),&address)==1,"Invalid receiver IPv4");
    const auto ip=ntohl(address.s_addr);
    ensure(ip!=0 && ip!=0xffffffff && (ip&0xf0000000)!=0xe0000000,"Invalid receiver IPv4");
    const auto port=number(node["host_port"]);ensure(port>0,"Receiver port must be 1..65535");
    const auto* bytes=reinterpret_cast<const uint8_t*>(&address.s_addr);
    Bytes value(bytes,bytes+4);append_u16(value,port);append_u16(value,0);return value;
}
} // namespace
// 参数值长度 / Parameter value length.
std::size_t parameter_size(uint16_t key) {
    const auto* p=by_key(key);ensure(p!=nullptr,"Unsupported query key");return p->size;
}
// 仅编码接收地址与 IMU 使能 / Encode receiver addresses and IMU enable.
Bytes encode_parameters(const YAML::Node& parameters, const std::string&) {
    ensure(parameters.IsMap() && parameters.size()==1,"parameters must contain exactly one writable field");
    Bytes payload{0,0,0,0};std::set<uint16_t> seen;
    for (const auto& entry:parameters) {
        const auto* p=by_name(entry.first.as<std::string>());
        ensure(p && p->writable,"Parameter is not writable");
        ensure(seen.insert(p->key).second,"Duplicate parameter");
        Bytes value;
        if(p->key==0x001c) { ensure(entry.second.IsScalar(),"Expected IMU boolean");value={static_cast<uint8_t>(entry.second.as<bool>())}; }
        else value=receiver(entry.second);
        append_item(payload,p->key,value);
    }
    payload[0]=static_cast<uint8_t>(seen.size());return payload;
}
// 解析已确认查询字段 / Resolve supported query fields.
std::vector<uint16_t> query_keys(const YAML::Node& node) {
    if(!node) return {4,5,6,7};
    std::vector<uint16_t> keys;
    if(node.IsScalar()) {
        const auto group=node.as<std::string>();
        ensure(group=="all" || group=="control" || group=="status","Unknown query group");
        for(const auto& p:kParameters) if(group=="all" || (group=="status")== (p.key>=0x8000)) keys.push_back(p.key);
    } else {
        ensure(node.IsSequence() && node.size()>0,"keys must be a non-empty list or all/control/status");
        std::set<uint16_t> seen;
        for(const auto& entry:node) {
            ensure(entry.IsScalar(),"Expected parameter name or numeric key");
            const auto* p=by_name(entry.as<std::string>());
            const auto key=p ? p->key : number(entry);
            ensure(by_key(key)!=nullptr,"Unsupported query key");
            ensure(seen.insert(key).second,"Duplicate query key");keys.push_back(key);
        }
    }
    return keys;
}
void list_parameters(std::ostream& out) {
    for(const auto& p:kParameters) out<<p.name<<" key=0x"<<std::hex<<std::setw(4)<<std::setfill('0')<<p.key<<std::dec
        <<" bytes="<<p.size<<" write="<<(p.writable?"configurable":"query-only")<<'\n';
}
} // namespace skylandx
