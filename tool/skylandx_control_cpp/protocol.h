#ifndef SKYLANDX_CONTROL_PROTOCOL_H
#define SKYLANDX_CONTROL_PROTOCOL_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace skylandx {

// 仅描述控制通道字节流，不依赖 ROS，也不使用主机内存中的结构体布局发包。
using Bytes = std::vector<uint8_t>;
constexpr std::size_t kHeaderSize = 24;      // 固定控制头，不含命令体。
constexpr std::size_t kMaxPacketSize = 1400; // 控制头与命令体合计的最大字节数。
constexpr uint16_t kConfigure = 0x0100;     // 按 KeyValue 写入参数。
constexpr uint16_t kQuery = 0x0101;         // 按 Key 列表查询参数。
constexpr uint16_t kSave = 0x0210;          // 保存配置。
constexpr uint16_t kUpperControl = 0x9000;  // 顶部参数控制。

// 小端读取；调用方须先保证 data 后至少有 2 或 4 个可读字节。
uint16_t read_u16(const uint8_t* data);
uint32_t read_u32(const uint8_t* data);
// 将整数逐字节追加为小端序，避免受主机字节序和内存对齐影响。
void append_u16(Bytes& data, uint16_t value);
void append_u32(Bytes& data, uint32_t value);
// 追加 key:u16、value_length:u16、value；长度字段只统计 value。
void append_item(Bytes& data, uint16_t key, const Bytes& value);
// 生成主机 REQ：补齐长度、序号、保留字段及两项 CRC，超长时报错。
Bytes make_packet(uint32_t sequence, uint16_t command, const Bytes& payload);
// 仅校验完整帧的格式与 CRC；ACK 角色、来源和请求关联由接收层另行校验。
bool valid_packet(const uint8_t* packet, std::size_t size);
// 顶部 ACK 的帧头、方法、长度和内部求和。
bool valid_upper_ack_header(const uint8_t* body, std::size_t size);
bool upper_checksum_matches(const uint8_t* body, std::size_t size, bool single_byte_short = false);
// 顶部控制失败时，固件可用只有外层 CRC 的短应答报告状态。
std::string upper_error(const uint8_t* body, std::size_t size);
// 输出空格分隔的十六进制字节，便于预览报文及排查未知 Key。
std::string hex(const uint8_t* data, std::size_t size);
std::string hex(const Bytes& data);

}  // namespace skylandx
#endif
