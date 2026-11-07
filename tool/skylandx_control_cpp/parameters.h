#ifndef SKYLANDX_CONTROL_PARAMETERS_H
#define SKYLANDX_CONTROL_PARAMETERS_H
#include "protocol.h"
#include <iosfwd>
#include <yaml-cpp/yaml.h>
namespace skylandx {
// 配置参数与查询目录 / Configuration values and query catalog.
Bytes encode_parameters(const YAML::Node& parameters, const std::string& host_ip);
std::vector<uint16_t> query_keys(const YAML::Node& keys);
std::size_t parameter_size(uint16_t key);
void list_parameters(std::ostream& out);
}
#endif
