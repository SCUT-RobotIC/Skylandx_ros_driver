#ifndef SKYLANDX_LIGHT_CHANNELS_H
#define SKYLANDX_LIGHT_CHANNELS_H

#include "protocol.h"

#include <functional>
#include <iosfwd>
#include <optional>

namespace skylandx {

struct LightChannels {
    bool channel0;
    bool channel1;
};

using Exchange = std::function<Bytes(uint16_t, const Bytes&, int)>;

Bytes make_uplink_request(bool enabled);
// 读写顶部参数 0。未指定 desired 时只打开通信、读取并关闭。
void run_light_channels(const Exchange& exchange, int timeout_ms,
                        std::optional<LightChannels> desired, std::ostream& out);

}  // namespace skylandx
#endif
