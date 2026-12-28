#pragma once
#include <cstdint>
#include "../bringup/tab5/main/link_protocol.h"
#include "../bringup/tab5/main/mem_protocol.h"
namespace mem_wire {
enum class Kind { Success, DeviceStatus, SemanticError, WireError };
struct Reply { Kind kind=Kind::WireError; uint8_t status=0xff; uint16_t value=0; };
inline Reply decode(const uint8_t *r,const uint8_t *q) {
    const auto crc=link_crc16(r,6);
    if(r[0]!=0x5a || r[2]!=q[2] || r[3]!=2 || r[6]!=uint8_t(crc) || r[7]!=uint8_t(crc>>8))return {};
    return {r[1]?Kind::DeviceStatus:(mem_validate_response(r,q)?Kind::Success:Kind::SemanticError),r[1],uint16_t(r[4]|uint16_t(r[5])<<8)};
}
inline bool range(uint32_t base,uint32_t count) {
    return mem_range_valid(base,count);
}
}
