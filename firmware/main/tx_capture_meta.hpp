#pragma once
#include "../bringup/tab5/main/link_protocol.h"
namespace tx_capture_meta {
enum class Result {Invalid,Unavailable,Available};
inline Result decode(const uint8_t r[8],const uint8_t q[8]) {
    if(q[1]!=LINK_TX_BAD_META || q[4]!=1 || q[5]!=0)return Result::Invalid;
    if(link_validate_response(r,q))return Result::Available;
    const auto crc=link_crc16(r,6);
    if(r[0]==0x5a && r[1]==5 && r[2]==q[2] && r[3]==2 && r[4]==0 && r[5]==0 && r[6]==uint8_t(crc) && r[7]==uint8_t(crc>>8))return Result::Unavailable;
    return Result::Invalid;
}
}
