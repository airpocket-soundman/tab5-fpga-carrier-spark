#pragma once
#include "link_protocol.h"

// Do not expose any row word until both header and full-row CRC have passed.
static inline bool triangle_row_decode(const uint8_t *frame,unsigned length,const uint8_t request[8],uint16_t words[32]) {
    if(length!=TRI_ROW_RESPONSE_BYTES || !link_validate_row_response(frame,request)) return false;
    for(unsigned x=0;x<32;x++) words[x]=(uint16_t)frame[8+x*2]|(uint16_t)frame[9+x*2]<<8;
    return true;
}
