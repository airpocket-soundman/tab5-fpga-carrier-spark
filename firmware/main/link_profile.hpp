#pragma once
// Which clock rates the screen's own connections use: the fast ones if they connect, else the
// slow ones. Rates that somebody chose over USB are left alone.
#include <cstdint>
namespace link_profile {
struct Rates {
    std::uint32_t send=0,receive=0;bool positive=false; // positive: the receiver's sample edge
    bool operator==(const Rates &o) const {return send==o.send && receive==o.receive && positive==o.positive;}
};
inline constexpr Rates fast{40000000,32000000,true},safe{20000000,16000000,false};
// Link: Rates rates(); bool set(Rates), only while disarmed; void disarm(); bool arm().
template<class Link> bool use(Link &link,const Rates &r) {link.disarm();return link.set(r) && link.arm();}
template<class Link> bool connect(Link &link) {
    const auto now=link.rates();
    if(!(now==fast) && !(now==safe))return link.arm();
    return use(link,fast) || use(link,safe);
}
// A live picture failed. failures: how many in a row before this one.
template<class Link> bool again(Link &link,unsigned failures) {
    if(failures>=2 && link.rates()==fast)return use(link,safe);
    return link.arm();
}
}
