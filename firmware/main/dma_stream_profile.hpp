#pragma once
#include <cstdint>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
namespace dma_stream {
#if defined(CONFIG_DOCK_STREAM_SCALED) || defined(DMA_STREAM_SCALED_TEST)
// The task reads the DMA ring in place. The ring is longer than the longest reply (a strip,
// 41 KB), so a task that waits for the PSRAM can fall behind without losing a byte.
inline constexpr std::uint32_t block_bytes=2048,ring_nodes=32,stash_bytes=65536,window_bytes=8192,lease_bytes=6144;
inline constexpr const char *profile_name="scaled_2048x32";
inline constexpr bool scaled=true;
#else
inline constexpr std::uint32_t block_bytes=256,ring_nodes=2,stash_bytes=4096,window_bytes=4096,lease_bytes=3072;
inline constexpr const char *profile_name="legacy_256x2";
inline constexpr bool scaled=false;
#endif
inline constexpr std::uint32_t ring_bytes=block_bytes*ring_nodes,reserve_bytes=stash_bytes-lease_bytes;
#if defined(CONFIG_DOCK_STREAM_HIGH_RATES) || defined(DMA_STREAM_HIGH_RATES_TEST)
inline constexpr bool high_rates=true;
#else
inline constexpr bool high_rates=false;
#endif
static_assert(!high_rates || scaled,"High rates require scaled descriptor profile");
inline constexpr const char *rate_profile=high_rates?"scaled_explicit_40mhz":scaled?"scaled_explicit_20mhz":"legacy_explicit_5mhz";
constexpr bool continuous_rate(std::uint32_t hz) {return hz==1000000 || hz==2000000 || hz==5000000 || (scaled && (hz==8000000 || hz==10000000 || hz==16000000 || hz==20000000)) || (high_rates && (hz==21333333 || hz==22000000 || hz==22857143 || hz==23529412 || hz==24000000 || hz==25000000 || hz==26666667 || hz==32000000 || hz==36000000 || hz==40000000));}
// Nominal buffer lease after one 1024-byte block completes: remaining ring bytes at the advertised rate (us).
// Not a measured IRQ latency bound; fractional dividers make the true period vary around this mean.
constexpr std::uint32_t remaining_lease_us(std::uint32_t hz) {return hz?std::uint32_t((std::uint64_t(ring_bytes-block_bytes)*1000000+hz-1)/hz):0;}
constexpr std::uint32_t min_remaining_lease_us=70;
constexpr bool continuous_arm_allowed(std::uint32_t hz,bool bulk,bool tile) {return continuous_rate(hz) && bulk && tile;}
inline constexpr const char *continuous_arm_error=high_rates?"continuous_highrate_requires_1_2_5_8_10_16_20_21p333333_22_22p857143_23p529412_24_25_26p666667_32_36_40mhz_bulk_tile":scaled?"continuous_scaled_requires_1_2_5_8_10_16_20mhz_bulk_tile":"continuous_legacy_requires_1_2_5mhz_bulk_tile";
static_assert(stash_bytes%block_bytes==0 && ring_bytes%block_bytes==0 && lease_bytes%block_bytes==0);
static_assert((std::uint64_t(1)<<32)%stash_bytes==0 && (std::uint64_t(1)<<32)%ring_bytes==0);
static_assert(reserve_bytes>=2*block_bytes);
}
