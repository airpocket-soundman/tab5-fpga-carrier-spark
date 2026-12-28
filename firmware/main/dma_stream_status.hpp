#pragma once
#include <cstdint>
#include "dma_capture_lease.hpp"
namespace dma_stream {
struct Stats {
    std::uint64_t published_bytes=0,consumed_bytes=0,isr_copy_bytes=0,last_match_end=0,last_window_base=0,session_id=0;
    std::uint32_t write_cursor32=0,read_cursor32=0,origin=0,partial_callbacks=0,eof_callbacks=0;
    std::uint32_t stash_overruns=0,order_errors=0,lost_bytes=0;
    std::uint32_t fifo_overflows=0,timeouts=0,packets=0,last_window_bytes=0,last_match_offset=0;
    std::uint32_t capture_stops=0,ready_tail_stops=0,budget_stops=0,late_callback_bytes=0;
    std::uint32_t last_stop_reason=0,last_stop_offset=0,last_ready_latch_offset=0;
    std::uint32_t descriptor_allocated=0,descriptor_count=0,descriptor_sizes[8]{},descriptor_buffers[8]{},descriptor_next[8]{};
    std::uint32_t clock_source_selector=0,clock_divider=0,clock_numerator=0,clock_denominator=0,clock_actual_hz=0;
    bool descriptor_mounted=false,descriptor_linked=false,descriptor_contiguous=false,clock_verified=false;
    int parser_result=0;bool started=false,last_ready_latch_valid=false;
};
enum TimingIndex { ACTIVE_GAP_MAX_US,LAST_ACTIVE_GAP_MAX_US,LAST_FIRST_CALLBACK_US,FIRST_CALLBACK_MAX_US,ISR_SERVICE_MAX_US,GAP_GT_RING_BUDGET_COUNT,SOFT_ON_BEGIN_US32,SOFT_ON_END_US32,MUX_BEGIN_US32,MUX_END_US32,SOFT_OFF_BEGIN_US32,SOFT_OFF_END_US32,UNMAP_BEGIN_US32,UNMAP_END_US32,ACTIVE_BEGIN_US32,LOSS_CAPTURE_US32,BEGIN_WRITE,BEGIN_READ,BEGIN_FENCE,BEGIN_BACKLOG,CANDIDATE_US32,CANDIDATE_WRITE,CANDIDATE_READ,SOFT_OFF_WRITE,SOFT_OFF_READ,CANDIDATE_TO_SOFT_OFF_US,CANDIDATE_TO_SOFT_OFF_BYTES,FIRST_HEADER_INDEX,HEADER_BODY_AVAILABLE,HEADER_VALID_COUNT,FIRST_HEADER_PREFIX_INDEX,HEADER_PREFIX_AVAILABLE,LOSS_WINDOW_SIZE,LOSS_WINDOW_BASE,LAST_FEED_BEGIN_US32,LAST_FEED_END_US32,CANDIDATE_PARSE_US,DISCARDED_PUBLISHED_BYTES,ISR_STOP_US32,ISR_STOP_EPOCH_BYTES,SW_ON_MUX_CRITICAL_MAX_US,GAP_GT_BLOCK_PERIOD_COUNT,GAP_GT_BUFFER_LEASE_COUNT,TIMING_COUNT };
inline constexpr const char *timing_names[TIMING_COUNT]={"active_gap_max_us","last_active_gap_max_us","last_first_callback_us","first_callback_max_us","isr_service_max_us","gap_gt_ring_budget_count","soft_on_begin_us32","soft_on_end_us32","mux_begin_us32","mux_end_us32","soft_off_begin_us32","soft_off_end_us32","unmap_begin_us32","unmap_end_us32","active_begin_us32","loss_capture_us32","begin_write","begin_read","begin_fence","begin_backlog","candidate_us32","candidate_write","candidate_read","soft_off_write","soft_off_read","candidate_to_soft_off_us","candidate_to_soft_off_bytes","first_header_index","header_body_available","header_valid_count","first_header_prefix_index","header_prefix_available","loss_window_size","loss_window_base","last_feed_begin_us32","last_feed_end_us32","candidate_parse_us","discarded_published_bytes","isr_stop_us32","isr_stop_epoch_bytes","sw_on_mux_critical_max_us","gap_gt_block_period_count","gap_gt_buffer_lease_count"};
inline constexpr unsigned hardware_count=29;
inline constexpr const char *hardware_names[hardware_count]={"captured","global_group","local_group","channel","irq_raw","irq_masked","prefetched_desc","prefetched_bf0","prefetched_bf1","success_eof_desc","error_eof_desc","desc_idle","software_desc","fifo_status","channel_state","inlink1","inlink2","desc0_address","desc1_address","desc0_owner","desc1_owner","desc0_length","desc1_length","desc0_size","desc1_size","desc0_next","desc1_next","desc0_buffer","desc1_buffer"};
struct TimingStats {std::uint32_t value[TIMING_COUNT]{},history[32][7]{},hardware[hardware_count]{},stopped_hardware[hardware_count]{};std::uint8_t head[128]{},tail[128]{};std::uint32_t head_bytes=0,tail_bytes=0;bool failure_captured=false;};
}
