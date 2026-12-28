#pragma once
#if defined(__has_include)
#if __has_include("sdkconfig.h")
#include "sdkconfig.h"
#endif
#endif
#include "dock_rx_clock_plan.hpp"
#include "rx_input_phase.hpp"
#include <cstddef>
#include <cstdint>
#include "dma_activity.hpp"
#include "dma_stream_status.hpp"
#include "mem_wire.hpp"
#include "../bringup/tab5/main/triangle_model.h"
namespace dock_gpu {
struct Stats { uint64_t scene_batches=0,scene_records=0,scene_upload_batches=0,scene_upload_records=0; dma_activity::Counts dma_activity; uint64_t tx_phase_timer_calls=0,tx_phase_us[8]{},dma_phase_us[9]{},dma_read_count=0,dma_allocation_count=0; int64_t arm_init_us=0; uint32_t arm_warmup_words=0,arm_warmup_tiles=0,arm_init_exchanges=0,arm_init_bytes=0; uint32_t probe_tiles=0,probe_pixels=0,batch_probe_count=0,batch_probe_triangles=0,batch_probe_words=0,batch_probe_last_bytes=0,batch_probe_last_dma_bytes=0; uint64_t gpio_requests=0,gpio_request_bytes=0; uint64_t exchanges=0,rows=0,tiles=0,tile_crc_reused=0,bytes=0;uint32_t errors=0; int64_t command_us=0, row_us=0, tx_us=0, ready_wait_us=0, rx_us=0, turnaround_us=0, codec_us=0; uint32_t dma_frames=0,dma_last_bytes=0,sync_prefix_bytes=0,dma_sync_offset=0; int32_t dma_last_error=0; bool dma_group_exclusive_verified=false,dma_flush_apb_reset=false,dma_context_recreated=false,dma_flush_core_reset=false,dma_sync_valid=false,dma_warmup_done=false; int64_t dma_warmup_us=0; uint32_t dma_rx_write_before=0,dma_rx_write_after=0,dma_rx_read_before=0,dma_rx_read_after=0; uint32_t dma_warmup_bytes=0,dma_flush_nominal_clocks=0; int64_t dma_recreate_us=0,dma_flush_total_us=0,dma_last_flush_us=0; int dma_flush_ready_before=-1,dma_flush_ready_after=-1,dma_flush_clock_before=-1,dma_flush_clock_after=-1; uint64_t model_loads=0,model_poses=0,model_draws=0; int64_t model_load_us=0,model_pose_us=0,model_draw_us=0; };
// Strip transport: command lists of up to 3072 words, one 640-pixel wide reply.
struct StripStats { uint64_t lists=0,replies=0,list_bytes=0,reply_bytes=0,device_units=0,busy_us=0,rereads=0,damaged=0,relinks=0; }; // unit = 64 core clocks
bool set_strip_mode(bool selected);
bool strip_mode();
// Replies as colour runs where the device offers them (default on). For comparisons.
void set_pack_ahead(bool on);

void set_strip_compact(bool selected);
bool strip_compact();
// Compact replies are only checked while they arrive; the pixels are written afterwards by
// whichever core is free (default on). Totals since the start; helped: by the drawing task.
struct StripSplit { bool selected=false;uint32_t strips=0,helped=0;uint64_t us=0; };
void set_strip_split(bool selected);
StripSplit strip_split();
// Where the last strip that could not be received stopped, and after how long.
const char *strip_failure();const char *strip_refusal();
uint32_t strip_failure_us();
bool strip_negotiated();
bool strip_blend(); // the connected circuit draws translucent triangles
unsigned strip_rows(); // of the connected circuit: 32 or 16
StripStats strip_stats();
// Difference between the last damaged strip and its good second read, in bytes.
struct StripDamage { uint32_t first=0,last=0,count=0,rows=0,stream_offset=0;uint8_t bad[48]{},good[48]{}; };
StripDamage strip_damage();
// A strip whose CRC is wrong is read once more; the device still holds it. If that is wrong
// too, a live demo (true) shows the damaged strip and counts it; otherwise the frame fails.
void set_strip_tolerance(bool show_damaged);
// Live demos only: a new handshake after a failed transfer. Counted in relinks.
bool arm();
bool relink(bool (*connect)()=arm);
// One owner per frame, between begin_frame and end_frame. A worker task on the other
// core owns the link until strip_end. words points at 3072 writable list words.
class StripSink {
public:
    // behind: another picture may still be on its way; its sink must be sealed.
    bool begin(bool (*cancelled)(void *),void *context,bool behind=false);
    void rebind(bool (*cancelled)(void *),void *context) {cancel=cancelled;ctx=context;}
    void seal(); // no more lists. end() does it too
    uint16_t *acquire();
    bool submit(uint16_t *words,unsigned count,unsigned rows,uint16_t *pixels);
    bool end();
    ~StripSink();
private:
    bool open=false,sealed=false;unsigned round=0;bool (*cancel)(void *)=nullptr;void *ctx=nullptr;
};
struct Trace { uint8_t request[8]{},response[128]{}; uint32_t response_bytes=0,response_total_bytes=0; bool response_truncated=false; bool failed=false; const char *dma_stage="none"; bool dma_rmt_done=false,dma_rx_done=false; uint32_t dma_burst_clocks=0; int dma_ready_before_cleanup=-1,dma_clock_before_cleanup=-1,dma_snapshot_error=0; };
struct Timing { unsigned half_us=100,setup_us=100,guard_us=200; };
struct TimingNs { unsigned half_ns=100000,setup_ns=100000,guard_ns=200000; };
struct Periods { uint32_t intervals=0,min_cycles=0,max_cycles=0,cpu_hz=0; uint64_t total_cycles=0; bool extrema_available=false; };
void initialize();
bool arm();
bool arm_mem();
mem_wire::Reply mem_command(uint8_t op,uint16_t value);
// MEMV1 long frame: sends req_len bytes in one DIR=0 burst, reverses the bus, reads up to want bytes (stops at a plain
// nonzero-status reply). No retry/fallback. On failure the link is disarmed and received holds the bytes read so far.
bool xfer_long(const uint8_t *req,unsigned req_len,uint8_t *resp,unsigned want,unsigned &received,bool &status_only);
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
// MEMV1 long frame over PARLIO DMA (opt-in, MEM probe only). ONE whole request is sent as ONE persistent-style TX DMA
// transfer (<=4224 bytes), then ONE finite RX capture of body_len+16 bytes is taken (the device prepends 8 x c3 to a reply
// to a TAGGED request). The reply body is located by header CRC and copied to resp (without the prefix). No retry, no
// fallback; any failure disarms the link (same policy as xfer_long). hz: 500000/1000000/2000000/5000000.
struct XferDmaInfo {
    dock_dma_clock::Plan rx_clock; // Populated only for explicit MEM integer-divider diagnostics.
    unsigned captured=0,sync_offset=0,received=0;       // EOF event bytes, header offset, reply bytes copied to resp
    bool status_only=false,tx_done=false,rx_done=false;
    int tx_error=0,rx_error=0;                          // esp_err_t
    const char *tx_stage="none",*rx_stage="none";
    int64_t total_us=0,tx_us=0,rx_config_us=0,ready_wait_us=0,rx_us=0,turnaround_us=0;
    int64_t guard_total_us=0,tx_config_us=0,tx_transfer_us=0,tx_release_us=0,rx_release_us=0,finish_us=0,unwrap_copy_us=0,inputs_us=0;
    unsigned raw_len=0;
    int ready_after_dir=-1,ready_after_rx=-1;   // READY level right after DIR=1 and after the capture
    unsigned bus_after_dir=0;                   // CPU read of the 8 data pads right after DIR=1 (before the RX flush): c3 if the device drives
};
// raw must hold mem capture max (4352) bytes; on return it holds the capture (also after a failure, when one was taken).
// Diagnostic options (all default = the validated-by-design baseline). rx_positive: RX sample edge (default negative, as GFX);
// rx_invert: SOFTWARE bit inversion of the captured bytes before the header search (no hardware inversion exists);
// margin 16..64: capture = body+margin and the header is searched at offsets 0..margin; rx_delay_us: wait between DIR=1 and the
// RX start; rx_first: build the RX context BEFORE the request is sent (TX unit is created while it exists and deleted before
// the RX flush), instead of after it.
// TX side: tx_positive selects the dock_dma_tx Phase (SampleNegative default = GPU baseline; SamplePositive = i_inv=1/o_inv=1, matrix 0,
// data launched on the falling edge); tx_preamble (0..4) prepends that many 0x00 bytes to the request on the wire (absorbs a one-byte
// shift between data and the device's sampled edge); tx_settle_us (0..2000) holds CLK=LOW/DIR=0 that long before and after the TX.
struct XferDmaOptions {uint32_t rx_hz=0;bool rx_positive=false,rx_invert=false,rx_first=false,tx_positive=false;unsigned margin=16,rx_delay_us=0,tx_preamble=0,tx_settle_us=0,guard_us=200;};
bool xfer_long_dma(const uint8_t *req,unsigned req_len,uint8_t *resp,unsigned body_len,uint8_t *raw,uint32_t hz,const XferDmaOptions &opt,XferDmaInfo &info);
#endif
void disarm();
bool armed();
bool all_scenes_negotiated();
bool set_frame_timing(bool);
bool frame_timing();
bool frame_timing_negotiated();
bool set_tx_observation(bool);
bool tx_observation();
bool set_tx_fast_pack(bool);
bool tx_fast_pack_available();
bool tx_fast_pack();
bool tx_fast_pack_observed();
bool tx_fast_pack_actual();
const char *tx_fast_pack_path();
bool draw2d_batch(const uint16_t *records,unsigned count);
bool upload2d(const uint16_t words[1024]);
bool busy();
// MEM probe progress display only: read-only checks; never changes CLK/DIR/DATA to force idle.
bool mem_display_transport_released();
bool mem_display_pins_idle();
struct MemDisplayIdleSnapshot {
    uint32_t failure_mask=0,clock_matrix=0,dir_matrix=0,data_matrix[8]{};
    uint64_t output_enabled=0,output_levels=0;
    unsigned ready=0;
};
MemDisplayIdleSnapshot mem_display_idle_snapshot();
bool set_stream_origin(uint32_t);
uint32_t stream_origin();
dock_dma_clock::Plan dma_rx_clock_plan();
bool set_dma_rx_sample_positive(bool);
bool dma_rx_sample_positive();
dock_rx_phase::State dma_rx_input_phase();
bool failed_stream_window_available();
std::size_t failed_stream_window_size();
std::size_t copy_failed_stream_window(std::uint8_t *,std::size_t,std::uint64_t *,std::uint8_t *);
bool set_tx_scope(bool batch_only);
const char *tx_scope();
bool set_tx_route(bool fixed);
const char *tx_route();
bool set_tx_mode(bool selected,uint32_t frequency);
bool set_tx_phase(bool positive);
bool tx_phase_positive();
bool arm_warmup_verified();
bool tx_mode();
bool tx_id_probe();
// Carrier track J image only (opcodes 0x4c/0x4d). Armed, idle. Other images answer status 2 -> link error.
bool edge_read(uint8_t index,uint16_t *value);
bool edge_clear();
struct TxCapture {bool trusted=false,available=false,meta_trusted=false;uint8_t meta_status=0,meta_response[8]{};uint16_t caps=0,edges=0,flags_length=0,generation=0;uint8_t bytes[8]{};};
bool read_tx_capture();
TxCapture tx_capture();
uint32_t tx_rate();
bool set_timing(Timing);
Timing timing();
bool set_timing_ns(TimingNs);
TimingNs timing_ns();
bool direct_gpio();
bool direct_gpio_compiled();
bool set_dma_rx(uint32_t frequency_hz);
bool set_dma_scope(bool bulk_only);
bool set_dma_optimize(bool success_snapshot,bool zero_copy_view,uint32_t spin_budget_us);
bool dma_optimize_success_snapshot();
struct ClockDriveState {int requested=-1,applied=-1,live=-1;bool verified=true;uint32_t applies=0;};
struct DataDriveState {int requested=-1;int applied[8]={-1,-1,-1,-1,-1,-1,-1,-1};int live[8]={-1,-1,-1,-1,-1,-1,-1,-1};bool available=false,verified=false,pad_unchanged=true;uint32_t applies=0;};
bool data_drive_available();
bool set_data_drive(int strength);
DataDriveState data_drive_state();
bool set_clock_drive(int strength);
ClockDriveState clock_drive_state();
bool set_tx_reset_policy(uint32_t policy);
uint32_t tx_reset_policy();
bool dma_optimize_zero_copy_view();
struct CrcBench {uint32_t iterations=0,bytes=0;uint64_t bitwise_us=0,onetable_us=0,slice8_us=0;uint16_t crc_bitwise=0,crc_onetable=0,crc_slice8=0;bool equal=false;};
// Pure computation on a private buffer; never touches pins. Returns false while armed or busy.
bool crc_bench(uint32_t iterations,CrcBench &out);
bool set_reuse_stream_crc(bool enabled);
bool dma_optimize_reuse_stream_crc();
uint32_t dma_optimize_spin_budget_us();
bool set_dma_continuous(bool);
const char *dma_rx_mode();
dma_stream::Stats stream_stats();
dma_stream::TimingStats stream_timing();
const char *dma_scope();
bool set_readout_tile(bool);
bool readout_tile();
bool set_triangle_batch(bool);
bool triangle_batch();
bool set_empty_tiles(bool);
bool empty_tiles();
bool set_tile_bins(bool);
// Opt-in: omit the redundant full-frame colour/depth pre-fill in the FPGA backend. Disarmed+idle only.
bool set_host_prefill_skip(bool);
bool host_prefill_skip();
bool tile_bins();
bool triangle_batch_negotiated();
// Resident triangle model (MODEL_CAPS/LOAD/POSE/DRAW). Opt-in, default OFF.
// Selection requires disarmed+idle. A device without MODEL_CAPS support makes
// model_caps() fail explicitly; there is no automatic fallback to TRI_BATCH.
bool set_model_mode(bool selected);
bool model_mode();
bool model_negotiated();
bool model_resident();
bool model_caps(uint16_t *max_vertices,uint16_t *max_triangles);
bool model_load(const model_vertex_t *vertices,unsigned vertex_count,const model_triangle_t *triangles,unsigned triangle_count);
bool model_pose(const model_pose_t &pose,uint16_t *valid_vertices=nullptr);
bool model_draw(uint8_t tile_x,uint8_t tile_y,uint16_t *drawn,uint16_t *skipped);
bool triangles(const uint16_t *records,unsigned count);
bool dma_rx_compiled();
uint32_t dma_rx_frequency();
uint32_t dma_rx_actual_frequency();
uint32_t dma_rx_source_frequency();
uint32_t dma_rx_clock_divider();
const char *rx_transport();
bool sync_negotiated();
bool dma_recreate_each_response();
bool dma_persistent_enabled();
Periods periods(bool read);
Stats stats();
Trace trace();
const char *error();
bool command(uint8_t op,uint16_t value,uint16_t *result=nullptr);
bool row(uint8_t y,uint8_t plane,uint16_t words[32]);
bool tile(uint8_t plane,uint16_t words[1024]);
bool echo(unsigned count);
bool tx_batch_probe(unsigned count,bool (*cancelled)(void *)=nullptr,void *context=nullptr);
// Diagnostic only: same ordered triangle workload through one transport worker.
// limit=1 sends immediately; limit=64 coalesces only already queued records.
struct QueueProbe { unsigned records=0,batches=0,max_batch=0,verified_words=0; std::uint32_t completed_ticket=0; std::int64_t elapsed_us=0; bool coalesced=false; };
bool queued_triangle_probe(unsigned records,bool coalesce,bool (*cancelled)(void *)=nullptr,void *context=nullptr);
QueueProbe queued_probe_stats();
// Opt-in normal-render tile queue. Caller holds begin_frame() until end().
// Only the creating task calls these APIs. Submitted records/results stay in
// owned tile slots; the queue copies small job metadata only. Producer may use
// the shared transport only after drain succeeds, never while work is pending.
struct FrameBatchQueue;
struct FrameTileSlot;
constexpr unsigned frame_batch_tile_max_triangles=1728;
bool set_frame_batch_queue(bool);
bool frame_batch_queue_enabled();
struct FrameQueueRuntime {bool available=false,present=false,idle=false;std::uint64_t worker_cpu_us=0;};
// Low-frequency idle audit only. No sampling waits; a running worker is invalid.
FrameQueueRuntime frame_batch_queue_runtime();
FrameBatchQueue *frame_batch_queue_begin(bool (*cancelled)(void *)=nullptr,void *context=nullptr);
bool frame_batch_queue_drain(FrameBatchQueue *);
// Acquire returns null when both slots are reserved; it never waits or silently falls
// back. Records are writable only before submit. Result is valid until release.
FrameTileSlot *frame_batch_tile_acquire(FrameBatchQueue *);
// Frame boundary only: before any acquire/submit. Zero is a CLEAR-only tile.
// Existing larger pools are reused; no growth while a slot is owned/in flight.
bool frame_batch_tile_capacity(FrameBatchQueue *,unsigned max_records);
uint16_t *frame_batch_tile_records(FrameTileSlot *);
bool frame_batch_tile_submit(FrameBatchQueue *,FrameTileSlot *,unsigned count);
const uint16_t *frame_batch_tile_wait(FrameBatchQueue *,FrameTileSlot *);
bool frame_batch_tile_release(FrameBatchQueue *,FrameTileSlot *);
// Fences all prior jobs before clearing handle, including cancel/error. Worker
// and owned buffers stay idle for the next frame. set_frame_batch_queue(false)
// while disarmed/idle joins and releases the cache; no per-frame task churn.
// Pure callback cancellation returns false after its marker fence, retaining
// ARM only with clean requests and checked idle pins/RX. Explicit aborts and
// argument/allocation/transport faults retain fail/disarm behavior.
bool frame_batch_queue_end(FrameBatchQueue *&,bool abort=false);
bool tile_probe(unsigned count,bool (*cancelled)(void *)=nullptr,void *context=nullptr);
bool begin_frame();
void end_frame();
}
