#pragma once
#include <cstddef>
#include "dock_rx_clock_plan.hpp"
#include "rx_input_phase.hpp"
#include <cstdint>
#include "esp_err.h"
#include "dma_activity.hpp"
#include "dma_optimize.hpp"
#include "dma_stream_status.hpp"

// Experimental Dock RX only. No startup hook, pin allocation or flash action.
// Single owner: serialize configure/read/shutdown with all CPU link accesses.
namespace dock_dma_rx {
// MEM-only opt-in session. Begin/end must share the transport owner; begin
// requires a fully released module. End returns teardown errors, never frees
// live DMA memory. Baseline false preserves per-request allocation/deletion.
struct MemSessionStats {
    bool retained=false,active=false,payload_cached=false,unit_cached=false,fault=false;
    std::uint64_t reuses=0,isr_callbacks=0;
    bool rx_only_reset=false,full_apb_restore_tx=false,compact_restore_guard=false;
    std::uint64_t register_restores=0,restore_failures=0;
};
// rx_only_reset=true additionally retains both units and avoids shared APB
// reset per response. Experimental: RX Core/FIFO/GDMA resets still run.
// Opt-in finite retained-MEM CPU-read-only payload: keep allocation C2M prime,
// omit per-read zero/C2M, retain stopped M2C/copy and EOF/CRC checks. Select only
// fully released before session begin; cleared by end/shutdown. Failed capture
// bytes outside EOF-valid count may contain stale data and remain UNTRUSTED.
esp_err_t mem_select_owned_payload(bool enabled);
esp_err_t mem_session_begin(bool retain,bool rx_only_reset=false,bool full_apb_restore_tx=false,bool compact_restore_guard=false);
esp_err_t mem_session_end();
MemSessionStats mem_session_stats();

// Explicit diagnostic only (default OFF). Select while fully released. Fixed
// register snapshots add measurement overhead; compare trace ON/OFF separately.
enum class MemTraceStage:unsigned { ReadBegin,BeforeReset,CoreAsserted,CoreReleased,BeforeFifoAssert,FifoAsserted,FifoReleased,FlushStopped,BeforeStart,AfterReceiveCall,EofCallback,Stopped,BeforeFlushUpdate,AfterFlushUpdate,Count };
struct MemTracePoint {
    std::uint32_t time_us32=0,wr_bits=0,rd_bits=0,rx_count=0,bitlen=0;
    std::uint32_t sw_en=0,start=0,core_reset=0,fifo_reset=0,clock_enabled=0,reg_update=0,irq_raw=0;
};
struct MemTrace {
    bool enabled=false,previous_eof_valid=false;
    std::uint32_t serial=0,requested=0,mounted=0,valid_mask=0;
    MemTracePoint previous_eof{},points[unsigned(MemTraceStage::Count)]{};
};
esp_err_t mem_trace_enable(bool);
// Owner snapshot only after the capture is stopped; preserved by teardown.
bool mem_trace_snapshot(MemTrace &);

dock_dma_clock::Plan clock_plan(std::uint32_t requested);
// Last MEM capture clock, read before context deletion; contains actual divider readback and verification.
dock_dma_clock::Plan mem_clock_readback();
bool failed_stream_window_available();
std::size_t failed_stream_window_size();
bool set_sample_positive(bool);
dock_rx_phase::State input_phase();
std::size_t copy_failed_stream_window(std::uint8_t *out,std::size_t capacity,std::uint64_t *absolute_begin=nullptr,std::uint8_t *request=nullptr);
esp_err_t select_stream_origin(std::uint32_t);
std::uint32_t stream_origin();
bool owns_pair(const void *tx_base);
bool warm_session();
// Cumulative task-context timing; persists shutdown. Snapshot/difference per frame.
struct PhaseStats {
    std::uint64_t configure_us=0,flush_us=0,prepare_us=0,enable_us=0;
    std::uint64_t soft_start_us=0,receive_us=0,wait_us=0,stop_us=0,cache_copy_us=0;
    std::uint64_t read_count=0,allocation_count=0;
};
PhaseStats phase_stats();
dma_activity::Counts activity_stats();
using StreamStats=dma_stream::Stats;
esp_err_t select_continuous(bool enabled);
bool continuous();
// True only when the last read_stream/read_stream_view succeeded: the parser verified the full TILE body CRC.
bool last_body_crc_verified();
StreamStats stream_stats();
dma_stream::TimingStats stream_timing();
std::int64_t stream_codec_us();
// Close the capture at the body end announced by the verified reply header.
void set_header_close(bool on);
bool get_header_close();
esp_err_t read_stream(std::uint8_t *out,std::size_t body_length,const std::uint8_t request[8]);
// Strip reply: verified 8-byte header, length pixel bytes and a CRC-32 over the 6
// header bytes and the pixels. Pixels go straight to out (any memory) while they
// arrive; out is only valid when ESP_OK is returned. units receives reply bytes 4..5.
esp_err_t read_strip(std::uint8_t *out,std::size_t length,const std::uint8_t request[8],std::uint16_t *units,
                     bool compact=false,std::size_t *body=nullptr, // compact: tokens, see strip_rle.hpp
                     // raw: the tokens stay here (strip_scan.hpp) and out is not touched, unless
                     // *kept is 0 afterwards. Needs strip_rle::scan_bytes.
                     std::uint8_t *raw=nullptr,std::size_t raw_room=0,std::size_t *kept=nullptr);
// Around a transfer by the link task: waits for a copy to the PSRAM that runs, and none starts meanwhile.
void link_moves_bytes(bool now);
void set_bus_turns(bool on); // off: the priority alone, for comparison
void set_receive_priority(unsigned priority); // 0..5, the receive DMA against the copies; 5 by default
// Writes the kept tokens of read_strip as pixels, through the DMA when set_strip_dma is on. Any task.
bool expand_strip(const std::uint8_t *raw,std::size_t bytes,std::uint8_t *out,std::size_t length);
// Compact replies read in place as soon as READY fell, and those that had to be read block by block.
struct EarlyEnds {std::uint32_t good,missed;};
EarlyEnds early_end_counts();void set_early_end(bool on);
void set_two_copies(bool on);
struct BandChecks {std::uint32_t bands,stale,late,healed,stuck;};BandChecks band_checks();void set_band_check(bool on);
// Between two connections: the internal memory of the picture copies, which the new connection may need in one piece.
void give_back_bands(); // a DMA engine for each of the two cores that expand
// Copies strips to the PSRAM by DMA from small internal bands (strip_band.hpp) instead of
// writing them with the CPU. Default on. Selecting also clears a fault and the sums below.
// ahb: use the AHB GDMA; the AXI one also carries the receiver.
void set_strip_dma(bool on,bool ahb=false);
// Sums since the last set_strip_dma, for both ways. decode: expanding and writing the pixels,
// for plain strips with their CRC. crc: compact strips only. wait, start, sync: DMA only.
struct StripTimes {
    bool selected=false,ahb=false,faulted=false;const char *problem="none";std::size_t internal_bytes=0;
    std::uint64_t rows=0,strips=0,dma_strips=0,refused=0,lost=0;
    double decode_us=0,crc_us=0,wait_us=0,start_us=0,sync_us=0;
};
StripTimes strip_times();
// Explicit opt-in. Never enables an output: preserves an input CLK while
// disarmed, or an already-low GPIO CLK during an armed lazy initialization.
// MASTER frequency support derives from dma_stream_profile.hpp; continuous
// legacy1/2/5MHz, scaled additionally8/10/16/20MHz; finite also500kHz.
// Integrated profile accepts500k/1M/2M/5MHz only; higher-rate research stays isolated.
//100kHz cannot be represented exactly by XTAL/PLL with the RX divider<=256.
// The module uses PARLIO's internal clock output; no RMT resource is used.
// Full-group APB reset requires an explicit true declaration: NO TX/other
// PARLIO unit may be instantiated while this experimental RX context is used.
// Default false refuses configuration without touching GPIO/peripherals.
esp_err_t configure(std::uint32_t frequency_hz,bool exclusive_group=false);
// MEM probe one-shot finite capture (needs exclusive PARLIO group: NO TX unit may exist; continuous policy off).
// Capture length 24..mem_capture_max bytes (128-byte granular buffer); the response is the MEMV1 reply body+16 bytes,
// i.e. at most 4224+16. begin allocates the unit and payload only (no pin change); read has the same caller
// preconditions as read() (DIR=1, READY=1, CLK HIGH); end deletes the unit without touching the pads.
constexpr std::size_t mem_capture_max=4352;
esp_err_t mem_capture_begin(std::uint32_t frequency_hz,std::size_t length);
esp_err_t mem_capture_read(std::uint8_t *out,std::size_t length,std::size_t *received);
void mem_capture_end();
// Preconditions: caller has software ARM, DIR=1, READY=1, CLK=HIGH and all D pins
// input. The caller MUST raise CLK while DIR=0/READY=1, wait>=2us, then
// enter DIR=1 holding CLK HIGH and wait>=2us before read(). read() rejects a
// low clock instead of adding an uncaptured rising edge. PARLIO emits the clock and receives length bytes. The internal
// clock can continue after EOF until stop; FPGA ignores DIR=1 edges once it
// released READY/OE. Receives length bytes with PARLIO
// DMA, restores GPIO CLK low on success/failure. Does not alter DIR/READY.
// Accepts24-byte ordinary,90-byte ROW and2074-byte TILE captures (body plus16 margin).
// Wire training remains8 bytes; extra idle capture bytes are not protocol framing.
// Caller validates all protocol/header/payload CRCs; this function does not.
// Failed reads leave out unchanged. No automatic retry or CPU fallback.
esp_err_t read(std::uint8_t *out, std::size_t length);
// Explicit teardown. Leaves data/CLK inputs, never automatically re-arms.
void shutdown();
std::uint32_t rounded_frequency_hz(std::uint32_t requested_hz); // pure,0 ifunsupported
bool configured();
// Read-only, stricter than configured(): no partial context, handles, payload or live stream remains.
bool mem_quiescent();
esp_err_t last_error();
std::int64_t last_elapsed_us();
std::uint32_t frequency_hz();
std::size_t last_received_bytes();
// Diagnostic bytes only, never a validated response. Call before shutdown.
// Returns0 while busy/unconfigured; output bound by callback count and128.
std::size_t copy_last_received(std::uint8_t *out,std::size_t capacity);
// Last read's diagnostics survive shutdown, until the next read/configure.
const char *stage();
const char *compact_diag();
int ready_before_cleanup();
int clock_before_cleanup();
bool rmt_done();
bool rx_done();
//0: internal master clocks continue until software stop; edge count unknown.
std::size_t burst_clocks();
// Entire stopped DMA allocation, including unreceived/stale bytes: UNTRUSTED.
// Explicit M2C sync is performed after stopping DMA, even when no EOF arrived.
std::size_t copy_last_dma_snapshot(std::uint8_t *out,std::size_t capacity);
esp_err_t snapshot_error();
const char *mode();
const char *transport_name();
bool clock_idle_high();
// Retained diagnostic compatibility: dummy warmup is disabled.
bool warmup_done();
std::int64_t warmup_elapsed_us();
std::size_t warmup_received_bytes();
// Per-read FIFO reset with internal clock running and physical CLK unmapped.
// flush_clocks is the programmed minimum wait, not a pad waveform count.
std::int64_t flush_elapsed_us();
std::uint32_t flush_clocks();
int flush_ready_before();
int flush_ready_after();
int flush_clock_before();
int flush_clock_after();
bool flush_core_reset();
bool exclusive_group_reset();
bool group_exclusive_verified();
bool flush_apb_reset();
std::uint32_t rx_write_bits_before();
std::uint32_t rx_write_bits_after();
std::uint32_t rx_read_bits_before();
std::uint32_t rx_read_bits_after();
// Policy marker: false for validated per-response public enable/disable.
bool persistent_enabled();
bool recreate_each_read();
bool last_context_recreated();
std::int64_t recreate_elapsed_us();
// Opt-in receive optimizations (defaults keep the validated behavior). Rejected
// while a read is in progress. Spin applies to finite short responses only.
esp_err_t set_optimize_options(const dma_optimize::Options &options);
dma_optimize::Options optimize_options();
// Continuous TILE read that leaves the validated body in the stream window and
// returns a pointer to it instead of copying. Header and payload CRC were
// verified by the stream parser; the pointer is valid until the next
// read/read_stream/configure/shutdown. On failure *body is null and no data is
// exposed; there is no retry or fallback.
esp_err_t read_stream_view(const std::uint8_t **body,std::size_t body_length,const std::uint8_t request[8]);
} // namespace dock_dma_rx
