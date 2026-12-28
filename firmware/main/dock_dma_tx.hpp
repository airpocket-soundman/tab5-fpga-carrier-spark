#pragma once
#include <cstdint>
#include <cstddef>
#include "esp_err.h"

// Optional ESP32-P4/IDF5.5.2 Dock request TX experiment. No boot hook.
// Single owner: serialize with the CPU transport and PARLIO RX module.
struct parlio_dock_pair_guard;

namespace dock_dma_tx {
// MEM-only opt-in session. Begin/end must share the transport owner; begin
// requires a fully released module. End returns teardown errors, never frees
// live DMA memory. Baseline false preserves per-request allocation/deletion.
struct MemSessionStats {
    bool retained=false,active=false,payload_cached=false,unit_cached=false,fault=false;
    std::uint64_t reuses=0,isr_callbacks=0;
    bool rx_only_reset=false,full_apb_restore_tx=false,compact_restore_guard=false,fixed_data_route=false;
    std::uint64_t register_restores=0,restore_failures=0;
};
// rx_only_reset=true additionally retains both units and avoids shared APB
// reset per response. Experimental: RX Core/FIFO/GDMA resets still run.
esp_err_t mem_session_begin(bool retain,bool rx_only_reset=false,bool full_apb_restore_tx=false,bool compact_restore_guard=false);
esp_err_t mem_session_end();
MemSessionStats mem_session_stats();
// Select before session begin, only with every transport resource released.
esp_err_t mem_select_fast_pack(bool);
// Independent GFX opt-in, selected only with all TX resources released. The
// setting survives ARM teardown; boot default is false. MEM policy is unchanged.
esp_err_t select_gfx_fast_pack(bool);
bool gfx_fast_pack();
// GFX observation only; boot default true, survives shutdown. Select with the
// serialized disarmed owner and all TX resources released. MEM always observes.
// OFF skips the eight phase timers, packed-byte preview and four register
// snapshots; cumulative phase stats freeze for these GFX calls (not reset).
// Per-call preview length/captured flags are zero; total length/pack selection,
// safety readbacks, actual counters, elapsed time and driver counter folding remain.
bool observation_enabled();
esp_err_t select_observation(bool enabled);
bool gfx_pack_observed();
bool gfx_fast_pack_actual();
const char *gfx_fast_pack_path();
// MEM-only, select after GPIO ARM while resources are fully released; requires
// retained full-APB-restore session. End/shutdown restores CPU INPUT routing.
esp_err_t mem_select_fixed_data(bool);
bool mem_fixed_data_ready();
// Opaque owned TX base only when disabled, queues retired, DMA stopped.
const void *mem_idle_unit_base();
// Explicit full-APB/retained-unit policy only; never maps GPIO or starts DMA.
esp_err_t mem_restore_after_apb(const parlio_dock_pair_guard *guard=nullptr);
// Cheap identity only; owned-operation driver must validate all idle state.
const void *mem_owned_unit_base();

enum class Phase { SampleNegative=0, SamplePositive=1 };
// Pure configuration: no GPIO/peripheral access or allocation. Supported exact
// rates500k/1M/2M/5MHz; MEM-only build additionally accepts opt-in experimental8/10MHz. DefaultNEG leaves output clock inversion disabled.
// Changing an allocated unit's rate/phase requires explicit shutdown first.
esp_err_t configure(std::uint32_t frequency_hz,Phase phase=Phase::SampleNegative);
// Caller must be software-armed, own DIR=0/READY=0/CLK=0, and serialize all
// link access. Lazy allocation can enable data outputs only inside this call.
// Persistent-TDD proof: requires an already warmed continuous RX session.
// Sends exact length*16 internal bits on16 lanes; onlylow8 are mapped
// (8..1290 protocolbytes, exactlylength physical clock cycles by gatedVALID) with internal-CS hardware clock
// gating and no external VALID pin. Success retains TX enabled and restores
// CPU GPIOLOW clock/data inputs. No per-packet unit disable or failure retry.
// SDK FIFO-ready startup loop has no whole-call timeout; wait completion50ms.
esp_err_t write(const std::uint8_t *request,std::size_t length);
// A strip list: 8 header bytes, the words, and 4 bytes for the CRC-32, which is filled in here.
// Optional: packs a list that write_list() will be given next. drop_ahead(): that list will not come.
void pack_ahead(std::uint8_t *wire,std::size_t length,const std::uint8_t header[8]);void drop_ahead();
// Burst (16, 32, 64, 128 bytes) and priority (0..5) of the sender's DMA, from the next connection on.
void set_dma(unsigned burst,unsigned priority);
// Transfers that went out wrong because their DMA was late.
std::uint32_t starved();
// After a refused list: whether the bytes that its DMA read were right (then they were damaged later).
const char *sent_list_check(const std::uint8_t *wire,std::size_t length);
esp_err_t write_list(std::uint8_t *wire,std::size_t length);
// MEM probe only: one whole MEMV1 request (8..4224 bytes) as ONE transfer, with NO continuous-RX pairing. Requires that no
// PARLIO RX unit exists (the RX context is created after the request). Same pad/clock handling as write(). Success
// leaves data pads as inputs and CLK a GPIO output LOW. release_standalone() then deletes the unit and payload.
esp_err_t write_standalone(const std::uint8_t *request,std::size_t length);
void release_standalone();
struct Counters {std::uint64_t allocations=0,unit_allocations=0,payload_frees=0,deletes=0,enables=0,disables=0,transmits=0,completions=0,bytes=0,dma_bytes=0,copy_bytes=0;};
Counters counters();
struct RouteStats {bool fixed=false,pads_ready=false,tx_owner=false,oe_off_verified=false,oe_on_verified=false;std::uint32_t installs=0,hits=0,oe_enables=0,oe_disables=0,guard_failures=0;};
esp_err_t select_fixed_route(bool);
bool fixed_route();
bool fixed_data_ready();
esp_err_t set_managed_data_oe(bool output);
esp_err_t prepare_gpio_request();
esp_err_t restore_fixed_tx_data();
RouteStats route_stats();
struct PhaseStats {std::uint64_t us[8]{},timer_calls=0;};
PhaseStats phase_stats();
struct Debug {std::uint8_t packed[32]{};std::uint32_t packed_bytes=0,total_packed_bytes=0;std::uint32_t registers[4][7]{};bool captured[4]{};std::uint32_t before_submit[3]{},after_submit[3]{},after_complete[3]{};bool before_phase_verified=false,submit_phase_verified=false,complete_phase_verified=false;bool gfx_pack_observed=false,gfx_fast_pack_selected=false,gfx_fast_pack_actual=false;};
Debug debug();
bool pair_verified();
// Explicit teardown, no re-arm; releases data andCLK to inputs.
// Integration requires the local driver's unused-GPIO record fix so deleting
// a TX unit with valid_gpio=-1 does not accidentally disableGPIO0.
void shutdown();
std::uint32_t rounded_frequency_hz(std::uint32_t requested_hz);
std::uint32_t frequency_hz();
Phase phase();
const char *phase_name();
bool configured();
bool initialized();
// Read-only: rejects partial cleanup with a remaining unit, payload, enabled flag or configuration.
bool mem_quiescent();
esp_err_t last_error();
std::int64_t last_elapsed_us();
bool last_transmit_done();
std::uint8_t last_idle_value();
const char *stage();
const char *transport_name();
} // namespace dock_dma_tx
