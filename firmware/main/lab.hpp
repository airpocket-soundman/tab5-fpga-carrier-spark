#pragma once
#include "dma_activity.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

namespace lab {
#ifdef CONFIG_GPU_LAB_DEMO_WIDTH
constexpr int width=CONFIG_GPU_LAB_DEMO_WIDTH,height=CONFIG_GPU_LAB_DEMO_HEIGHT;
#else
constexpr int width=640,height=360;
#endif
constexpr int scene_count = 8, load_count = 3;
#if defined(CONFIG_GPU_LAB_FRACTAL_VIVID) || defined(LAB_TEST_FRACTAL_VIVID)
constexpr bool vivid_fractals=true;
#else
constexpr bool vivid_fractals=false;
#endif
inline const char *fractal_palette_name() { return vivid_fractals?"vivid32":"legacy"; }
#if defined(CONFIG_GPU_LAB_VISUAL_PROFILE) || defined(LAB_TEST_VISUAL_PROFILE)
constexpr bool visual_profile=true;
#else
constexpr bool visual_profile=false;
#endif
constexpr int warmup_frames = 24, sample_frames = 120;
enum class Scene { Wire, Polygon, Mandelbrot, Julia, Particles, Galaxy, Fire, Flow };
enum class Mode { CPU, FPGA };
enum class PolygonDemo { Cubes, Dancer, Robot, City };
struct Request {
    Scene scene = Scene::Wire;
    int load = 0;
    uint32_t frame = 0;
    PolygonDemo polygon_demo = PolygonDemo::Cubes;
    uint8_t fractal_scale = 1;
    bool fractal_live_motion = false;
    bool fractal_deep = false; // drawn by DeepZoom instead of a backend
    // Cubes without the faces turned away. A few pixels per picture differ along the edges, where
    // the near and the far face have the same depth: live pictures only, never BENCH.
    bool near_faces_only = false;
    // Looks of the city and the stage demos, any of the bits below: live pictures only, so BENCH
    // keeps its scenes. All of them are ordinary flat triangles: nothing new for the FPGA.
    // shadows and moving_light: dancer and robot. fog: city. The last two are part of the scenes.
    uint8_t effects = 0;
    static constexpr uint8_t shadows=1,moving_light=2,without_fog=4,without_reflections=8;
    // Eighths of a pose past frame, for city, dancer and robot: live pictures only, so that more
    // than 30 pictures a second also show more than 30 poses.
    uint8_t part = 0;
};
inline bool fractal_request_valid(const Request &r) {
    return (r.fractal_scale==1 || r.fractal_scale==2 || r.fractal_scale==4) &&
        (r.fractal_scale==1 || r.scene==Scene::Mandelbrot || r.scene==Scene::Julia) &&
        (!r.fractal_live_motion || r.scene==Scene::Mandelbrot || r.scene==Scene::Julia);
}
inline unsigned fractal_source_width(const Request &r) {return fractal_request_valid(r)?(unsigned(width)+r.fractal_scale-1)/r.fractal_scale:0;}
inline unsigned fractal_source_height(const Request &r) {return fractal_request_valid(r)?(unsigned(height)+r.fractal_scale-1)/r.fractal_scale:0;}
struct Target { uint16_t *color; uint16_t *depth; };
struct Work { bool actualfractal_live_motion=false; uint32_t actualfractal_source_width=0,actualfractal_source_height=0,actualfractal_scale=0; uint32_t strip_lists=0,strip_replies=0,strip_list_bytes=0,strip_reply_bytes=0,strip_device_cycles=0;uint64_t strip_link_us=0;bool polygon_queue_used=false; uint32_t polygon_queue_requested_capacity=0; dma_activity::Counts dma_activity; bool tile_bins_used=false; uint32_t tile_bin_tiles=0,tile_bin_references=0,tile_bin_requested_peak_bytes=0,tile_bin_retained_bytes=0,tile_bin_heap_peak_bytes=0; int64_t tile_bin_prepare_us=0; uint32_t known_clear_tiles=0,known_clear_pixels=0; uint64_t known_clear_saved_framed_bytes=0; uint32_t tile_read_count=0; uint64_t tx_phase_timer_calls=0,tx_phase_us[8]{},dma_phase_us[9]{},dma_read_count=0,dma_allocation_count=0; uint32_t vertices = 0, lines = 0, triangles = 0, iterations = 0; uint64_t device_cycles=0; uint32_t device_clock_hz=0; bool device_timing_available=false; int64_t tx_us=0,ready_wait_us=0,rx_us=0,turnaround_us=0; bool transport_timing_available=false; bool host_prefill_skipped=false; uint64_t host_prefill_skipped_bytes=0; int64_t dma_internal_flush_us=0,host_yield_us=0,host_prepare_us=0,host_assembly_us=0,codec_us=0; uint32_t host_yield_count=0,sync_prefix_bytes=0; bool model_used=false; uint32_t model_instances=0,model_load_count=0,model_pose_count=0,model_draw_count=0,model_drawn_triangles=0,model_skipped_triangles=0,model_tiles_without_instance=0; int64_t model_load_us=0,model_pose_us=0,model_draw_us=0; };
inline double device_time_ms(const Work &work) { return work.device_clock_hz?double(work.device_cycles)*1000.0/work.device_clock_hz:0.0; }
const char *name(Scene scene);
const char *load_name(int load);
// A backend returns only after the completed RGB565 frame is available in target.
// FPGA implementations must include command submission, waits and readback here.
class Backend {
public:
    virtual ~Backend() = default;
    virtual Mode mode() const = 0;
    virtual bool available(Scene scene) const = 0;
    virtual bool render(const Request &, Target, Work &) = 0;
};
class Cpu final : public Backend {
public:
    Cpu();
    ~Cpu() override;
    Mode mode() const override { return Mode::CPU; }
    bool available(Scene) const override { return true; }
    bool render(const Request &, Target, Work &) override;
};
// CpuInteger draws triangles with fast_raster.hpp instead of the reference: the same pixels, but
// Target::depth is left alone. both: runs work on two cores; scratch: memory for one of them.
constexpr size_t fast_raster_bytes(int band_rows) {return size_t(band_rows)*width*4;}
struct FastCpu {
    bool on=false;
    void (*both)(void (*work)(void *context,int core),void *context)=nullptr;
    uint16_t *(*scratch)(int core,int &band_rows)=nullptr;
};
inline FastCpu fast_cpu;
class CpuInteger final : public Backend {
    struct Scene2dState;
    std::unique_ptr<Scene2dState> scene2d_;
public:
    CpuInteger();
    ~CpuInteger() override;
    Mode mode() const override { return Mode::CPU; }
    bool available(Scene scene) const override;
    bool render(const Request &, Target, Work &) override;
};
// Where the application core spends a live strip frame (microseconds).
struct HostTimes { uint32_t mesh=0,list=0,show=0,wait=0,solve=0,strips=0; };
inline HostTimes host_times;
struct GpuTriangle;
class Fpga final : public Backend {
public:
    Mode mode() const override { return Mode::FPGA; }
#if defined(ESP_PLATFORM) || defined(LAB_TEST_FPGA)
    bool available(Scene) const override;
    bool render(const Request &, Target, Work &) override;
    void set_cancel(bool (*callback)(void *),void *context) { cancel_=callback;context_=context; }
    // Strip transport only: called once per frame when every list is queued, while the
    // other core still talks to the device. The caller shows the previous frame there and
    // prepares the next mesh, which render() uses when the request is the same.
    void set_while_linked(void (*callback)(void *),void *context) { while_linked_=callback;while_linked_context_=context; }
    bool prepare(const Request &);
    // Within the callback, after prepare(): sends the lists of that picture behind those on the wire.
    // Its strips go to color; the next render() must be for it, or it is dropped.
    bool send_ahead(uint16_t *color);
    bool sent_ahead() const;
    void drop_ahead(); // waits until the link is idle
private:
    bool take_prepared(const Request &,std::vector<GpuTriangle> &,Work &);
    void (*while_linked_)(void *)=nullptr;
    void *while_linked_context_=nullptr;
    std::vector<GpuTriangle> prepared_;
    Request prepared_request_;
    Work prepared_work_;
    bool prepared_ok_=false,prepared_sorted_=false;
    bool (*cancel_)(void *)=nullptr;
    void *context_=nullptr;
#else
    bool available(Scene) const override { return false; }
    bool render(const Request &, Target, Work &) override { return false; }
#endif
};
struct Result {
    bool valid = false;
    double render_ms = 0, p95_ms = 0, pipeline_ms = 0, fps = 0;
    uint32_t frames = 0;
};
class Samples {
    std::array<double, sample_frames> render_{};
    double pipeline_sum_ = 0;
    size_t count_ = 0;
public:
    void clear();
    void add(double render_ms, double pipeline_ms);
    size_t size() const { return count_; }
    Result finish() const;
};
uint32_t checksum(const uint16_t *pixels);
} // namespace lab
