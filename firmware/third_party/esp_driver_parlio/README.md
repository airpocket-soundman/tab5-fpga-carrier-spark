# Project-local ESP-IDF PARLIO component

Copied from ESP-IDF v5.5.2 at `30aaf64524299d3bde422ca9a2848090d1bc5d0f`. Apache-2.0 license and upstream SPDX notices are retained. `UPSTREAM.json` records original and vendored hashes.

The only source change resets `rx_unit->dma_chan` before each of the three RX GDMA start sites when `free_clk` is true. At those sites the PARLIO RX clock has already been gated off. `gdma_reset()` clears this owned channel's FIFO/FSM while retaining its peripheral connection; other DMA channels are untouched. The normal non-free-clock path is unchanged.

This is a controlled experimental fix for stale previous-frame data observed on repeated finite ESP32-P4 RX captures. Physical verification is recorded separately; copying or compiling this component is not a successful hardware test.

The global ESP-IDF checkout is unchanged. Enable this copy only with explicit `EXTRA_COMPONENT_DIRS=<absolute path to this directory>`. This directory is outside the automatically discovered `components/` directory.

Cached-context RX clears pending interrupts only for its allocated AXI RX channel, using IDs cached from the public GDMA API. Only the owned RX interrupt mask is saved/disabled across reset, descriptor mount and start, then restored. Cache maintenance stays outside the brief CPU critical sections. The project-local ownership query checks actual group RX/TX allocations under its lock. The application serializes allocation/reset and refuses global APB reset if any other unit exists. This remains an experimental RX-only path.

Cumulative project-local activity instrumentation counts actual driver GDMA reset/start, descriptor mount/done, EOF, startup resets, requested cache synchronization bytes and explicit copies. It does not alter transfer control flow.
