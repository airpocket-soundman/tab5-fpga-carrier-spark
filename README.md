# Tab5 FPGA GPU

A homemade GPU for the M5Stack Tab5, running on a Tang Primer 20K FPGA (Gowin GW2A-18).
The Tab5 calculates the shapes and updates the screen. The FPGA fills the pixels.

[Project page](https://airpocket-soundman.github.io/tab5-fpga-carrier-spark/) · [日本語](README.ja.md) · [中文](README.zh.md)

## What is here

| Folder | Contents |
|---|---|
| `fpga/` | GPU circuits (Verilog), pin and timing constraints, build script |
| `firmware/` | Tab5 application (ESP-IDF 5.5.2) |
| `hardware/r5m/` | Carrier board, revision r5m: EasyEDA Pro project, Gerber files, parts list, placement file |
| `docs/` | The project page |
| `hardware/full/`, `hardware/lite-a/`, `simulation/` | Records of the earlier r4 boards. See [README.r4.md](README.r4.md) |

## Results

One real unit, 640 × 360, medium load, 8 seconds per demo. The CPU figure is the faster of an integer version and a floating-point version.

| Demo | CPU only (FPS) | With FPGA (FPS) |
|---|---:|---:|
| City | 17.1 | 43.0 |
| Robot | 25.9 | 55.4 |
| Dancer | 25.2 | 53.4 |
| Fluid | 17.8 | 34.0 |
| Cubes | 42.3 | 66.7 |
| Wireframe | 47.6 | 69.9 |
| Julia set | 3.5 | 9.1 |
| Mandelbrot set | 2.2 | 5.5 |

## How it works

- The screen is drawn in strips 32 pixels high.
- The Tab5 sends a list of drawing commands for each strip. The FPGA starts drawing while the list is still arriving.
- The FPGA tests depth on every pixel, then compresses the finished strip and sends it back.
- The two fractal demos use a dedicated circuit. The other six use shared commands for triangles, lines and rectangles.
- The link is 8-bit parallel, 40 MHz to the FPGA and 32 MHz back. Every list and reply carries a CRC.

## Hardware

You need an M5Stack Tab5, a Tang Primer 20K Core and the carrier board in `hardware/r5m/`.

Revision r5m has not been manufactured yet. The working unit is the previous revision, with the wiring of switch SW4 corrected by hand. Revision r5m includes a fix for the same switch. Before you power a new board, check the contacts of SW4 with a meter in each position.

Remove both 12 V and USB before you move SW4, JP1 or JP3.

## Build and run

### FPGA

1. Open a terminal in `fpga/` and run `gw_sh build.tcl` (Gowin EDA V1.9.11.03 Education was used). The bitstream appears under `impl/pnr/`.
2. Set SW4 to RUN, and JP1 and JP3 to 1-2. Connect 12 V and USB.
3. Write the bitstream to the SRAM of the FPGA with Gowin Programmer. It is lost when the power goes off.

### Tab5

```
cd firmware
cp sdkconfig.release sdkconfig
idf.py -DEXTRA_COMPONENT_DIRS="$PWD/third_party/esp_driver_parlio" build
idf.py -p <port> flash
```

Building on Windows needs `idf-component-manager` 2.4.5 or later.

Load the FPGA first, then restart the Tab5.

## License

Original work in this repository is under the [MIT License](LICENSE). Two parts were written by others and keep their own licenses. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
