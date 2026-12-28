# Tab5 FPGA GPU

为 M5Stack Tab5 自制的 GPU，运行在 Tang Primer 20K（Gowin GW2A-18）上。
Tab5 计算图形的坐标并更新屏幕，FPGA 负责填充像素。

[项目页面（日文、英文）](https://airpocket-soundman.github.io/tab5-fpga-carrier-spark/) · [日本語](README.ja.md) · [English](README.md)

| 文件夹 | 内容 |
|---|---|
| `fpga/` | GPU 电路（Verilog）、引脚和时序约束、构建脚本 |
| `firmware/` | Tab5 应用（ESP-IDF 5.5.2） |
| `hardware/r5m/` | 载板 r5m：EasyEDA Pro 工程、Gerber、物料清单、贴片坐标 |
| `docs/` | 项目页面 |
| `hardware/full/`、`hardware/lite-a/`、`simulation/` | 早期 r4 载板的记录，见 [README.r4.zh.md](README.r4.zh.md) |

测试结果、使用方法和注意事项请看 [English](README.md) 或 [日本語](README.ja.md)。

r5m 尚未制造。实际运行的是上一版载板，其中一个开关的接线经过手工修改。r5m 已包含对同一开关的修正。

原创部分采用 [MIT License](LICENSE)，第三方部分见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
