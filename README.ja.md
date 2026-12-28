# Tab5 FPGA GPU

M5Stack Tab5 のための自作の GPU です。Tang Primer 20K（Gowin GW2A-18）の上で動きます。
Tab5 は形の座標計算と画面の表示を受け持ち、画素を塗る仕事を FPGA に渡します。

[紹介ページ](https://airpocket-soundman.github.io/tab5-fpga-carrier-spark/) · [English](README.md) · [中文](README.zh.md)

## 中身

| フォルダ | 内容 |
|---|---|
| `fpga/` | GPU の回路（Verilog）、ピンと時間の制約、組み立ての台本 |
| `firmware/` | Tab5 のアプリ（ESP-IDF 5.5.2） |
| `hardware/r5m/` | つなぐ基板 r5m の EasyEDA Pro プロジェクト、ガーバー、部品表、部品の座標 |
| `docs/` | 紹介ページ |
| `hardware/full/`、`hardware/lite-a/`、`simulation/` | 以前の基板 r4 の記録。[README.r4.ja.md](README.r4.ja.md) を見てください |

## 結果

実機1台、640×360、負荷は中、各8秒です。CPU は、整数で計算する版と小数で計算する版の速い方です。

| デモ | CPU だけ（FPS） | FPGA を併用（FPS） |
|---|---:|---:|
| 街 | 17.1 | 43.0 |
| ロボット | 25.9 | 55.4 |
| ダンサー | 25.2 | 53.4 |
| 流体 | 17.8 | 34.0 |
| 立方体 | 42.3 | 66.7 |
| ワイヤーフレーム | 47.6 | 69.9 |
| ジュリア集合 | 3.5 | 9.1 |
| マンデルブロ集合 | 2.2 | 5.5 |

## しくみ

- 画面を高さ32画素の帯に分けて描きます。
- Tab5 が帯ごとに描画の命令を送り、FPGA は受け取りながら描き始めます。
- FPGA は画素ごとに前後を判定し、描き終えた帯を圧縮して返します。
- フラクタルの2つのデモは専用の回路を使います。ほかの6つは、三角形、線、四角形の共通の命令で描きます。
- 通信は8ビットの並列で、送信 40 MHz、受信 32 MHz です。命令と返事には CRC が付きます。

## 基板

M5Stack Tab5、Tang Primer 20K Core、`hardware/r5m/` の基板が要ります。

r5m はまだ製作していません。動いている実物は1つ前の版で、スイッチ SW4 の配線を手で直してあります。r5m には、同じスイッチの配線の修正が入っています。新しく作った基板は、電源を入れる前に、SW4 の各位置で足の導通を測ってください。

SW4、JP1、JP3 を切り替えるときは、12 V と USB を両方抜いてください。

## 組み立てと動かし方

### FPGA

1. `fpga/` で `gw_sh build.tcl` を実行します（Gowin EDA V1.9.11.03 Education を使いました）。書き込み用のファイルは `impl/pnr/` にできます。
2. SW4 を RUN、JP1 と JP3 を 1-2 にして、12 V と USB をつなぎます。
3. Gowin Programmer で FPGA の SRAM に書き込みます。電源を切ると消えます。

### Tab5

```
cd firmware
cp sdkconfig.release sdkconfig
idf.py -DEXTRA_COMPONENT_DIRS="$PWD/third_party/esp_driver_parlio" build
idf.py -p <ポート> flash
```

Windows で組み立てるときは、`idf-component-manager` の 2.4.5 以降が必要です。

先に FPGA へ書き込み、そのあと Tab5 を再起動します。

## ライセンス

自作の部分は [MIT License](LICENSE) です。ほかの人が書いた2つの部分は、元のライセンスのままです。[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) を見てください。
