# r5l（USB-JTAG搭載、SW4信号専用＋PMOSロードスイッチ）— PoC・途中成果

2026-11-07。**実機未検証。リリースではありません。** 応募版の r4（`../full/`、`../lite-a/`）とは別の、開発中の版です。r4のファイルは変更していません。

KiCad の設計（正本）は、キャリアリポジトリ `airpocket-soundman/tab5-tang-primer20k-carrier` の `spark/usb-jtag-r5-loadsw/`（ブランチ `claude/r5-ovp-switch`）にあります。ここにあるのは、その EasyEDA Pro 版と、発注候補データです。

## 内容

| ファイル | 内容 |
|---|---|
| `spark-r5l-loadsw-kicad-import.epro2` | EasyEDA Pro のプロジェクト。**KiCad のr5lを、APIで取り込んだもの。EasyEDAで設計したネイティブ設計ではありません。** |
| `final-checks.json` | 書き出し時点のDRC結果（基板：違反0、回路図：致命的エラー76・警告219） |
| `gerbers.zip`、`jlc-bom.csv`、`jlc-cpl.csv`、`dnp.csv` | JLCPCB向けの発注候補データ（KiCadから生成。BOM 57行・145部品） |

## EasyEDA版の照合結果

- 基板：部品161、ビア386、ゾーン4、層4、ネット167が、KiCadと一致。パッドごとのネットの不一致は0。EasyEDA内の基板DRCは違反0（設計ルールをKiCadの最小値に揃えた後）。
- 回路図：実部品161が一致。**回路図DRCは、致命的エラー76・警告219が未解決**（部品とフットプリントの紐付け、LCSC部品番号の書き込みが未了）。
- 詳細・再現手順は、キャリアリポジトリの `spark/usb-jtag-r5-loadsw/easyeda/README.md`。

## この版の位置づけと制約

- r4から、SW4（スライドスイッチ）を信号専用にして、+5Vの電流をPMOS（AO3401A）のロードスイッチに通す変更をしている。JLCPCBの見積もりは、PCB 5枚＋実装2枚で約$170（送料別）。
- **過電圧ガードは、+5Vのピークを3.3V LDO（U3）の絶対最大6V以下に収める保護ではありません。** 誤使用の被害を小さくする保険にとどまります。電源・モード切替は、無電源で行ってください。
- USB D+／D−は、差動ペアとして並べていません（経路長の差は約8mm）。ハイスピード動作は未確認です。
- Core（Tang Primer 20K）は、R5とR9が実装され、R6とR13が実装されていない版が前提です（I/O電源の条件）。
- 発注・実機検証はしていません。Sparkの応募資格（100% EasyEDA設計）は、このEasyEDA版では満たしません。
