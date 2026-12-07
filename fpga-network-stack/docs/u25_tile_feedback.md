# U25 シェル / RISC-V tile 環境からのフィードバック取り込み

別作業(U25 向けシェル、RISC-V tile + TOE)で見つかった TOE / IP 層の不具合修正を取り込んだ。
対象は 10G/64bit 構成で、RX_DDR_BYPASS=0/1 の両方。

## 取り込んだ修正

| # | 対象 | 内容 | テスト (`sim/toe_rtl`) |
|---|---|---|---|
| 1 | rx_engine (bypass=0) | 順序外セグメントの穴が埋まって一度に 64KiB を超えるデータが読めるようになったとき、notification の length (16bit) があふれていた。64KiB 未満の notification に分割して通知する | `big_gap_fill` |
| 2 | tx_app_stream_if / tx_engine | 複数セグメントにまたがるアプリ書き込みで、TX バッファへの書き込み完了前に tx_engine が読み出すことがあった。書き込み完了を待ってから送信する | `tx_seg_wr_latency` |
| 3 | 全 BRAM テーブル / hash_table | リセット後に BRAM のテーブル(セッション状態、SAR、ポート、タイマ、cuckoo テーブル等)を消去する。リセットだけでは BRAM の内容が残り、ソフトリセット後に古いセッションが残っていた | `soft_reset` |
| 4 | tx_engine | 高速再送のあとに FIN を正しいシーケンス番号で再生成する | `fin_retransmit` |
| 5 | tx_sar_table | RTO 発生時に NewReno の回復状態に入る(RTO 後の重複 ACK で誤って高速再送しない) | `rto_retransmit` ほか |
| 6 | rx_app_stream_if / rx_sar_table | ウィンドウ更新 ACK は、空きウィンドウがバッファの半分を下回っていた場合だけ送る | `window_update`, `sws_avoidance` |
| 7 | tx_engine | IP ヘッダに DF ビットを立てる | - |
| 8 | tx_engine | PSH は、1セグメントに収まる書き込みが 64KB のシーケンス境界をまたぐ場合だけ立てる | `tx_segmentation` |
| 9 | iperf_client | メタ転送に FIFO を追加、notification の取りこぼし対策、`config_rtl -reset all` | (このツリーの cmake には含まれずビルド対象外) |
| 10 | icmp_server | `packageBuffer1` の深さ 64 → 256 (大きな ping の取りこぼし対策) | HLS 合成のみ |

## 動作の変更点

- **リセット後の消去時間**: リセット解除から 32768 サイクル(6.4ns で約 210µs)はテーブル消去中で、
  その間 TOE は要求もパケットも処理しない(入力はバックプレッシャで待たされる)。
  テストベンチはリセット後 34000 サイクル待つ。HLS は `config_rtl -reset state`。
- **ウィンドウ更新 ACK**: アプリが読み出しても、空きウィンドウがバッファの半分以上あった場合は
  単独のウィンドウ更新 ACK を出さない(次のデータ ACK に新しいウィンドウが載る)。
- **PSH**: 1セグメントの書き込みごとに PSH を立てる動作はなくなった。
- **DF**: 送信する全 TCP パケットに DF が立つ。経路 MTU 探索(ICMP need-frag の処理)は実装していない。

## テスト結果

RTL シミュレーション (xsim, `sim/toe_rtl/run_sim.sh`)。

| 構成 | 全回帰 | タイマ系 (タイマ短縮ビルド) |
|---|---|---|
| RX_DDR_BYPASS=1 | 36/36 PASS | 13/13 PASS |
| RX_DDR_BYPASS=0 | 41/41 PASS | 13/13 PASS (`rt_abort` と `keepalive` は1本に約10時間かかる) |

## リソースとタイミング

toe_top 単体を Vivado 2022.1 で out-of-context 合成・配置配線 (xcvc1902-vsvd1760-2MP-e-S, 6.4ns, 1シード)。

| | bypass=1 取り込み前 | bypass=1 取り込み後 | bypass=0 取り込み前 | bypass=0 取り込み後 |
|---|---|---|---|---|
| WNS (ns) | +0.756 | +0.809 | +0.730 | +0.481 |
| WHS (ns) | +0.018 | +0.011 | +0.022 | +0.016 |
| CLB LUT | 24,817 | 26,327 | 27,777 | 29,380 |
| CLB レジスタ | 35,865 | 36,620 | 38,689 | 39,671 |
| RAMB36 / RAMB18 | 58 / 38 | 58 / 38 | 58 / 38 | 58 / 38 |

LUT は約 +6%、レジスタは約 +2〜2.5%(主にリセット後のテーブル消去)。BRAM は増えない。
どちらもタイミングを満たす。WNS の差は配置配線のばらつきの範囲とみられる(複数シードでは未確認)。

## 送信クレジット用の TX space 通知ポート

アプリ側で送信クレジットを管理できるよう、セッションの送信可能量を通知する出力ポートを追加した
(tile のパッチ 0005。1セッションの空きなしが他セッションの送信を止める問題への対策)。

`toe_top` の `m_axis_tx_space` (AXI4-Stream, TDATA 88bit):

| ビット | フィールド | 内容 |
|---|---|---|
| `[15:0]` | sessionID | セッションID |
| `[47:16]` | ackd | 相手が ACK 済みの次のバイト位置 (TX バッファ位置、下位 `WINDOW_BITS` が有効)。init=1 のときはアプリが最初に書く位置 (ISS+1) |
| `[79:48]` | window | min(輻輳ウィンドウ, 相手の受信ウィンドウ)。`ackd + window` を超える書き込みは拒否される |
| `[80]` | init | 1 = 接続確立時の初期通知 |

- 接続確立時に1回 (init=1)、以後は rx_engine が ACK を処理するたびに出る。
  受動オープンでは init の前に、SYN 受信時の通知 (ackd=0, init=0) が1つ出る
- 取りこぼしあり: アプリが受け取らないと捨てられる (TOE 内の FIFO は8段)。各通知は単独で完結した値なので、最新の1つがあればよい
- TREADY を 0 にしても TOE の他の動作は止まらない
- `network_krnl` (`tcp_stack.sv`) はこのポートを使わず、TREADY=1 で読み捨てている。ユーザカーネルには出していない
- テスト: `sim/toe_rtl` の `tx_space`。全回帰は RX_DDR_BYPASS=1 が 37/37、0 が 42/42 PASS。
  タイマ系 (タイマ短縮ビルド) はこの変更では再実行していない

追加後のリソースとタイミング (条件は上の表と同じ):

| | bypass=1 | bypass=0 |
|---|---|---|
| WNS / WHS (ns) | +0.826 / +0.017 | +0.611 / +0.013 |
| CLB LUT | 26,589 | 29,481 |
| CLB レジスタ | 36,873 | 40,019 |
| RAMB36 / RAMB18 | 58 / 38 | 58 / 38 |

## 未対応・未確認

- ARP 層 (ARP 未解決時に最初の SYN が落ちる件、ソフトリセット後に ARP に応答しなくなることがある件) は `docs/arp_fixes.md` で対応
- iperf_client はこのツリーではビルドしていない
- 実機では未確認(シミュレーションと OOC 配置配線のみ)
