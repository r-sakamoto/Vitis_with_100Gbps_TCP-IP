# TOE RTL simulation environment (xsim)

HLS合成済みの `toe_top`(64bit / 10G / RX_DDR_BYPASS=1 / TCP_NODELAY=1 /
WINDOW_SCALE=1 / MSS=1460 / MAX_SESSIONS=1000)を Vivado xsim でRTLシミュレーション
する環境。実機(`kernel/network_krnl/src/hdl/tcp_stack.sv`)と同じ外部環境を
SystemVerilogでモデル化している:

| TBコンポーネント | 実機での対応物 |
|---|---|
| session lookup CAM モデル (96/120/144/152bit AXIS) | `hash_table_ip` (cuckoo hash) |
| TXバッファメモリモデル (mmCmd/data/status) | `axi_datamover` + DDR |
| RXバイパスFIFO (word count フィードバック) | `axis_data_fifo_64_d1024` |
| アプリBFM (listen/open/close/read/send) | user kernel |
| TCPピアモデル (IPv4+TCPパケット生成/解析/チェックサム検証) | 対向ホスト(Linux等) |

## 使い方

```bash
# 前提: RTLが未生成なら先に  ../../build_toe_10g.sh  を実行
cd sim/toe_rtl
./run_sim.sh                  # 全テスト実行
./run_sim.sh passive_open     # 単一テスト
DUMP=1 ./run_sim.sh active_open   # VCD波形付き (run/tb_toe_top.vcd)
```

### RX_DDR_BYPASS=0 構成のテスト

RXペイロードをDDR(メモリモデル)経由にした構成。単一ギャップのOOOバッファ
リングが有効になる。TBは `-d NO_RX_BYPASS` で自動的にポート構成・RXメモリ
モデル・OOOテスト期待値を切り替える:

```bash
../../build_toe_10g_nobypass.sh              # build10g_nb/ にRTL合成
NO_RX_BYPASS=1 ./run_sim.sh                  # 全テスト (作業dir: run_nb/)
# RTO再送テスト(タイマ短縮×bypass=0):
../../build_toe_10g_nobypass.sh buildsim_nb 1000
NO_RX_BYPASS=1 WORK_TAG=_nb_sim \
  RTL_DIR=$PWD/../../buildsim_nb/hls/toe/toe_prj/solution1/syn/verilog \
  ./run_sim.sh rto_retransmit
```

bypass=0でのOOO動作(TBで検証済み): OOOセグメントはDDRにバッファされ
dup ACKのみ送出(アプリ通知なし。内部の長さ0通知はrxAppNotificationDelayerが
ステータス整合のため消費し、アプリには転送されない)。ギャップが充填されると
結合された全長の通知が一度に届く。保持できるギャップは1つだけで、2つ目の
穴になるセグメントはドロップされる。

ログは `run/xsim_<test>.log`。パケットの送受信は
`NET->DUT:` / `DUT->NET:` 行としてtcpdump風に出力される。

### IP 層を含めた 64bit スタック全体のテスト (`IPSTACK=1`)

`toe_top` とテストベンチの間に 64bit の `ip_handler` / `arp_server_subnet` / `mac_ip_encode` / `icmp_server` / `ipv4` / `udp` を
入れ、network_krnl と同じつなぎ方 (ICMP・UDP・TOE を 3:1 で `mac_ip_encode` へ) で全テストを実行する (`tb_ipstack.svh`)。

```sh
# 前提: IP 層のコアを 64bit でビルドしておく (既定の場所は ../../buildip64/hls、IP_HLS_DIR で変更)
IPSTACK=1 ./run_sim.sh                       # 全テスト (作業dir: run<WORK_TAG>_ips/)
IPSTACK=1 NO_RX_BYPASS=1 ./run_sim.sh        # bypass=0
IPSTACK=1 NO_BG=1 ./run_sim.sh passive_open  # 背景トラフィックなし
```

- テスト本体は変更なし。テストベンチが出す IP パケットを Ethernet フレーム (60 バイトまでパディング) に包んでスタックに入れ、
  スタックが出すフレームから Ethernet ヘッダを外してテストに渡す。宛先 / 送信元 MAC と IP ヘッダチェックサムは全フレームで確認する
- スタックが出す ARP 要求にはテストベンチが応答する。各テストの最初のパケットは ARP 解決待ちで保留されてから出る
- 背景トラフィック: 2500 サイクルごとに別ホスト (10.0.0.200) から ping と UDP 受信パケットを入れ、アプリ側から UDP を送信する。
  エコー応答・UDP 受信・UDP 送信の全数と内容を照合し、テスト終了時に不足があれば FAIL

## テスト一覧

| テスト | 構成 | 内容 |
|---|---|---|
| `passive_open` | 両方 | listen → 3WHS → データ受信+app読出し+ACK確認 → 相手FINクローズ |
| `active_open` | 両方 | appからopen → SYN送出(MSS/WSオプション検証) → 3WHS → appデータ送信 → appクローズ(FIN) |
| `rx_out_of_order` | 両方 | OOOセグメント: bypass=1はドロップ+dup ACK、bypass=0は単一ギャップバッファリング |
| `fast_retransmit` | 両方 | 3 dup ACKでfast retransmit (go-back-N) のseq正当性 |
| `rst_handling` | 両方 | 非listenポート→RST応答、確立済セッションへのRST→appへclose通知 |
| `zero_window` | 両方 | 相手win=0→app送信拒否、win更新後に再開 |
| `port_release` | 両方 | B1回帰: セッション解体でエフェメラルポートがfreePortTableに返却(BRAM白箱プローブ) |
| `opt_parser_robust` | 両方 | B5回帰: 不正/特殊オプション列(len=0、未知kind、WS=15)でも確立・転送可能 |
| `buffer_wrap` | 両方 | B4回帰: 256KBバッファwrap/64KB境界をまたぐRX書込・app読出・再送読出のデータ整合 |
| `window_update` | 両方 | 窓がバッファの半分より広い間は、appが読んでも単独のwindow update ACKを出さず、次のデータのACKが広がった窓を運ぶ。バッファの半分を超えて未読が溜まった後にappが読むと、自発的にwindow update ACKが出る(後半はRX_DDR_BYPASS=0のみ) |
| `rx_ooo_overlap` | bypass=0 | B6回帰: ギャップ充填と重複する再送でもストールせず結合通知 |
| `seq_window_check` | bypass=0 | F2回帰: ウィンドウ外セグメント排除(バッファ別名書込み防止)+2^32 wrapまたぎOOO再構成 |
| `sack_rx_gen` | bypass=0 | S1回帰: SACK-Permitted交渉とdup ACK上の単一SACKブロック生成/拡大/消滅 |
| `sack_selective_rtx` | 両方 | S2回帰: peer SACK範囲を再送しない選択的再送(先頭欠落=1000Bのみ、中間穴=前後2領域のみ) |
| `half_close` | 両方 | N1回帰: 相手FIN後のCLOSE_WAIT送信継続→app closeでFIN→解放、およびFIN_WAIT_2でのデータ受信 |
| `pure_fin_close` | 両方 | F3回帰: ACKビットなしFINでもクローズ処理が走る |
| `mss_option` | 両方 | F4回帰: 相手SYNのMSS(536)が再送セグメントサイズを制限する |
| `tx_segmentation` | 両方 | P1回帰: MSS超過のapp書込み(1400B)が536B単位で分割送信され、直後のバイパス送信も正常 |
| `tx_seg_wr_latency` | 両方 | `tx_segmentation` を、TX バッファへの書込みが 3000 サイクル遅れて反映される（status もその後）メモリモデルで。分割送信の読み出しが書込みの完了を待つこと |
| `soft_reset` | 両方 | セッションを確立したままリセットし、聞いていたポートへの SYN に RST、同じ 4 タプルの新しい接続の 3WHS と双方向のデータを確認。リセット後に全表を消すこと（パッチ 0004。各試験はリセット後 34000 サイクル待つ） |
| `tx_space` | 両方 | TX の送信可能量の通知（パッチ 0005）。接続時の init 通知（ackd = ISS + 1）、ハンドシェイクの ACK での最初の窓（初期輻輳窓 14600）、データの ACK で相手の窓（250 << 2 = 1000）、窓 0 の通知と書込みの拒否、窓が開いた後の書込み |
| `rx_tcp_options` | 両方 | TCP オプション 0〜10 語（32bit 語）× ペイロード 1〜1400 バイトのデータセグメント 88 個を受信し、通知の長さと内容を照合。オプションがバス幅の倍数（64bit では偶数語）のときにペイロードの先頭 1 語が落ちる不具合の回帰 |
| `tx_mem_rate` | 両方 | MSS を超える書込み（4096 バイト × 12）を続けて送り、TX バッファの読み出しデータが重複コピーの読み捨てを待たないこと（待ちサイクル < 読んだ語数の 1/4）。続けて MSS の上下を混ぜた 16 回の書込みで、送信ストリームの順序と内容を照合 |
| `rx_notif_stall` | 両方 | 通知を受け取らないまま 48 セグメントを受信させ、TOE 内の通知 FIFO が満杯で受信が止まった状態でも read request が受理されデータが出ること。通知の受け取りを再開すると全データが通知・読み出しできること |
| `rx_serial_app` | 両方 | 「通知 1 つ → read request → 受理後に次の通知」と直列に動くアプリで 120 セグメント (175 KB) を連続受信し、全要求が受理されデータが一致すること |
| `session_insert_fail` | 両方 | セッションテーブル (CAM モデル) が挿入を拒否したとき、SYN に応答しない・アプリの open が失敗で返り SYN を出さない・セッション数が増えないこと。拒否をやめると同じ相手ポートから接続でき、セッション数が 1 になること |
| `fast_recovery` | 両方 | P3回帰: cwnd軌跡(IW10+16060→17520→回復entry 9280→膨張10740→収縮4900)をtx_sar BRAMプローブで検証 |
| `rto_retransmit` | 両方 | RTO再送(同一seq)。**タイマ短縮ビルド専用** |
| `fin_retransmit` | 両方 | B7回帰: FINのRTO再送でファントムデータが出ない。**タイマ短縮ビルド専用** |
| `adaptive_rto` | 両方 | P2回帰: RTTサンプル後にRTOが初期1s→RTO_MIN(250ms)へ収束し指数バックオフする。**タイマ短縮ビルド専用** |

### 複数インターフェース

DUTには4つのローカルIP(10.0.0.2 / 10.0.0.3 / 10.0.0.4 / 192.168.5.77)を与えている。
`IFID=<0..3>` を付けると、全テストをそのインターフェースのアドレス上で実行する
(notification・rxメタ・open応答の sessionID[15:14] と送信元IPも検査する)。

```bash
IFID=2 ./run_sim.sh                 # 全テストをインターフェース2で
./run_sim.sh multi_if               # 4インターフェース同時のテスト
```

`multi_if`: 同じ相手IP/相手ポート/自ポートの接続を4インターフェースに1本ずつ張り、
別セッションになること、各出力のインターフェースID、送信元IP、能動オープンの `ifId` を確認する。
`multi_if_ooo`: 4インターフェースの接続に順序入替セグメントを交互に流す(先に全インターフェースへ
後半セグメント、その後別の順で穴埋め)。bypass=0はセッションごとにバッファされ穴埋めで結合通知、
bypass=1はドロップ+dup ACK→再送で受理。他インターフェースのデータが混ざらないことを確認する。
`multi_if_listen`: listen がインターフェースごとであること。ポートを1インターフェースずつ開け、
各段階で開けたインターフェースだけが接続を受け付け、他はRSTを返すこと、解除も個別であることを確認する。
既存テストの `app_listen` は試験対象インターフェース(`IFID`)で listen する。
仕様は [docs/multi_interface.md](../../docs/multi_interface.md)。

## タイマについての注意(タイマ短縮ビルド)

RTL(合成時)のタイマ定数は実時間スケール(RTO初回1秒 ≒ 1.56億サイクル)のため、
RTO再送・persistプローブ・TIME_WAIT解放は通常ビルドでは実用時間で観測できない。
このため `TCP_STACK_SIM_TIMER_SCALE`(cmakeオプション、`toe_internals.hpp`の
`TIME_*`を割る係数、デフォルト1)を追加した。タイマ短縮RTLの生成と実行:

```bash
../../build_toe_10g_sim.sh          # buildsim/ に timer_scale=1000 のRTLを合成
WORK_TAG=_sim RTL_DIR=$PWD/../../buildsim/hls/toe/toe_prj/solution1/syn/verilog \
    ./run_sim.sh rto_retransmit
```

ハードウェア用ビルド(build10g等)ではこのオプションを必ず1のままにすること。

## 既知の制約(TBが前提とするDUT仕様)

- RX_DDR_BYPASS=1 のため、順序入替(OOO)セグメントはDUT側でドロップされる
- TCP_NODELAY=1 のため、appの1書き込み=1セグメント(MSS分割なし)
- app送信はtxMeta→txRsp(空き確認)→データの順で行う必要がある
