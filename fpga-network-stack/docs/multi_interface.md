# 複数ローカルインターフェース (4 IP / 4 MAC)

1つのネットワークスタック(1つのTOEコア)で `NUM_INTERFACES = 4` 個のローカルアドレスを扱う。
コアを4つ並べるのではなく、セッションテーブル・エンジン・タイマ・バッファはすべて共有し、
「どのインターフェースのセッションか」だけをセッション検索キーに追加している。

- インターフェースID: 2bit (`IF_ID_BITS`, `hls/interfaces.hpp`)
- インターフェースごとに独立した IPv4 アドレスと MAC アドレスを持つ
- セッションID空間(`MAX_SESSIONS`)は全インターフェースで共有
- インターフェース0だけを使う場合の動作は従来の単一IPコアと同じ

## アドレス入力

各HLSモジュールのアドレス入力は、インターフェース i を `[32*i +: 32]` (IP) / `[48*i +: 48]` (MAC)
に詰めたベクタになった。各32/48bitのバイト順は従来の単一アドレス入力と同じ。

| モジュール | ポート | 幅 |
|---|---|---|
| `toe_top` | `myIpAddress` | 32 → 128 |
| `ip_handler` | `myIpAddress` | 32 → 128 |
| `arp_server_subnet` | `myIpAddress` / `myMacAddress` | 32 → 128 / 48 → 192 |
| `mac_ip_encode` | `myMacAddress` / `myIpAddress`(新規) | 48 → 192 / 128 |

4つの値に制約はなく、連続していなくてもよい(同じ値を2つ入れた場合は番号の小さい方が使われる)。

### network_krnl のデフォルトと変更方法

`network_stack.sv` は既定で「インターフェース0のアドレス + i」(IP・MACとも最終オクテットに加算)を
インターフェース i に割り当てる。インターフェース1〜3は制御レジスタで個別に上書きできる
(0のままなら既定値)。値は `ip_addr` と同じく `ap_start` で取り込まれる。

| オフセット | kernel引数 | 内容 |
|---|---|---|
| 0x10 | `ip_addr` | インターフェース0のIP (従来どおり) |
| 0x40 / 0x48 / 0x50 | `if1_ip_addr` / `if2_ip_addr` / `if3_ip_addr` | インターフェース1/2/3のIP (`ip_addr`と同じ形式) |
| 0x58, 0x60 | `if1_mac_lo`, `if1_mac_hi` | インターフェース1のMAC。aa:bb:cc:dd:ee:ff → lo=0xccddeeff, hi=0xaabb |
| 0x68, 0x70 | `if2_mac_lo`, `if2_mac_hi` | インターフェース2のMAC |
| 0x78, 0x80 | `if3_mac_lo`, `if3_mac_hi` | インターフェース3のMAC |

インターフェース0のMACは従来どおり `MAC_ADDRESS` パラメータ + `board_number`。
既定値を使う場合、ボード間でIP/MACが重ならないよう `ip_addr` と `board_number` は4つおきに割り当てること。

## アプリケーションインターフェース

16bitのセッションIDフィールドの上位2bitがインターフェースID、下位14bitがセッション番号。

```
sessionID[15:14] = interface ID,  sessionID[13:0] = session
```

| ストリーム | 方向 | インターフェースID |
|---|---|---|
| `notification` | 出力 | `sessionID[15:14]` にコアが設定 |
| `rxDataRspMeta` | 出力 | `[15:14]` にコアが設定 |
| `openConnRsp` | 出力 | `sessionID[15:14]` にコアが設定(失敗時も要求のインターフェース) |
| `listenPortReq` | 入力 | **新フィールド `ifId`**: TDATA 16 → 24bit, `[15:0]` port, `[17:16]` ifId。port の bit15 は従来どおり listen 解除 |
| `openConnReq` | 入力 | **新フィールド `ifId`**: TDATA 48 → 56bit, `[31:0]` IP, `[47:32]` port, `[49:48]` ifId |
| `rxDataReq` / `txDataReqMeta` / `closeConnReq` | 入力 | `[15:14]` に載せてもよい。コアは `[13:0]` だけを使う(検査はしない) |
| `txDataRsp` | 出力 | `txDataReqMeta` で渡された sessionID をそのまま返す |
| `txSpace` (`m_axis_tx_space`) | 出力 | `sessionID[15:14]` にコアが設定。送信クレジット用の通知で、内容は `docs/u25_tile_feedback.md` |

つまり出力で受け取った sessionID をそのまま入力に渡せばよく、下位14bitだけを渡しても動く。
受動オープンのセッションは、SYNの宛先IPで決まるインターフェースに属する。
listen はインターフェースごと: `listenPortReq` の `ifId` で指定したインターフェースのIP宛てのSYNだけを受け付ける。
複数のインターフェースで同じポートを listen するには、インターフェースごとに要求を出す(解除も同様)。
listen していないインターフェース宛てのSYNにはRSTを返す。

`network_krnl` のストリーム:

- `s_axis_tcp_open_connection`: 従来から64bitで、bit `[49:48]` がインターフェースID
- `s_axis_tcp_listen_port`: **16 → 32bit**。`[15:0]` port, `[17:16]` インターフェースID

上位を0にしているユーザカーネルはインターフェース0を使う(`kernel/user_krnl` の各カーネルは
listen ポートを32bitに変更済みで、インターフェース0で listen する)。

### listen の開始と解除

listen の開始と解除は同じストリーム(`s_axis_tcp_listen_port` 32bit / コアの `listenPortReq` 24bit)で行い、
どちらもインターフェースごとに独立している。

| ビット | 内容 |
|---|---|
| `[14:0]` | ポート番号 (0〜32767) |
| `[15]` | 0 = listen 開始、1 = listen 解除 |
| `[17:16]` | インターフェースID |
| `[31:18]` | 未使用 (`network_krnl` は下位24bitをコアに渡す) |

例: インターフェース2のポート80は、開始が `0x0002_0050`、解除が `0x0002_8050`。

- 応答は開始・解除とも `listenPortRsp` (`m_axis_tcp_port_status`) に1要求につき1つ返る
- 解除は指定したインターフェースのそのポートだけに効く。同じポートを他のインターフェースで listen していても、
  同じインターフェースの他のポートを listen していても影響しない
- 解除後、そのインターフェースのそのポート宛てのSYNは listen していない場合と同じ扱いになる(新規接続は受け付けず、RSTを返す)
- 確立済みのセッションは解除では切断されない。切断は従来どおり `closeConnReq` で行う
- 解除したポートは、開始の要求を出せば再び listen できる
- listen していないポートの解除、listen 済みのポートの開始も成功応答を返す

テスト: `sim/toe_rtl` の `multi_if_listen`(4インターフェースでポート80を開き、0と3だけ解除して1と2が開いたまま
であること、インターフェース2の別ポートに影響しないことを確認)と `listen_close`。RX_DDR_BYPASS=0/1 の両方でPASS。
`network_krnl` 経由の経路は構文チェックのみで、Vitis リンク・実機では未確認。

## セッション検索 (CAM / hash_table) インターフェース

検索キーが 64 → 66bit になった: `key = {ifId[1:0], theirPort, myPort, theirIp}`。

| ストリーム | 幅 | フィールド |
|---|---|---|
| `session_lup_req` | 96 → 104 | key[65:0], source[97:66] |
| `session_lup_rsp` | 120 | key[65:0], sessionID[81:66], hit[82], source[114:83] |
| `session_upd_req` | 144 → 152 | op[31:0], key[97:32], value[113:98], source[145:114] |
| `session_upd_rsp` | 152 | op[31:0], key[97:32], sessionID[113:98], success[114], source[146:115] |

`hash_table` は `KEY_SIZE = 66` で再生成する。`mac_ip_encode` → `arp_server_subnet` のARP検索要求は
`{ifId, ip}` の40bitになった(ARP要求をそのインターフェースのアドレスから送るため)。

## 実装

- `session_lookup_controller`: RXは宛先IPからインターフェースIDを求めてキーに入れる。
  逆引きテーブルはインターフェースIDを相手ポートと同じワードに持ち、TXの送信元IPを選ぶ
- `toe.cpp` の `ifIdTable`: セッション → インターフェースIDのLUTRAM。notification / rxDataRspMeta /
  openConnRsp を出口で1か所だけ書き換えるので、rx_engine・tx_engine・タイマ・SARテーブルは無変更
- `port_table`: listen テーブルはポートごとに1ワード(32768 エントリ × 4bit、bit i = インターフェース i で listen 中)。
  rx_engine は宛先IPを付けてポートを照会する。開始・解除は読み出し → 1bit 変更 → 書き戻しの2サイクル
- `ip_handler`: 4つのIPのどれか(またはブロードキャスト)宛てを受信
- `arp_server_subnet`: 4つのIPそれぞれにそのインターフェースのMACで応答。ARPテーブルは共有
- `mac_ip_encode`: 送信パケットの送信元IPからインターフェースを求め、そのMACを送信元MACにする

### リソースとタイミング

toe_top 単体を Vivado 2022.1 で out-of-context 合成・配置配線した結果
(xcvc1902-vsvd1760-2MP-e-S, 6.4ns, 10G/64bit, MAX_SESSIONS=1000, 1シード)。
単一IP・4インターフェースとも U25 / tile フィードバック(`docs/u25_tile_feedback.md`、TX space 通知ポートを含む)取り込み後。

| | 単一IP bypass=1 | 4IF bypass=1 | 単一IP bypass=0 | 4IF bypass=0 |
|---|---|---|---|---|
| WNS (ns) | +0.826 | +0.645 | +0.611 | +0.778 |
| WHS (ns) | +0.017 | +0.019 | +0.013 | +0.013 |
| CLB LUT | 26,589 | 26,925 (+1.3%) | 29,481 | 29,899 (+1.4%) |
| CLB レジスタ | 36,873 | 37,588 (+1.9%) | 40,019 | 40,451 (+1.1%) |
| RAMB36 / RAMB18 | 58 / 38 | 58 / 38 | 58 / 38 | 58 / 38 |

- BRAM は単一IPと同じ。以前の版は listen テーブルを 131072×1bit で持っており、HLS 見積りでは BRAM +1 だったが、
  配置配線後は RAMB36 が 82 個(+24)になっていた(このデバイスでは 32K×1bit の真のデュアルポートが RAMB36 8個、
  32K×4bit も同じ8個に収まる)。4bit ワードのテーブルにして解消した
- どの構成もタイミングを満たす。WNS の差は配置配線のばらつきの範囲とみられる(複数シードでは未確認)

## 制約

- エフェメラルポート、サブネットマスク、デフォルトゲートウェイは全インターフェース共通
- UDP / ICMP / ホストARP検索 (`arp` レジスタ) はインターフェース0のアドレスを使う
- 入力側の sessionID に載せたインターフェースIDは検査しない
- テスト: `sim/toe_rtl` の `multi_if` / `multi_if_ooo` / `multi_if_listen`、および全テストを `IFID=<n>` で任意のインターフェース上で実行可能
- U25 / tile フィードバック取り込み後の結果 (RX_DDR_BYPASS=1 / 0): 全回帰 39/39、44/44 PASS (インターフェース0と、3 または 1 の両方で実行)。
  タイマ系 (タイマ短縮ビルド、インターフェース2) は bypass=1 / 0 とも 16/16 PASS
- TX space 通知ポート追加後 (RX_DDR_BYPASS=1 / 0): 全回帰 40/40、45/45 PASS (`tx_space` を含む。インターフェース0と、2 または 3 の両方で実行)。
  タイマ系はこの変更では再実行していない
- ARP 層の修正 (`docs/arp_fixes.md`) は4インターフェース版にも入っている。未解決で保留した検索はパケットのインターフェースを保持し、
  ARP 要求は従来どおりそのインターフェースのアドレスから出る。`sim/ip_rtl` は `MULTI_IF=1 IFID=<n>` で実行し、インターフェース 0 と 2 で全 PASS。
  配置配線後 (3.2ns) は `arp_server_subnet` が WNS +0.271 → +0.411ns、LUT 1,699 → 1,966、RAMB18 3 → 5。
  `ip_handler` (+0.157 → +0.177ns) と `mac_ip_encode` (+0.141 → +0.208ns) のリソースはほぼ変わらない
- その後の修正 (保留中にパケットが溜まると `mac_ip_encode` が固まる件、保留の2個目以降が破棄される件) と `ip_handler` / `mac_ip_encode` の
  64bit 対応も入っている。`sim/ip_rtl` は 512bit・64bit (`TB_W=64`) とも、インターフェース 0 と 2 で全7テスト PASS。
  配置配線後の WNS は 512bit 3.2ns で `arp_server_subnet` +0.334 / `ip_handler` +0.177 / `mac_ip_encode` +0.117ns、
  64bit 6.4ns で +2.685 / +3.375 / +3.123ns (LUT は 64bit で 2,041 / 2,167 / 1,548)
- 64bit で `icmp_server` / `ipv4` / `udp` もつないだ構成 (`STACK=1 TB_W=64 MULTI_IF=1 IFID=<n>`) は、インターフェース 0 と 2 で全11テスト PASS。
  ping は宛先のインターフェースのアドレスから応答が返る。UDP の受信はどのインターフェース宛てでも受け、送信はインターフェース0のアドレスから出る
- TOE を含めた 64bit スタック全体 (`sim/toe_rtl` の `IPSTACK=1`、TOE の全回帰を IP 層の6コアを通して実行、背景で ping と UDP 送受信):
  RX_DDR_BYPASS=1 はインターフェース 0 と 3 で 40/40 PASS、RX_DDR_BYPASS=0 はインターフェース 2 と 0 で 45/45 PASS。
  テストベンチは4つのインターフェースそれぞれの MAC / IP で ARP とフレームを確認する。タイマ系 (タイマ短縮ビルド) はこの構成では実行していない
- U25 の4 IP 版の実機試験からの TOE の修正 2 件 (偶数語の TCP オプションでペイロードの先頭が落ちる件、MSS を超える書込みで
  TX バッファの読み出しが半速になる件。`docs/u25_tile_feedback.md` の「2回目の取り込み」) も入っている。
  全回帰 (`rx_tcp_options` / `tx_mem_rate` を含む): RX_DDR_BYPASS=1 はインターフェース 0 と 2 で 42/42 PASS、
  RX_DDR_BYPASS=0 はインターフェース 3 で 47/47 PASS (インターフェース 0 は追加の 2 本と `tx_segmentation` のみ実行し PASS)。
  IP 層を通した構成 (`IPSTACK=1`、bypass=0、インターフェース 1) は追加の 2 本と `tx_segmentation` / `multi_if` が PASS。タイマ系は再実行していない。
  toe_top の配置配線後 (6.4ns、1シード): bypass=1 は WNS +0.645 → +0.487ns、LUT 26,925 → 26,970、レジスタ 37,588 → 37,440。
  bypass=0 は WNS +0.778 → +0.600ns、LUT 29,899 → 29,881、レジスタ 40,451 → 40,452。WHS は +0.010 / +0.013ns、BRAM は変わらない
- Vitis HLS 2026.1 向けの `hls/packet.hpp` の変更 (`docs/u25_tile_feedback.md`。ヘッダレジスタの初期値、`parseWord`) も入っている。
  2022.1 で再ビルドして確認: `sim/ip_rtl` は 512bit・64bit・6コア接続とも、インターフェース 0 と 2 で全 PASS。
  `sim/toe_rtl` の全回帰は RX_DDR_BYPASS=1 が TOE 単体 (インターフェース 1) と `IPSTACK=1` (インターフェース 3) で 42/42 PASS、
  RX_DDR_BYPASS=0 が `IPSTACK=1` (インターフェース 2) で 47/47 PASS (TOE 単体では実行していない)。タイマ系は再実行していない。
  toe_top の配置配線後 (6.4ns、1シード): bypass=1 は WNS +0.487 → +1.028ns、LUT 26,970 → 26,477、レジスタ 37,440 → 38,036。
  bypass=0 は WNS +0.600 → +0.739ns、LUT 29,881 → 29,286、レジスタ 40,452 → 41,113。WHS は +0.011 / +0.020ns、BRAM は変わらない。
  IP 層のコアの WNS は 64bit 6.4ns で `arp_server_subnet` +2.970 / `ip_handler` +2.943 / `mac_ip_encode` +2.857ns、
  512bit 3.2ns で +0.444 / +0.155 / +0.087ns (WHS はすべて正)。2026.1 でのビルドはここでは確認していない
- 初期値のない変数・メンバの整理 (`docs/u25_tile_feedback.md`。2026.1 で `tx_sar_table` の未代入ビットが不定になり、アプリ書込みに応答しなくなる件ほか)
  も入っている。4インターフェース版に固有の構造体 (`txAppLookupQuery`、`portCheckRequest`、`ifIdInsert`、`listenRequest`、`arpTableRequest` など
  既定コンストラクタ 10、ローカル変数 5) も同じように直した。2022.1 で再ビルドして確認: 全コアが HLS 合成を通る。
  `sim/ip_rtl` は 512bit・64bit・6コア接続とも、インターフェース 0 と 2 で全 PASS。`sim/toe_rtl` の全回帰は RX_DDR_BYPASS=1 が
  TOE 単体 (インターフェース 2) と `IPSTACK=1` (インターフェース 0) で 42/42 PASS、RX_DDR_BYPASS=0 が `IPSTACK=1` (インターフェース 3) で 47/47 PASS
  (TOE 単体では実行していない)。タイマ系は再実行していない。
  toe_top の配置配線後 (6.4ns、1シード): bypass=1 は WNS +0.802 / WHS +0.013ns、LUT 26,706、レジスタ 38,082。
  bypass=0 は WNS +0.703 / WHS +0.014ns、LUT 29,514、レジスタ 41,233。BRAM は変わらない。
  IP 層のコアの WNS は 64bit 6.4ns で `arp_server_subnet` +2.970 / `ip_handler` +2.943 / `mac_ip_encode` +2.915ns、
  512bit 3.2ns で +0.461 / +0.162 / +0.087ns (WHS はすべて正)。2026.1 でのビルドはここでは確認していない
- VEK385 への移植からの修正 3 件 (`docs/vek385_feedback.md`。ハッシュテーブルの大きさと断られた挿入の扱い、
  挿入が断られたときのセッション ID の返却、`ethernet_frame_padding` の語数カウンタ) も入っている。
  4インターフェース版では、挿入が断られたときは `sLookup2ifIdTable` にも書かない。ハッシュテーブルは 66bit キーで 9×128 = 1152 エントリ
  (変更前は 9×64 = 576)。`sim/ip_rtl/run_hash_table.sh` (`KEY_W=66`) は PASS (1000 エントリまで断られず、断られた挿入のあとも全エントリが引ける)。
  `sim/toe_rtl` の全回帰 (`rx_notif_stall` / `rx_serial_app` / `session_insert_fail` を含む) は RX_DDR_BYPASS=1 が
  TOE 単体 (インターフェース 2) と `IPSTACK=1` (インターフェース 0) で 45/45 PASS、RX_DDR_BYPASS=0 が `IPSTACK=1` (インターフェース 3) で 50/50 PASS
  (TOE 単体では実行していない)。タイマ系は再実行していない。
  `multi_if` 系テストのセッション比較の二重ループは、Vivado 2026.1 の xsim で通るよう `begin`/`end` と変数で書き直した。
  toe_top の配置配線後 (6.4ns、1シード): bypass=1 は WNS +0.802 → +0.643ns / WHS +0.018ns、LUT 26,727、レジスタ 38,134。
  bypass=0 は WNS +0.703 → +0.690ns / WHS +0.012ns、LUT 29,557、レジスタ 41,285。BRAM は変わらない。
  `hash_table` (66bit キー) は WNS +1.567 → +0.415ns / WHS +0.035ns、LUT 4,126 → 6,195、レジスタ 2,522 → 3,246
