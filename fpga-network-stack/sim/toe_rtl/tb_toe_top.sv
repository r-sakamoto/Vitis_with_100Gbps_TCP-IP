//=============================================================================
// tb_toe_top.sv
//
// RTL testbench for the HLS-generated TCP Offload Engine (toe_top, 64-bit
// datapath, RX_DDR_BYPASS=1 / TCP_NODELAY=1 / WINDOW_SCALE=1 / MSS=1460).
//
// The TB provides the complete environment the TOE needs:
//   - session lookup CAM model        (m/s_axis_session_lup/upd_*)
//   - TX buffer memory model          (m_axis_txwrite/txread_* + status)
//   - RX bypass FIFO loopback         (m_axis_rxwrite_data -> s_axis_rxread_data)
//   - application BFM tasks           (listen/open/close/read/send)
//   - TCP peer model                  (builds/parses IPv4+TCP packets with
//                                      checksums on s/m_axis_tcp_data)
//
// Timing convention: all TB processes sample handshakes at posedge using
// pre-edge values (DUT registers use NBA) and drive TB->DUT signals with NBA.
//
// Test selection:  xsim ... --testplusarg TESTNAME=<name>
//   passive_open   : listen, 3WHS (peer SYN), data RX -> app, peer FIN close
//   active_open    : app open (SYN out), 3WHS, app TX data, app close (FIN out)
//   rx_out_of_order: OOO segment behavior with RX_DDR_BYPASS (drop + dup ACK)
//   fast_retransmit: 3 duplicate ACKs trigger go-back-N retransmission
//   rst_handling   : peer RST closes session; RST sent for closed port
//   zero_window    : peer advertises win=0, app send rejected, resumes on update
//=============================================================================
`timescale 1ns/1ps

// the IP layer cores of tb_ipstack.svh have several local interfaces as well
`define TB_IPSTACK_MULTI_IF

module tb_toe_top;

  //---------------------------------------------------------------------------
  // Configuration
  //---------------------------------------------------------------------------
  localparam real CLK_PERIOD = 6.4;
  localparam int  MSS        = 1460;

  // IPs in "display" order (10.0.0.2 = 32'h0A000002)
  // The TOE serves four local interfaces. Three of the addresses are
  // consecutive, the fourth is unrelated: any four addresses may be set.
  localparam int NUM_IF = 4;
  localparam bit [31:0] IF_IP [NUM_IF] = '{32'h0A000002,    // if 0: 10.0.0.2
                                           32'h0A000003,    // if 1: 10.0.0.3
                                           32'h0A000004,    // if 2: 10.0.0.4
                                           32'hC0A8054D};   // if 3: 192.168.5.77
  localparam bit [31:0] PEER_IP = 32'h0A000001;   // 10.0.0.1
  // Interface the single connection tests run on: plusarg IFID=<0..3>, so
  // that the whole suite can be repeated on any interface. TOE_IP is the
  // address of that interface.
  int        tb_ifid = 0;
  bit [31:0] TOE_IP  = IF_IP[0];
  // While set, everything the TOE says must belong to interface tb_ifid:
  // the source address of its packets and the interface ID in the session
  // IDs of notifications, open responses and rx meta data. The multi
  // interface tests clear it and check per connection.
  bit        tb_if_strict = 1;
  // the application session ID carries the interface ID in its upper 2 bits
  function automatic bit [1:0]  sid_if (input bit [15:0] sid); return sid[15:14]; endfunction
  function automatic bit [13:0] sid_idx(input bit [15:0] sid); return sid[13:0];  endfunction

  // toe_top myIpAddress input is wire-order, byte0 = LSB
  function automatic bit [31:0] ip_to_le(input bit [31:0] ip);
    return {ip[7:0], ip[15:8], ip[23:16], ip[31:24]};
  endfunction

  typedef byte unsigned bytes_t[];

  //---------------------------------------------------------------------------
  // Clock / reset
  //---------------------------------------------------------------------------
  reg ap_clk = 0;
  reg ap_rst_n = 0;
  always #(CLK_PERIOD/2.0) ap_clk = ~ap_clk;

  //---------------------------------------------------------------------------
  // DUT signals
  //---------------------------------------------------------------------------
  // network in
  reg  [63:0] s_tcp_tdata;  reg [7:0] s_tcp_tkeep, s_tcp_tstrb; reg s_tcp_tlast;
  reg         s_tcp_tvalid; wire s_tcp_tready;
  // network out
  wire [63:0] m_tcp_tdata;  wire [7:0] m_tcp_tkeep, m_tcp_tstrb; wire m_tcp_tlast;
  wire        m_tcp_tvalid; reg  m_tcp_tready;
  // network streams at the TOE: those of the test bench, or with TB_IPSTACK the IP layer
  // cores in between (tb_ipstack.svh)
  wire [63:0] dut_s_tdata; wire [7:0] dut_s_tkeep; wire dut_s_tlast, dut_s_tvalid, dut_s_tready;
  wire [63:0] dut_m_tdata; wire [7:0] dut_m_tkeep; wire dut_m_tlast, dut_m_tvalid, dut_m_tready;
  assign m_tcp_tstrb = m_tcp_tkeep;
`ifndef TB_IPSTACK
  assign dut_s_tdata = s_tcp_tdata; assign dut_s_tkeep = s_tcp_tkeep; assign dut_s_tlast = s_tcp_tlast;
  assign dut_s_tvalid = s_tcp_tvalid; assign s_tcp_tready = dut_s_tready;
  assign m_tcp_tdata = dut_m_tdata; assign m_tcp_tkeep = dut_m_tkeep; assign m_tcp_tlast = dut_m_tlast;
  assign m_tcp_tvalid = dut_m_tvalid; assign dut_m_tready = m_tcp_tready;
`endif
  // tx mem write
  wire [71:0] txwr_cmd_tdata;  wire txwr_cmd_tvalid;  reg txwr_cmd_tready;
  wire [63:0] txwr_tdata; wire [7:0] txwr_tkeep, txwr_tstrb; wire txwr_tlast;
  wire        txwr_tvalid; reg txwr_tready;
  reg  [7:0]  txwr_sts_tdata; reg txwr_sts_tvalid; wire txwr_sts_tready;
  // tx mem read
  wire [71:0] txrd_cmd_tdata;  wire txrd_cmd_tvalid;  reg txrd_cmd_tready;
  reg  [63:0] txrd_tdata; reg [7:0] txrd_tkeep, txrd_tstrb; reg txrd_tlast;
  reg         txrd_tvalid; wire txrd_tready;
  // rx buffer data path (bypass FIFO loop or DDR memory model)
  wire [63:0] rxwr_tdata; wire [7:0] rxwr_tkeep, rxwr_tstrb; wire rxwr_tlast;
  wire        rxwr_tvalid; reg rxwr_tready;
  reg  [63:0] rxrd_tdata; reg [7:0] rxrd_tkeep, rxrd_tstrb; reg rxrd_tlast;
  reg         rxrd_tvalid; wire rxrd_tready;
`ifdef NO_RX_BYPASS
  // rx buffer memory command/status interface (RX_DDR_BYPASS=0 build)
  wire [71:0] rxwr_cmd_tdata;  wire rxwr_cmd_tvalid;  reg rxwr_cmd_tready;
  wire [71:0] rxrd_cmd_tdata;  wire rxrd_cmd_tvalid;  reg rxrd_cmd_tready;
  reg  [7:0]  rxwr_sts_tdata;  reg  rxwr_sts_tvalid;  wire rxwr_sts_tready;
`else
  reg  [15:0] axis_data_count;
  reg  [15:0] axis_max_data_count = 16'd1024;
`endif
  // session lookup
  // (the key is 66 bits: {interface ID, their port, my port, their IP})
  wire [103:0] lup_req_tdata;  wire lup_req_tvalid;  reg lup_req_tready;
  reg  [119:0] lup_rsp_tdata;  reg  lup_rsp_tvalid;  wire lup_rsp_tready;
  wire [151:0] upd_req_tdata;  wire upd_req_tvalid;  reg upd_req_tready;
  reg  [151:0] upd_rsp_tdata;  reg  upd_rsp_tvalid;  wire upd_rsp_tready;
  // app interface
  // listen request: [15:0] port, [17:16] interface ID
  reg  [23:0] listen_req_tdata; reg listen_req_tvalid; wire listen_req_tready;
  wire [7:0]  listen_rsp_tdata; wire listen_rsp_tvalid; reg listen_rsp_tready;
  wire [87:0] notif_tdata; wire notif_tvalid; reg notif_tready;
  reg  [31:0] rxreq_tdata; reg rxreq_tvalid; wire rxreq_tready;
  wire [15:0] rxrsp_meta_tdata; wire rxrsp_meta_tvalid; reg rxrsp_meta_tready;
  wire [63:0] rxrsp_tdata; wire [7:0] rxrsp_tkeep, rxrsp_tstrb; wire rxrsp_tlast;
  wire        rxrsp_tvalid; reg rxrsp_tready;
  reg  [55:0] open_req_tdata; reg open_req_tvalid; wire open_req_tready;
  wire [71:0] open_rsp_tdata; wire open_rsp_tvalid; reg open_rsp_tready;
  reg  [15:0] close_req_tdata; reg close_req_tvalid; wire close_req_tready;
  reg  [31:0] txmeta_tdata; reg txmeta_tvalid; wire txmeta_tready;
  reg  [63:0] txdata_tdata; reg [7:0] txdata_tkeep, txdata_tstrb; reg txdata_tlast;
  reg         txdata_tvalid; wire txdata_tready;
  wire [63:0] txrsp_tdata; wire txrsp_tvalid; reg txrsp_tready;
  wire [87:0] txspace_tdata; wire txspace_tvalid; reg txspace_tready;   // NetRV patch 0005
  wire [15:0] regSessionCount; wire regSessionCount_ap_vld;

  //---------------------------------------------------------------------------
  // DUT
  //---------------------------------------------------------------------------
  toe_top dut (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_tcp_data_TDATA(dut_s_tdata), .s_axis_tcp_data_TKEEP(dut_s_tkeep),
    .s_axis_tcp_data_TSTRB(dut_s_tkeep), .s_axis_tcp_data_TLAST(dut_s_tlast),
    .s_axis_tcp_data_TVALID(dut_s_tvalid), .s_axis_tcp_data_TREADY(dut_s_tready),
    .m_axis_tcp_data_TDATA(dut_m_tdata), .m_axis_tcp_data_TKEEP(dut_m_tkeep),
    .m_axis_tcp_data_TSTRB(), .m_axis_tcp_data_TLAST(dut_m_tlast),
    .m_axis_tcp_data_TVALID(dut_m_tvalid), .m_axis_tcp_data_TREADY(dut_m_tready),
    .m_axis_txwrite_cmd_TDATA(txwr_cmd_tdata), .m_axis_txwrite_cmd_TVALID(txwr_cmd_tvalid), .m_axis_txwrite_cmd_TREADY(txwr_cmd_tready),
    .m_axis_txread_cmd_TDATA(txrd_cmd_tdata), .m_axis_txread_cmd_TVALID(txrd_cmd_tvalid), .m_axis_txread_cmd_TREADY(txrd_cmd_tready),
    .m_axis_txwrite_data_TDATA(txwr_tdata), .m_axis_txwrite_data_TKEEP(txwr_tkeep),
    .m_axis_txwrite_data_TSTRB(txwr_tstrb), .m_axis_txwrite_data_TLAST(txwr_tlast),
    .m_axis_txwrite_data_TVALID(txwr_tvalid), .m_axis_txwrite_data_TREADY(txwr_tready),
    .s_axis_txread_data_TDATA(txrd_tdata), .s_axis_txread_data_TKEEP(txrd_tkeep),
    .s_axis_txread_data_TSTRB(txrd_tstrb), .s_axis_txread_data_TLAST(txrd_tlast),
    .s_axis_txread_data_TVALID(txrd_tvalid), .s_axis_txread_data_TREADY(txrd_tready),
    .s_axis_txwrite_sts_TDATA(txwr_sts_tdata), .s_axis_txwrite_sts_TVALID(txwr_sts_tvalid), .s_axis_txwrite_sts_TREADY(txwr_sts_tready),
    .m_axis_rxwrite_data_TDATA(rxwr_tdata), .m_axis_rxwrite_data_TKEEP(rxwr_tkeep),
    .m_axis_rxwrite_data_TSTRB(rxwr_tstrb), .m_axis_rxwrite_data_TLAST(rxwr_tlast),
    .m_axis_rxwrite_data_TVALID(rxwr_tvalid), .m_axis_rxwrite_data_TREADY(rxwr_tready),
    .s_axis_rxread_data_TDATA(rxrd_tdata), .s_axis_rxread_data_TKEEP(rxrd_tkeep),
    .s_axis_rxread_data_TSTRB(rxrd_tstrb), .s_axis_rxread_data_TLAST(rxrd_tlast),
    .s_axis_rxread_data_TVALID(rxrd_tvalid), .s_axis_rxread_data_TREADY(rxrd_tready),
`ifdef NO_RX_BYPASS
    .m_axis_rxwrite_cmd_TDATA(rxwr_cmd_tdata), .m_axis_rxwrite_cmd_TVALID(rxwr_cmd_tvalid), .m_axis_rxwrite_cmd_TREADY(rxwr_cmd_tready),
    .m_axis_rxread_cmd_TDATA(rxrd_cmd_tdata), .m_axis_rxread_cmd_TVALID(rxrd_cmd_tvalid), .m_axis_rxread_cmd_TREADY(rxrd_cmd_tready),
    .s_axis_rxwrite_sts_TDATA(rxwr_sts_tdata), .s_axis_rxwrite_sts_TVALID(rxwr_sts_tvalid), .s_axis_rxwrite_sts_TREADY(rxwr_sts_tready),
`else
    .axis_data_count(axis_data_count), .axis_max_data_count(axis_max_data_count),
`endif
    .m_axis_session_lup_req_TDATA(lup_req_tdata), .m_axis_session_lup_req_TVALID(lup_req_tvalid), .m_axis_session_lup_req_TREADY(lup_req_tready),
    .s_axis_session_lup_rsp_TDATA(lup_rsp_tdata), .s_axis_session_lup_rsp_TVALID(lup_rsp_tvalid), .s_axis_session_lup_rsp_TREADY(lup_rsp_tready),
    .m_axis_session_upd_req_TDATA(upd_req_tdata), .m_axis_session_upd_req_TVALID(upd_req_tvalid), .m_axis_session_upd_req_TREADY(upd_req_tready),
    .s_axis_session_upd_rsp_TDATA(upd_rsp_tdata), .s_axis_session_upd_rsp_TVALID(upd_rsp_tvalid), .s_axis_session_upd_rsp_TREADY(upd_rsp_tready),
    .s_axis_listen_port_req_TDATA(listen_req_tdata), .s_axis_listen_port_req_TVALID(listen_req_tvalid), .s_axis_listen_port_req_TREADY(listen_req_tready),
    .m_axis_listen_port_rsp_TDATA(listen_rsp_tdata), .m_axis_listen_port_rsp_TVALID(listen_rsp_tvalid), .m_axis_listen_port_rsp_TREADY(listen_rsp_tready),
    .m_axis_notification_TDATA(notif_tdata), .m_axis_notification_TVALID(notif_tvalid), .m_axis_notification_TREADY(notif_tready),
    .s_axis_rx_data_req_TDATA(rxreq_tdata), .s_axis_rx_data_req_TVALID(rxreq_tvalid), .s_axis_rx_data_req_TREADY(rxreq_tready),
    .m_axis_rx_data_rsp_metadata_TDATA(rxrsp_meta_tdata), .m_axis_rx_data_rsp_metadata_TVALID(rxrsp_meta_tvalid), .m_axis_rx_data_rsp_metadata_TREADY(rxrsp_meta_tready),
    .m_axis_rx_data_rsp_TDATA(rxrsp_tdata), .m_axis_rx_data_rsp_TKEEP(rxrsp_tkeep),
    .m_axis_rx_data_rsp_TSTRB(rxrsp_tstrb), .m_axis_rx_data_rsp_TLAST(rxrsp_tlast),
    .m_axis_rx_data_rsp_TVALID(rxrsp_tvalid), .m_axis_rx_data_rsp_TREADY(rxrsp_tready),
    .s_axis_open_conn_req_TDATA(open_req_tdata), .s_axis_open_conn_req_TVALID(open_req_tvalid), .s_axis_open_conn_req_TREADY(open_req_tready),
    .m_axis_open_conn_rsp_TDATA(open_rsp_tdata), .m_axis_open_conn_rsp_TVALID(open_rsp_tvalid), .m_axis_open_conn_rsp_TREADY(open_rsp_tready),
    .s_axis_close_conn_req_TDATA(close_req_tdata), .s_axis_close_conn_req_TVALID(close_req_tvalid), .s_axis_close_conn_req_TREADY(close_req_tready),
    .s_axis_tx_data_req_metadata_TDATA(txmeta_tdata), .s_axis_tx_data_req_metadata_TVALID(txmeta_tvalid), .s_axis_tx_data_req_metadata_TREADY(txmeta_tready),
    .s_axis_tx_data_req_TDATA(txdata_tdata), .s_axis_tx_data_req_TKEEP(txdata_tkeep),
    .s_axis_tx_data_req_TSTRB(txdata_tstrb), .s_axis_tx_data_req_TLAST(txdata_tlast),
    .s_axis_tx_data_req_TVALID(txdata_tvalid), .s_axis_tx_data_req_TREADY(txdata_tready),
    .m_axis_tx_data_rsp_TDATA(txrsp_tdata), .m_axis_tx_data_rsp_TVALID(txrsp_tvalid), .m_axis_tx_data_rsp_TREADY(txrsp_tready),
    .m_axis_tx_space_TDATA(txspace_tdata), .m_axis_tx_space_TVALID(txspace_tvalid), .m_axis_tx_space_TREADY(txspace_tready),
    .myIpAddress({ip_to_le(IF_IP[3]), ip_to_le(IF_IP[2]), ip_to_le(IF_IP[1]), ip_to_le(IF_IP[0])}),
    .regSessionCount(regSessionCount), .regSessionCount_ap_vld(regSessionCount_ap_vld)
  );

  //---------------------------------------------------------------------------
  // Bookkeeping / result
  //---------------------------------------------------------------------------
  int unsigned err_count = 0;
  string       testname  = "passive_open";
  bit          tb_quiet  = 0;   // suppress per-packet logging during bulk sends

  task automatic tb_error(input string msg);
    err_count++;
    $display("[%0t] TB-ERROR: %s", $time, msg);
  endtask

  task automatic tb_info(input string msg);
    if (tb_quiet) return;
    $display("[%0t] TB-INFO : %s", $time, msg);
  endtask

  function automatic void tb_check(input bit cond, input string msg);
    if (!cond) begin
      err_count++;
      $display("[%0t] TB-CHECK-FAIL: %s", $time, msg);
    end
    else begin
      $display("[%0t] TB-CHECK-OK  : %s", $time, msg);
    end
  endfunction

`ifdef TB_IPSTACK
  `include "tb_ipstack.svh"
`endif

  //---------------------------------------------------------------------------
  // Session lookup CAM model
  // key = {theirPort[63:48], myPort[47:32], theirIp[31:0]} (LSB-first packing)
  //---------------------------------------------------------------------------
  bit [15:0] cam [bit [65:0]];
  int cam_delete_count = 0;
  int cam_insert_count = 0;
  bit cam_fail_insert = 0;      // the table refuses inserts (as a full hash table does)
  int cam_refused_count = 0;
  reg [15:0] sess_count = 0;    // regSessionCount of the TOE
  always @(posedge ap_clk) if (regSessionCount_ap_vld) sess_count <= regSessionCount;

  // lookup server
  initial begin
    lup_req_tready <= 1;
    lup_rsp_tvalid <= 0;
    forever begin
      @(posedge ap_clk);
      if (ap_rst_n && lup_req_tvalid && lup_req_tready) begin
        bit [65:0] key; bit [31:0] src; bit [119:0] rsp;
        key = lup_req_tdata[65:0];
        src = lup_req_tdata[97:66];
        lup_req_tready <= 0;
        repeat (2) @(posedge ap_clk);
        rsp = '0;
        rsp[65:0] = key;
        if (cam.exists(key)) begin
          rsp[81:66] = cam[key];
          rsp[82]    = 1'b1;
        end
        rsp[114:83] = src;
        lup_rsp_tdata  <= rsp;
        lup_rsp_tvalid <= 1;
        do @(posedge ap_clk); while (!lup_rsp_tready);
        lup_rsp_tvalid <= 0;
        lup_req_tready <= 1;
        tb_info($sformatf("CAM LOOKUP key=%h hit=%0d id=%0d", key, rsp[82], rsp[81:66]));
      end
    end
  end

  // update server
  initial begin
    upd_req_tready <= 1;
    upd_rsp_tvalid <= 0;
    forever begin
      @(posedge ap_clk);
      if (ap_rst_n && upd_req_tvalid && upd_req_tready) begin
        bit [31:0] op, src; bit [65:0] key; bit [15:0] value; bit [151:0] rsp; bit refused;
        op    = upd_req_tdata[31:0];
        key   = upd_req_tdata[97:32];
        value = upd_req_tdata[113:98];
        src   = upd_req_tdata[145:114];
        upd_req_tready <= 0;
        refused = (op == 0) && cam_fail_insert;
        if (refused) cam_refused_count++;
        else if (op == 0) begin cam[key] = value; cam_insert_count++; end   // INSERT
        else begin
          if (cam.exists(key)) cam.delete(key);                        // DELETE
          cam_delete_count++;
        end
        repeat (2) @(posedge ap_clk);
        rsp = '0;
        rsp[31:0]    = op;
        rsp[97:32]   = key;
        rsp[113:98]  = value;
        rsp[114]     = !refused;   // success
        rsp[146:115] = src;
        upd_rsp_tdata  <= rsp;
        upd_rsp_tvalid <= 1;
        do @(posedge ap_clk); while (!upd_rsp_tready);
        upd_rsp_tvalid <= 0;
        upd_req_tready <= 1;
        tb_info($sformatf("CAM %s key=%h id=%0d", (op==0)?"INSERT":"DELETE", key, value));
      end
    end
  end

  //---------------------------------------------------------------------------
  // TX buffer memory model (write cmd/data/status + read cmd/data)
  // mmCmd packing: bbt[22:0], type[23], dsa[29:24], eof[30], drr[31],
  //                saddr[63:32], tag[67:64], rsvd[71:68]
  //---------------------------------------------------------------------------
  byte unsigned tx_mem [longint unsigned];
  // cycles between the end of a TX buffer write and its commit to tx_mem + status
  // (a DDR write that is still in flight; 0 = written as the data arrives)
  int txwr_lat = 0;

  typedef struct packed { bit [31:0] saddr; bit [22:0] bbt; } memcmd_t;
  memcmd_t txwr_cmds[$];
  memcmd_t txrd_cmds[$];

  // capture commands
  always @(posedge ap_clk) begin
    if (ap_rst_n && txwr_cmd_tvalid && txwr_cmd_tready) begin
      memcmd_t c;
      c.bbt   = txwr_cmd_tdata[22:0];
      c.saddr = txwr_cmd_tdata[63:32];
      txwr_cmds.push_back(c);
    end
    if (ap_rst_n && txrd_cmd_tvalid && txrd_cmd_tready) begin
      memcmd_t c;
      c.bbt   = txrd_cmd_tdata[22:0];
      c.saddr = txrd_cmd_tdata[63:32];
      txrd_cmds.push_back(c);
    end
  end

  // write data path + status
  initial begin
    txwr_cmd_tready <= 1; txrd_cmd_tready <= 1;
    txwr_tready <= 0; txwr_sts_tvalid <= 0; txwr_sts_tdata <= 8'h80;
    forever begin
      memcmd_t c;
      longint unsigned addr;
      int unsigned remaining;
      while (txwr_cmds.size() == 0) @(posedge ap_clk);
      c = txwr_cmds.pop_front();
      addr = c.saddr; remaining = c.bbt;
      begin
      longint unsigned pa[$]; byte unsigned pd[$];
      txwr_tready <= 1;
      while (remaining > 0) begin
        @(posedge ap_clk);
        if (txwr_tvalid && txwr_tready) begin
          for (int i = 0; i < 8; i++) begin
            if (remaining > 0 && txwr_tkeep[i]) begin
              pa.push_back(addr); pd.push_back(txwr_tdata[8*i +: 8]);
              addr++; remaining--;
            end
          end
          if (txwr_tlast) remaining = 0;
        end
      end
      txwr_tready <= 0;
      repeat (txwr_lat) @(posedge ap_clk);
      foreach (pa[i]) tx_mem[pa[i]] = pd[i];
      end
      // status: okay=1 at bit7 (tag[3:0], interr, decerr, slverr, okay)
      txwr_sts_tdata  <= 8'h80;
      txwr_sts_tvalid <= 1;
      do @(posedge ap_clk); while (!txwr_sts_tready);
      txwr_sts_tvalid <= 0;
    end
  end

  // TX buffer read data: words taken by the TOE and cycles a valid word had to wait
  int txrd_xfer = 0, txrd_stall = 0;
  always @(posedge ap_clk)
    if (ap_rst_n && txrd_tvalid) begin
      if (txrd_tready) txrd_xfer++; else txrd_stall++;
    end

  // read data path
  initial begin
    txrd_tvalid <= 0; txrd_tdata <= '0; txrd_tkeep <= '0; txrd_tstrb <= '0; txrd_tlast <= 0;
    forever begin
      memcmd_t c;
      longint unsigned addr;
      int unsigned remaining, nbytes;
      bit [63:0] d; bit [7:0] k;
      while (txrd_cmds.size() == 0) @(posedge ap_clk);
      c = txrd_cmds.pop_front();
      addr = c.saddr; remaining = c.bbt;
      while (remaining > 0) begin
        nbytes = (remaining > 8) ? 8 : remaining;
        d = '0; k = '0;
        for (int i = 0; i < nbytes; i++) begin
          d[8*i +: 8] = tx_mem.exists(addr+i) ? tx_mem[addr+i] : 8'h00;
          k[i] = 1'b1;
        end
        txrd_tdata  <= d;
        txrd_tkeep  <= k;
        txrd_tstrb  <= k;
        txrd_tlast  <= (remaining <= 8);
        txrd_tvalid <= 1;
        do @(posedge ap_clk); while (!txrd_tready);
        addr += nbytes; remaining -= nbytes;
      end
      txrd_tvalid <= 0; txrd_tlast <= 0;
    end
  end

`ifdef NO_RX_BYPASS
  //---------------------------------------------------------------------------
  // RX buffer memory model (RX_DDR_BYPASS=0): write cmd/data/status + read
  // cmd/data, mirroring the TX buffer model
  //---------------------------------------------------------------------------
  byte unsigned rx_mem [longint unsigned];
  memcmd_t rx_wr_cmds[$];
  memcmd_t rx_rd_cmds[$];

  always @(posedge ap_clk) begin
    if (ap_rst_n && rxwr_cmd_tvalid && rxwr_cmd_tready) begin
      memcmd_t c;
      c.bbt   = rxwr_cmd_tdata[22:0];
      c.saddr = rxwr_cmd_tdata[63:32];
      rx_wr_cmds.push_back(c);
    end
    if (ap_rst_n && rxrd_cmd_tvalid && rxrd_cmd_tready) begin
      memcmd_t c;
      c.bbt   = rxrd_cmd_tdata[22:0];
      c.saddr = rxrd_cmd_tdata[63:32];
      rx_rd_cmds.push_back(c);
    end
  end

  // write data path + status
  initial begin
    rxwr_cmd_tready <= 1; rxrd_cmd_tready <= 1;
    rxwr_tready <= 0; rxwr_sts_tvalid <= 0; rxwr_sts_tdata <= 8'h80;
    forever begin
      memcmd_t c;
      longint unsigned addr;
      int unsigned remaining;
      while (rx_wr_cmds.size() == 0) @(posedge ap_clk);
      c = rx_wr_cmds.pop_front();
      addr = c.saddr; remaining = c.bbt;
      rxwr_tready <= 1;
      while (remaining > 0) begin
        @(posedge ap_clk);
        if (rxwr_tvalid && rxwr_tready) begin
          for (int i = 0; i < 8; i++) begin
            if (remaining > 0 && rxwr_tkeep[i]) begin
              rx_mem[addr] = rxwr_tdata[8*i +: 8];
              addr++; remaining--;
            end
          end
          if (rxwr_tlast) remaining = 0;
        end
      end
      rxwr_tready <= 0;
      rxwr_sts_tdata  <= 8'h80;   // okay
      rxwr_sts_tvalid <= 1;
      do @(posedge ap_clk); while (!rxwr_sts_tready);
      rxwr_sts_tvalid <= 0;
    end
  end

  // read data path
  initial begin
    rxrd_tvalid <= 0; rxrd_tdata <= '0; rxrd_tkeep <= '0; rxrd_tstrb <= '0; rxrd_tlast <= 0;
    forever begin
      memcmd_t c;
      longint unsigned addr;
      int unsigned remaining, nbytes;
      bit [63:0] d; bit [7:0] k;
      while (rx_rd_cmds.size() == 0) @(posedge ap_clk);
      c = rx_rd_cmds.pop_front();
      addr = c.saddr; remaining = c.bbt;
      while (remaining > 0) begin
        nbytes = (remaining > 8) ? 8 : remaining;
        d = '0; k = '0;
        for (int i = 0; i < nbytes; i++) begin
          d[8*i +: 8] = rx_mem.exists(addr+i) ? rx_mem[addr+i] : 8'h00;
          k[i] = 1'b1;
        end
        rxrd_tdata  <= d;
        rxrd_tkeep  <= k;
        rxrd_tstrb  <= k;
        rxrd_tlast  <= (remaining <= 8);
        rxrd_tvalid <= 1;
        do @(posedge ap_clk); while (!rxrd_tready);
        addr += nbytes; remaining -= nbytes;
      end
      rxrd_tvalid <= 0; rxrd_tlast <= 0;
    end
  end

  typedef struct packed { bit last; bit [7:0] keep; bit [63:0] data; } beat_t;
`else
  //---------------------------------------------------------------------------
  // RX bypass FIFO (rxwrite_data -> rxread_data), word-count exported
  //---------------------------------------------------------------------------
  typedef struct packed { bit last; bit [7:0] keep; bit [63:0] data; } beat_t;
  beat_t rx_fifo[$];

  initial begin
    rxwr_tready <= 1;
    rxrd_tvalid <= 0; rxrd_tdata <= '0; rxrd_tkeep <= '0; rxrd_tstrb <= '0; rxrd_tlast <= 0;
    axis_data_count <= 0;
  end

  always @(posedge ap_clk) begin
    if (ap_rst_n) begin
      if (rxwr_tvalid && rxwr_tready) begin
        beat_t b;
        b.data = rxwr_tdata; b.keep = rxwr_tkeep; b.last = rxwr_tlast;
        rx_fifo.push_back(b);
      end
      if (rxrd_tvalid && rxrd_tready)
        void'(rx_fifo.pop_front());
      if (rx_fifo.size() > 0) begin
        rxrd_tdata  <= rx_fifo[0].data;
        rxrd_tkeep  <= rx_fifo[0].keep;
        rxrd_tstrb  <= rx_fifo[0].keep;
        rxrd_tlast  <= rx_fifo[0].last;
        rxrd_tvalid <= 1;
      end
      else begin
        rxrd_tvalid <= 0;
      end
      axis_data_count <= rx_fifo.size();
    end
  end
`endif

  //---------------------------------------------------------------------------
  // App-side monitors: notifications / open responses / tx responses
  //---------------------------------------------------------------------------
  typedef struct packed {
    bit        closed;
    bit [15:0] dstPort;
    bit [31:0] ipAddress;
    bit [15:0] length;
    bit [15:0] sessionID;
  } notif_t;
  notif_t notif_q[$];

  typedef struct packed {
    bit [15:0] port;
    bit [31:0] ip;
    bit [7:0]  success;
    bit [15:0] sessionID;
  } openrsp_t;
  openrsp_t openrsp_q[$];

  typedef struct packed {
    bit [1:0]  error;
    bit [29:0] remaining_space;
    bit [15:0] length;
    bit [15:0] sessionID;
  } txrsp_t;
  txrsp_t txrsp_q[$];

  // TX space notifications (patch 0005): {init, window, ackd, sessionID}
  typedef struct packed {
    bit [15:0] sessionID;
    bit [31:0] ackd;
    bit [31:0] window;
    bit        init;
  } txspace_t;
  txspace_t txspace_q[$];

  bit [15:0] rxmeta_q[$];
  bit        listen_rsp_q[$];

  initial begin
    notif_tready <= 1; open_rsp_tready <= 1; txrsp_tready <= 1; txspace_tready <= 1;
    rxrsp_meta_tready <= 1; listen_rsp_tready <= 1;
  end

  always @(posedge ap_clk) begin
    if (ap_rst_n) begin
      if (notif_tvalid && notif_tready) begin
        notif_t n;
        n.sessionID = notif_tdata[15:0];
        n.length    = notif_tdata[31:16];
        n.ipAddress = notif_tdata[63:32];
        n.dstPort   = notif_tdata[79:64];
        n.closed    = notif_tdata[80];
        notif_q.push_back(n);
        tb_info($sformatf("APP notification: if=%0d sid=%0d len=%0d ip=%h port=%0d closed=%0d",
                          sid_if(n.sessionID), sid_idx(n.sessionID), n.length, n.ipAddress, n.dstPort, n.closed));
        if (tb_if_strict && sid_if(n.sessionID) != tb_ifid)
          tb_error($sformatf("notification carries interface %0d, expected %0d", sid_if(n.sessionID), tb_ifid));
      end
      if (open_rsp_tvalid && open_rsp_tready) begin
        openrsp_t o;
        o.sessionID = open_rsp_tdata[15:0];
        o.success   = open_rsp_tdata[23:16];
        o.ip        = open_rsp_tdata[55:24];
        o.port      = open_rsp_tdata[71:56];
        openrsp_q.push_back(o);
        tb_info($sformatf("APP openConnRsp: if=%0d sid=%0d success=%0d", sid_if(o.sessionID), sid_idx(o.sessionID), o.success));
        if (tb_if_strict && sid_if(o.sessionID) != tb_ifid)
          tb_error($sformatf("openConnRsp carries interface %0d, expected %0d", sid_if(o.sessionID), tb_ifid));
      end
      if (txrsp_tvalid && txrsp_tready) begin
        txrsp_t t;
        t.sessionID       = txrsp_tdata[15:0];
        t.length          = txrsp_tdata[31:16];
        t.remaining_space = txrsp_tdata[61:32];
        t.error           = txrsp_tdata[63:62];
        txrsp_q.push_back(t);
      end
      if (txspace_tvalid && txspace_tready) begin
        txspace_t t;
        t.sessionID = txspace_tdata[15:0];
        t.ackd      = txspace_tdata[47:16];
        t.window    = txspace_tdata[79:48];
        t.init      = txspace_tdata[80];
        txspace_q.push_back(t);
        if (tb_if_strict && sid_if(t.sessionID) != tb_ifid)
          tb_error($sformatf("txSpace carries interface %0d, expected %0d", sid_if(t.sessionID), tb_ifid));
        tb_info($sformatf("APP tx space: sid=%0d ackd=%0d window=%0d init=%0d",
                          t.sessionID, t.ackd, t.window, t.init));
      end
      if (rxrsp_meta_tvalid && rxrsp_meta_tready) begin
        rxmeta_q.push_back(rxrsp_meta_tdata);
        if (tb_if_strict && sid_if(rxrsp_meta_tdata) != tb_ifid)
          tb_error($sformatf("rxDataRspMeta carries interface %0d, expected %0d", sid_if(rxrsp_meta_tdata), tb_ifid));
      end
      if (listen_rsp_tvalid && listen_rsp_tready)
        listen_rsp_q.push_back(listen_rsp_tdata[0]);
    end
  end

  // rx data rsp collector
  byte unsigned app_rx_bytes[$];
  int unsigned  app_rx_pkts = 0;
  initial rxrsp_tready <= 1;
  always @(posedge ap_clk) begin
    if (ap_rst_n && rxrsp_tvalid && rxrsp_tready) begin
      for (int i = 0; i < 8; i++)
        if (rxrsp_tkeep[i]) app_rx_bytes.push_back(rxrsp_tdata[8*i +: 8]);
      if (rxrsp_tlast) app_rx_pkts++;
    end
  end

  //---------------------------------------------------------------------------
  // Network output monitor: reassemble packets from m_axis_tcp_data
  //---------------------------------------------------------------------------
  byte unsigned cur_pkt[$];
  bytes_t       net_pkts[$];   // queue of complete IPv4 packets

  initial m_tcp_tready <= 1;
  always @(posedge ap_clk) begin
    if (ap_rst_n && m_tcp_tvalid && m_tcp_tready) begin
      for (int i = 0; i < 8; i++)
        if (m_tcp_tkeep[i]) cur_pkt.push_back(m_tcp_tdata[8*i +: 8]);
      if (m_tcp_tlast) begin
        bytes_t p;
        p = new[cur_pkt.size()];
        foreach (cur_pkt[i]) p[i] = cur_pkt[i];
        cur_pkt.delete();
        net_pkts.push_back(p);
        print_pkt("DUT->NET", p);
        check_tcp_checksum(p);
        if (tb_if_strict && f_src_ip(p) != TOE_IP)
          tb_error($sformatf("packet from %h, expected the address of interface %0d (%h)", f_src_ip(p), tb_ifid, TOE_IP));
      end
    end
  end

  //---------------------------------------------------------------------------
  // Packet field helpers (p = full IPv4 packet, big-endian on wire)
  //---------------------------------------------------------------------------
  function automatic bit [15:0] f16(input bytes_t p, input int off);
    return {p[off], p[off+1]};
  endfunction
  function automatic bit [31:0] f32(input bytes_t p, input int off);
    return {p[off], p[off+1], p[off+2], p[off+3]};
  endfunction
  function automatic bit [31:0] f_src_ip (input bytes_t p); return f32(p, 12); endfunction
  function automatic bit [31:0] f_dst_ip (input bytes_t p); return f32(p, 16); endfunction
  function automatic bit [15:0] f_src_port(input bytes_t p); return f16(p, 20); endfunction
  function automatic bit [15:0] f_dst_port(input bytes_t p); return f16(p, 22); endfunction
  function automatic bit [31:0] f_seq(input bytes_t p); return f32(p, 24); endfunction
  function automatic bit [31:0] f_ack(input bytes_t p); return f32(p, 28); endfunction
  function automatic bit [7:0]  f_flags(input bytes_t p); return p[33]; endfunction
  function automatic bit [15:0] f_win(input bytes_t p); return f16(p, 34); endfunction
  function automatic int f_data_off(input bytes_t p); return (p[32] >> 4) * 4; endfunction
  function automatic int f_payload_len(input bytes_t p);
    return f16(p, 2) - 20 - f_data_off(p);
  endfunction
  function automatic bytes_t f_payload(input bytes_t p);
    bytes_t d;
    int off, len;
    off = 20 + f_data_off(p);
    len = f_payload_len(p);
    d = new[len];
    for (int i = 0; i < len; i++) d[i] = p[off+i];
    return d;
  endfunction
  function automatic bytes_t f_options(input bytes_t p);
    bytes_t d;
    int len;
    len = f_data_off(p) - 20;
    d = new[len];
    for (int i = 0; i < len; i++) d[i] = p[40+i];
    return d;
  endfunction

  localparam bit [7:0] F_FIN = 8'h01, F_SYN = 8'h02, F_RST = 8'h04,
                       F_PSH = 8'h08, F_ACK = 8'h10, F_ECE = 8'h40, F_CWR = 8'h80;

  function automatic string flags_str(input bit [7:0] f);
    string s = "";
    if (f & F_SYN) s = {s, "SYN,"};
    if (f & F_ACK) s = {s, "ACK,"};
    if (f & F_FIN) s = {s, "FIN,"};
    if (f & F_RST) s = {s, "RST,"};
    if (f & F_PSH) s = {s, "PSH,"};
    if (f & F_ECE) s = {s, "ECE,"};
    if (f & F_CWR) s = {s, "CWR,"};
    return s;
  endfunction

  function automatic void print_pkt(input string dir, input bytes_t p);
    if (tb_quiet) return;
    $display("[%0t] %s: %0d.%0d.%0d.%0d:%0d -> %0d.%0d.%0d.%0d:%0d [%s] seq=%0d ack=%0d win=%0d len=%0d",
      $time, dir,
      p[12], p[13], p[14], p[15], f_src_port(p),
      p[16], p[17], p[18], p[19], f_dst_port(p),
      flags_str(f_flags(p)), f_seq(p), f_ack(p), f_win(p), f_payload_len(p));
  endfunction

  //---------------------------------------------------------------------------
  // Checksum helpers
  //---------------------------------------------------------------------------
  function automatic bit [15:0] csum_finish(input bit [31:0] sum);
    bit [31:0] s = sum;
    while (s >> 16) s = (s & 32'hFFFF) + (s >> 16);
    return ~s[15:0];
  endfunction

  function automatic bit [15:0] ip_header_csum(input bytes_t p);
    bit [31:0] sum = 0;
    for (int i = 0; i < 20; i += 2)
      if (i != 10) sum += {p[i], p[i+1]};
    return csum_finish(sum);
  endfunction

  // TCP checksum over pseudo header + segment (checksum field skipped)
  function automatic bit [15:0] tcp_csum(input bytes_t p);
    bit [31:0] sum = 0;
    int tcp_len;
    tcp_len = f16(p, 2) - 20;
    sum += f16(p, 12); sum += f16(p, 14);   // src ip
    sum += f16(p, 16); sum += f16(p, 18);   // dst ip
    sum += 16'h0006;
    sum += tcp_len[15:0];
    for (int i = 0; i < tcp_len; i += 2) begin
      bit [15:0] w;
      w[15:8] = p[20+i];
      w[7:0]  = (i+1 < tcp_len) ? p[20+i+1] : 8'h00;
      if (i != 16) sum += w;   // tcp offset 16..17 = checksum field
    end
    return csum_finish(sum);
  endfunction

  function automatic void check_tcp_checksum(input bytes_t p);
    bit [15:0] expected = tcp_csum(p);
    bit [15:0] actual   = f16(p, 36);
    if (expected != actual) begin
      err_count++;
      $display("[%0t] TB-CHECK-FAIL: outgoing TCP checksum bad: got %h expected %h",
               $time, actual, expected);
    end
  endfunction

  //---------------------------------------------------------------------------
  // Packet builder (returns full IPv4 packet)
  //---------------------------------------------------------------------------
  function automatic bytes_t make_tcp(
      input bit [31:0] sip, input bit [31:0] dip,
      input bit [15:0] sp,  input bit [15:0] dp,
      input bit [31:0] seq, input bit [31:0] ack,
      input bit [7:0]  flags, input bit [15:0] win,
      input bytes_t opts, input bytes_t payload);
    bytes_t p;
    int optlen, hdrlen, totlen;
    bit [15:0] cs;
    optlen = (opts.size() + 3) / 4 * 4;
    hdrlen = 20 + optlen;
    totlen = 20 + hdrlen + payload.size();
    p = new[totlen];
    foreach (p[i]) p[i] = 8'h00;
    // IPv4 header
    // NOTE: concat-LHS assignment onto dynamic-array elements is broken in
    // xsim 2022.1 (only the first element gets written) - use per-byte stores.
    p[0] = 8'h45; p[1] = 8'h00;
    p[2] = totlen[15:8]; p[3] = totlen[7:0];
    p[8] = 8'h40;               // TTL
    p[9] = 8'h06;               // TCP
    p[12] = sip[31:24]; p[13] = sip[23:16]; p[14] = sip[15:8]; p[15] = sip[7:0];
    p[16] = dip[31:24]; p[17] = dip[23:16]; p[18] = dip[15:8]; p[19] = dip[7:0];
    cs = ip_header_csum(p);
    p[10] = cs[15:8]; p[11] = cs[7:0];
    // TCP header
    p[20] = sp[15:8]; p[21] = sp[7:0];
    p[22] = dp[15:8]; p[23] = dp[7:0];
    p[24] = seq[31:24]; p[25] = seq[23:16]; p[26] = seq[15:8]; p[27] = seq[7:0];
    p[28] = ack[31:24]; p[29] = ack[23:16]; p[30] = ack[15:8]; p[31] = ack[7:0];
    p[32] = (hdrlen / 4) << 4;
    p[33] = flags;
    p[34] = win[15:8]; p[35] = win[7:0];
    // options (pad with NOP=1)
    for (int i = 0; i < optlen; i++)
      p[40+i] = (i < opts.size()) ? opts[i] : 8'h01;
    // payload
    foreach (payload[i]) p[40+optlen+i] = payload[i];
    cs = tcp_csum(p);
    p[36] = cs[15:8]; p[37] = cs[7:0];
    return p;
  endfunction

  function automatic bytes_t no_bytes();
    bytes_t e; e = new[0]; return e;
  endfunction

  // ECN codepoint of the IP header (RFC 3168): 0 Not-ECT, 2 ECT(0), 3 CE
  function automatic bit [1:0] f_ecn(input bytes_t p); return p[1][1:0]; endfunction
  function automatic bytes_t with_ecn(input bytes_t p, input bit [1:0] ecn);
    bytes_t q;
    bit [15:0] cs;
    q = p;
    q[1] = {p[1][7:2], ecn};
    cs = ip_header_csum(q);
    q[10] = cs[15:8]; q[11] = cs[7:0];
    return q;
  endfunction

  function automatic bytes_t syn_options_sack();
    bytes_t o;
    o = new[12];
    o[0] = 8'h02; o[1] = 8'h04; o[2] = 8'h05; o[3] = 8'hB4;  // MSS 1460
    o[4] = 8'h04; o[5] = 8'h02;                              // SACK permitted
    o[6] = 8'h03; o[7] = 8'h03; o[8] = 8'h02;                // WS shift=2
    o[9] = 8'h01; o[10] = 8'h01; o[11] = 8'h01;              // NOP padding
    return o;
  endfunction

  function automatic bytes_t syn_options(input bit with_ws);
    bytes_t o;
    if (with_ws) begin
      o = new[8];
      o[0] = 8'h02; o[1] = 8'h04; o[2] = 8'h05; o[3] = 8'hB4;  // MSS 1460
      o[4] = 8'h03; o[5] = 8'h03; o[6] = 8'h02; o[7] = 8'h01;  // WS shift=2 + NOP
    end
    else begin
      o = new[4];
      o[0] = 8'h02; o[1] = 8'h04; o[2] = 8'h05; o[3] = 8'hB4;
    end
    return o;
  endfunction

  // scan TCP options of packet p for `kind`; returns 1 if present and its
  // first value byte (byte at offset+2) in val (0 for 1/2-byte options)
  function automatic bit find_option(input bytes_t p, input byte unsigned kind,
                                     output byte unsigned val);
    bytes_t o;
    int i;
    o = f_options(p);
    i = 0; val = 0;
    while (i < o.size()) begin
      if (o[i] == 8'h00) return 0;          // EOL
      if (o[i] == kind) begin
        if (o[i] == 8'h01) begin val = 0; return 1; end
        if (i+2 < o.size()) val = o[i+2];
        return 1;
      end
      if (o[i] == 8'h01) i++;               // NOP
      else if (i+1 < o.size() && o[i+1] >= 2) i += o[i+1];
      else return 0;                        // malformed
    end
    return 0;
  endfunction

  // extract the first SACK block (kind 5) from packet p
  function automatic bit get_sack_block(input bytes_t p,
                                        output bit [31:0] sstart,
                                        output bit [31:0] send_);
    bytes_t o;
    int i;
    o = f_options(p);
    i = 0; sstart = 0; send_ = 0;
    while (i < o.size()) begin
      if (o[i] == 8'h00) return 0;
      if (o[i] == 8'h01) begin i++; continue; end
      if (o[i] == 8'h05) begin
        if (i+9 < o.size()) begin
          sstart = {o[i+2], o[i+3], o[i+4], o[i+5]};
          send_  = {o[i+6], o[i+7], o[i+8], o[i+9]};
          return 1;
        end
        return 0;
      end
      if (i+1 < o.size() && o[i+1] >= 2) i += o[i+1];
      else return 0;
    end
    return 0;
  endfunction

  // extract up to two SACK blocks (kind 5); returns the block count (0/1/2)
  function automatic int get_sack_blocks(input bytes_t p,
                                         output bit [31:0] s0, output bit [31:0] e0,
                                         output bit [31:0] s1, output bit [31:0] e1);
    bytes_t o;
    int i;
    o = f_options(p);
    i = 0; s0 = 0; e0 = 0; s1 = 0; e1 = 0;
    while (i < o.size()) begin
      if (o[i] == 8'h00) return 0;
      if (o[i] == 8'h01) begin i++; continue; end
      if (o[i] == 8'h05) begin
        if (i+9 < o.size()) begin
          s0 = {o[i+2], o[i+3], o[i+4], o[i+5]};
          e0 = {o[i+6], o[i+7], o[i+8], o[i+9]};
          if (o[i+1] >= 8'h12 && i+17 < o.size()) begin
            s1 = {o[i+10], o[i+11], o[i+12], o[i+13]};
            e1 = {o[i+14], o[i+15], o[i+16], o[i+17]};
            return 2;
          end
          return 1;
        end
        return 0;
      end
      if (i+1 < o.size() && o[i+1] >= 2) i += o[i+1];
      else return 0;
    end
    return 0;
  endfunction

  // 12-byte option list with one SACK block: NOP NOP kind=5 len=10 start end
  function automatic bytes_t sack_opt(input bit [31:0] sstart, input bit [31:0] send_);
    bytes_t o;
    o = new[12];
    o[0] = 8'h01; o[1] = 8'h01; o[2] = 8'h05; o[3] = 8'h0A;
    o[4] = sstart[31:24]; o[5] = sstart[23:16]; o[6] = sstart[15:8]; o[7] = sstart[7:0];
    o[8] = send_[31:24];  o[9] = send_[23:16]; o[10] = send_[15:8]; o[11] = send_[7:0];
    return o;
  endfunction

  // 20-byte SYN option list with timestamps:
  // MSS | SACKperm | TS(kind8 len10 tsval tsecr=0) | WS shift=2 | NOP
  function automatic bytes_t ts_syn_options(input bit [31:0] tsval);
    bytes_t o;
    o = new[20];
    o[0] = 8'h02; o[1] = 8'h04; o[2] = 8'h05; o[3] = 8'hB4;   // MSS 1460
    o[4] = 8'h04; o[5] = 8'h02;                               // SACK permitted
    o[6] = 8'h08; o[7] = 8'h0A;                               // TS kind/len
    o[8]  = tsval[31:24]; o[9]  = tsval[23:16]; o[10] = tsval[15:8]; o[11] = tsval[7:0];
    o[12] = 8'h00; o[13] = 8'h00; o[14] = 8'h00; o[15] = 8'h00; // TSecr = 0
    o[16] = 8'h03; o[17] = 8'h03; o[18] = 8'h02;              // WS shift=2
    o[19] = 8'h01;                                            // NOP pad
    return o;
  endfunction

  // 12-byte option list: NOP NOP TS(kind8 len10 tsval tsecr)
  function automatic bytes_t ts_opt(input bit [31:0] tsval, input bit [31:0] tsecr);
    bytes_t o;
    o = new[12];
    o[0] = 8'h01; o[1] = 8'h01; o[2] = 8'h08; o[3] = 8'h0A;
    o[4] = tsval[31:24]; o[5] = tsval[23:16]; o[6] = tsval[15:8]; o[7] = tsval[7:0];
    o[8] = tsecr[31:24]; o[9] = tsecr[23:16]; o[10] = tsecr[15:8]; o[11] = tsecr[7:0];
    return o;
  endfunction

  // extract the timestamps option (kind 8) from packet p
  function automatic bit get_ts_option(input bytes_t p,
                                       output bit [31:0] tsval,
                                       output bit [31:0] tsecr);
    bytes_t o;
    int i;
    o = f_options(p);
    i = 0; tsval = 0; tsecr = 0;
    while (i < o.size()) begin
      if (o[i] == 8'h00) return 0;
      if (o[i] == 8'h01) begin i++; continue; end
      if (o[i] == 8'h08) begin
        if (i+9 < o.size()) begin
          tsval = {o[i+2], o[i+3], o[i+4], o[i+5]};
          tsecr = {o[i+6], o[i+7], o[i+8], o[i+9]};
          return 1;
        end
        return 0;
      end
      if (i+1 < o.size() && o[i+1] >= 2) i += o[i+1];
      else return 0;
    end
    return 0;
  endfunction

  // 20-byte option list with two SACK blocks: NOP NOP kind=5 len=18 s0 e0 s1 e1
  function automatic bytes_t sack_opt2(input bit [31:0] s0, input bit [31:0] e0,
                                       input bit [31:0] s1, input bit [31:0] e1);
    bytes_t o;
    o = new[20];
    o[0] = 8'h01; o[1] = 8'h01; o[2] = 8'h05; o[3] = 8'h12;
    o[4] = s0[31:24]; o[5] = s0[23:16]; o[6] = s0[15:8]; o[7] = s0[7:0];
    o[8] = e0[31:24]; o[9] = e0[23:16]; o[10] = e0[15:8]; o[11] = e0[7:0];
    o[12] = s1[31:24]; o[13] = s1[23:16]; o[14] = s1[15:8]; o[15] = s1[7:0];
    o[16] = e1[31:24]; o[17] = e1[23:16]; o[18] = e1[15:8]; o[19] = e1[7:0];
    return o;
  endfunction

  function automatic bytes_t gen_payload(input int len, input byte unsigned seed);
    bytes_t d;
    d = new[len];
    for (int i = 0; i < len; i++) d[i] = (seed + i) & 8'hFF;
    return d;
  endfunction

  //---------------------------------------------------------------------------
  // Network input driver
  //---------------------------------------------------------------------------
  task automatic net_send(input bytes_t p);
    int nbeats;
    nbeats = (p.size() + 7) / 8;
    print_pkt("NET->DUT", p);
    for (int b = 0; b < nbeats; b++) begin
      bit [63:0] d; bit [7:0] k;
      d = '0; k = '0;
      for (int i = 0; i < 8; i++) begin
        int idx;
        idx = b*8 + i;
        if (idx < p.size()) begin
          d[8*i +: 8] = p[idx];
          k[i] = 1'b1;
        end
      end
      s_tcp_tdata <= d; s_tcp_tkeep <= k; s_tcp_tstrb <= k;
      s_tcp_tlast <= (b == nbeats-1);
      s_tcp_tvalid <= 1;
      do @(posedge ap_clk); while (!s_tcp_tready);
    end
    s_tcp_tvalid <= 0; s_tcp_tlast <= 0;
    tb_info("net_send done");
  endtask

  //---------------------------------------------------------------------------
  // Wait / expect helpers
  //---------------------------------------------------------------------------
  task automatic wait_pkt(output bytes_t p, input int timeout_cycles, output bit ok);
    int n;
    n = 0; ok = 0;
    while (n < timeout_cycles) begin
      @(posedge ap_clk);
      n++;
      if (net_pkts.size() > 0) begin
        p = net_pkts.pop_front();
        ok = 1;
        return;
      end
    end
    p = no_bytes();
  endtask

  // wait for a packet with all `must` flags set; optionally skip pure ACKs
  task automatic expect_flags(input bit [7:0] must, input string what,
                              output bytes_t p, input int timeout_cycles,
                              input bit skip_pure_ack);
    bit ok;
    forever begin
      wait_pkt(p, timeout_cycles, ok);
      if (!ok) begin
        tb_error($sformatf("timeout waiting for %s", what));
        return;
      end
      if ((f_flags(p) & must) == must) begin
        tb_info($sformatf("got expected %s", what));
        return;
      end
      if (skip_pure_ack && (f_flags(p) == F_ACK) && f_payload_len(p) == 0) begin
        tb_info($sformatf("(skipping pure ACK while waiting for %s)", what));
        continue;
      end
      tb_error($sformatf("expected %s, got flags=%s", what, flags_str(f_flags(p))));
      return;
    end
  endtask

  task automatic wait_notif(output notif_t n, input int timeout_cycles, output bit ok);
    int cyc;
    cyc = 0; ok = 0;
    while (cyc < timeout_cycles) begin
      @(posedge ap_clk);
      cyc++;
      if (notif_q.size() > 0) begin
        n = notif_q.pop_front();
        ok = 1;
        return;
      end
    end
  endtask

  //---------------------------------------------------------------------------
  // App BFM tasks
  //---------------------------------------------------------------------------
  // listens on a port of one interface (default: the interface under test)
  task automatic app_listen(input bit [15:0] port, output bit ok, input int ifid = -1);
    int n;
    bit [1:0] lif;
    lif = (ifid < 0) ? tb_ifid[1:0] : ifid[1:0];
    listen_req_tdata <= {6'd0, lif, port}; listen_req_tvalid <= 1;
    do @(posedge ap_clk); while (!listen_req_tready);
    listen_req_tvalid <= 0;
    ok = 0; n = 0;
    while (n < 10000) begin
      @(posedge ap_clk); n++;
      if (listen_rsp_q.size() > 0) begin
        ok = listen_rsp_q.pop_front();
        return;
      end
    end
    tb_error("timeout waiting for listen response");
  endtask

  task automatic app_read(input bit [15:0] sid, input int len,
                          output byte unsigned data[$]);
    int n, start_bytes;
    n = 0;
    start_bytes = app_rx_bytes.size();
    rxreq_tdata[15:0]  <= sid;
    rxreq_tdata[31:16] <= len[15:0];
    rxreq_tvalid <= 1;
    do @(posedge ap_clk); while (!rxreq_tready);
    rxreq_tvalid <= 0;
    while (app_rx_bytes.size() < start_bytes + len && n < 100000) begin
      @(posedge ap_clk); n++;
    end
    if (app_rx_bytes.size() < start_bytes + len)
      tb_error($sformatf("app_read timeout: wanted %0d bytes, got %0d",
               len, app_rx_bytes.size() - start_bytes));
    data.delete();
    for (int i = start_bytes; i < app_rx_bytes.size(); i++)
      data.push_back(app_rx_bytes[i]);
  endtask

  // returns response (error==0 -> data actually sent)
  task automatic app_send(input bit [15:0] sid, input bytes_t data,
                          output txrsp_t rsp);
    int n;
    n = 0;
    txmeta_tdata[15:0]  <= sid;
    txmeta_tdata[31:16] <= data.size();
    txmeta_tvalid <= 1;
    do @(posedge ap_clk); while (!txmeta_tready);
    txmeta_tvalid <= 0;
    while (txrsp_q.size() == 0 && n < 100000) begin
      @(posedge ap_clk); n++;
    end
    if (txrsp_q.size() == 0) begin
      tb_error("app_send: timeout waiting for txDataRsp");
      rsp = '0; rsp.error = 2'b11;
      return;
    end
    rsp = txrsp_q.pop_front();
    if (rsp.error != 0) return;
    begin
      int nbeats;
      nbeats = (data.size() + 7) / 8;
      for (int b = 0; b < nbeats; b++) begin
        bit [63:0] d; bit [7:0] k;
        d = '0; k = '0;
        for (int i = 0; i < 8; i++) begin
          int idx;
          idx = b*8 + i;
          if (idx < data.size()) begin
            d[8*i +: 8] = data[idx];
            k[i] = 1'b1;
          end
        end
        txdata_tdata <= d; txdata_tkeep <= k; txdata_tstrb <= k;
        txdata_tlast <= (b == nbeats-1);
        txdata_tvalid <= 1;
        do @(posedge ap_clk); while (!txdata_tready);
      end
      txdata_tvalid <= 0; txdata_tlast <= 0;
    end
  endtask

  // opens from interface ifid (default: the interface the test runs on)
  task automatic app_open(input bit [31:0] ip_le, input bit [15:0] port, input int ifid = -1);
    open_req_tdata        <= '0;
    open_req_tdata[31:0]  <= ip_le;
    open_req_tdata[47:32] <= port;
    open_req_tdata[49:48] <= (ifid < 0) ? tb_ifid[1:0] : ifid[1:0];
    open_req_tvalid <= 1;
    do @(posedge ap_clk); while (!open_req_tready);
    open_req_tvalid <= 0;
  endtask

  task automatic app_close(input bit [15:0] sid);
    close_req_tdata <= sid; close_req_tvalid <= 1;
    do @(posedge ap_clk); while (!close_req_tready);
    close_req_tvalid <= 0;
  endtask

  //---------------------------------------------------------------------------
  // Peer connection state (single connection helper for tests)
  //---------------------------------------------------------------------------
  bit [31:0] peer_seq;      // next seq we will send
  bit [31:0] peer_ack;      // next expected byte from TOE (our ack)
  bit [15:0] peer_port;
  bit [15:0] toe_port;
  bit [15:0] peer_win = 16'hFFFF;

  task automatic peer_send_seg(input bit [7:0] flags, input bytes_t payload);
    bytes_t p;
    p = make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                 peer_seq, peer_ack, flags, peer_win, no_bytes(), payload);
    net_send(p);
  endtask

  // Passive-open handshake (TOE is server). Leaves peer_seq/peer_ack set.
  task automatic do_passive_handshake(input bit [15:0] lport, input bit [15:0] rport,
                                      input bit [31:0] init_seq = 32'h1000_0000);
    bytes_t p;
    bit [31:0] toe_iss;
    peer_port = rport; toe_port = lport;
    peer_seq  = init_seq;
    peer_win  = 16'hFFFF;
    // SYN ->
    p = make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                 peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes());
    net_send(p);
    // <- SYN-ACK (skip stray pure ACKs, e.g. window updates of earlier sessions)
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 50000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq + 1, $sformatf("SYN-ACK ack=%0d expected %0d", f_ack(p), peer_seq+1));
    tb_check(f_src_port(p) == lport, "SYN-ACK src port");
    tb_check(f_dst_port(p) == rport, "SYN-ACK dst port");
    tb_check(f_src_ip(p) == TOE_IP, $sformatf("SYN-ACK src ip %h expected %h", f_src_ip(p), TOE_IP));
    toe_iss  = f_seq(p);
    peer_ack = toe_iss + 1;
    peer_seq = peer_seq + 1;
    // ACK ->
    peer_send_seg(F_ACK, no_bytes());
    tb_info($sformatf("handshake complete, TOE ISS=%0d", toe_iss));
  endtask

  // passive handshake with RFC 7323 timestamps; peer_tsval is the TSval the
  // peer used on its SYN (subsequent segments should use larger values)
  task automatic do_ts_handshake(input bit [15:0] lport, input bit [15:0] rport,
                                 input bit [31:0] init_seq, input bit [31:0] peer_tsval,
                                 output bit [31:0] toe_tsval);
    bytes_t p;
    bit [31:0] toe_iss, tv, te;
    bit ok;
    peer_port = rport; toe_port = lport;
    peer_seq  = init_seq;
    peer_win  = 16'hFFFF;
    p = make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                 peer_seq, 0, F_SYN, 16'hFFFF, ts_syn_options(peer_tsval), no_bytes());
    net_send(p);
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 50000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq + 1, $sformatf("SYN-ACK ack=%0d expected %0d", f_ack(p), peer_seq+1));
    ok = get_ts_option(p, tv, te);
    tb_check(ok, "SYN-ACK carries a timestamps option");
    if (ok) begin
      tb_check(te == peer_tsval, $sformatf("SYN-ACK TSecr=%0d expected %0d", te, peer_tsval));
    end
    toe_tsval = tv;
    toe_iss  = f_seq(p);
    peer_ack = toe_iss + 1;
    peer_seq = peer_seq + 1;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win,
                      ts_opt(peer_tsval + 1, toe_tsval), no_bytes()));
    tb_info($sformatf("TS handshake complete, TOE ISS=%0d TSval=%0d", toe_iss, toe_tsval));
  endtask

  //---------------------------------------------------------------------------
  // Tests
  //---------------------------------------------------------------------------
  // NetRV patch 0004: after a reset every table owner clears its table, one entry per cycle;
  // the port tables (32768 entries) take longest
  localparam int TOE_CLEAR_CYCLES = 34000;

  // reset of a running TOE (the network soft reset of the U25 shell). The session lookup
  // (hash_table, outside the TOE) is reset together with it: forget the CAM model too.
  task automatic toe_soft_reset();
    ap_rst_n = 0;
    repeat (100) @(posedge ap_clk);
    cam.delete();
    notif_q.delete(); listen_rsp_q.delete(); net_pkts.delete();
    txrsp_q.delete(); rxmeta_q.delete(); openrsp_q.delete(); txspace_q.delete();
    ap_rst_n = 1;
    repeat (TOE_CLEAR_CYCLES) @(posedge ap_clk);
  endtask

  // soft reset with an established session: the TOE must forget the session and the listening
  // port. Before patch 0004 the session-ID allocator restarted while the state table kept the old
  // session ESTABLISHED, so the SYN of a new connection that got the same ID was answered with an
  // ACK of the old session instead of a SYN-ACK (seen on the U25 as host RSTs).
  task automatic test_soft_reset();
    bytes_t p, pay, d;
    bit ok;
    notif_t n;
    txrsp_t rsp;
    byte unsigned rdata[$];
    bit [15:0] sid;

    // 1) established session with data, left open
    app_listen(16'd80, ok);
    tb_check(ok, "listen(80) accepted");
    do_passive_handshake(16'd80, 16'd41020, 32'h1000_0000);
    if (err_count) return;
    pay = gen_payload(32, 8'h21);
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 32, "data of the first session");
    if (!ok) return;
    peer_seq += 32;
    app_read(n.sessionID, 32, rdata);
    repeat (5000) @(posedge ap_clk);

    // 2) soft reset
    toe_soft_reset();

    // 3) the listening port is forgotten: a SYN to port 80 gets a RST
    net_send(make_tcp(PEER_IP, TOE_IP, 16'd41021, 16'd80, 32'h2000_0000, 0, F_SYN, 16'hFFFF,
                      syn_options(1), no_bytes()));
    expect_flags(F_RST, "RST for a SYN to a port that is no longer listened on", p, 100000, 0);
    if (err_count) return;

    // 4) listen again, connect with the 4-tuple of the old session and a new ISN
    app_listen(16'd80, ok);
    tb_check(ok, "listen(80) accepted after the reset");
    do_passive_handshake(16'd80, 16'd41020, 32'h5000_0000);
    if (err_count) return;

    // 5) data in both directions on the new session
    pay = gen_payload(64, 8'h41);
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 100000, ok);
    tb_check(ok, "data notification of the new session");
    if (!ok) return;
    tb_check(n.length == 64, $sformatf("notification length=%0d expected 64", n.length));
    sid = n.sessionID;
    peer_seq += 64;
    app_read(sid, 64, rdata);
    tb_check(rdata.size() == 64, "app_read got 64 bytes");
    for (int i = 0; i < 64 && i < rdata.size(); i++)
      if (rdata[i] != pay[i]) begin
        tb_check(0, $sformatf("payload byte %0d mismatch: %h != %h", i, rdata[i], pay[i]));
        break;
      end
    expect_flags(F_ACK, "ACK of the new session's data", p, 300000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("data ACK ack=%0d expected %0d", f_ack(p), peer_seq));

    pay = gen_payload(100, 8'h61);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, $sformatf("app_send error=%0d", rsp.error));
    expect_flags(F_ACK, "data segment of the new session", p, 300000, 1);
    if (err_count) return;
    tb_check(f_seq(p) == peer_ack, $sformatf("TX seq=%0d expected %0d", f_seq(p), peer_ack));
    d = f_payload(p);
    tb_check(d.size() == 100, $sformatf("TX payload length=%0d expected 100", d.size()));
    for (int i = 0; i < 100 && i < d.size(); i++)
      if (d[i] != pay[i]) begin
        tb_check(0, $sformatf("TX byte %0d mismatch: %h != %h", i, d[i], pay[i]));
        break;
      end
    peer_ack += 100;
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
  endtask

  // NetRV patch 0005: the TX space notifications. Connection setup gives an init notification
  // (ackd = first byte position the application writes = ISS + 1) and the handshake ACK the
  // first window (initial congestion window + 1 MSS, below the peer's); every ACK then gives ackd and
  // min(congestion window, peer window); a zero window is reported and the write refused.
  // Positions are compared on their low 16 bits (the TOE gives them modulo its buffer size).
  // The SYN in LISTEN also gives one (ackd 0, not init) before the init notification: the TOE's
  // own table takes it and the init overwrites it.
  // index of the last notification with this init flag and ackd (low 16 bits), -1 if none
  // (xelab 2022.1 crashes on a part-select of a queue element's struct member: copy it first)
  function automatic int find_space(input bit want_init, input bit [15:0] ackd_lo);
    bit [31:0] a;
    for (int i = txspace_q.size() - 1; i >= 0; i--) begin
      a = txspace_q[i].ackd;
      if (txspace_q[i].init == want_init && a[15:0] == ackd_lo)
        return i;
    end
    return -1;
  endfunction

  task automatic test_tx_space();
    bytes_t p, pay;
    bit ok;
    txrsp_t rsp;
    bit [31:0] sp_win;
    bit [15:0] sid;
    int k;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80) accepted");
    do_passive_handshake(16'd80, 16'd41030, 32'h1000_0000);
    if (err_count) return;
    repeat (3000) @(posedge ap_clk);
    k = find_space(1, peer_ack[15:0]);
    tb_check(k >= 0, $sformatf("init notification with ackd = ISS + 1 (%0d)", peer_ack[15:0]));
    if (err_count) return;
    sid = txspace_q[k].sessionID;
    k = find_space(0, peer_ack[15:0]);
    ok = k >= 0 && txspace_q[k].sessionID == sid;
    sp_win = ok ? txspace_q[k].window : 32'hFFFF_FFFF;
    tb_check(ok, "notification for the handshake ACK");
    // initial window 14600, grown by one MSS by the handshake ACK (slow start)
    tb_check(sp_win == 14600 + 1460, $sformatf("first window %0d = initial congestion window 14600 + 1 MSS", sp_win));
    if (err_count) return;

    // 1000 bytes out, ACKed with a window of 250 << 2
    txspace_q.delete();
    pay = gen_payload(1000, 8'h31);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, $sformatf("app_send error=%0d", rsp.error));
    expect_flags(F_ACK, "data segment", p, 300000, 1);
    if (err_count) return;
    peer_ack += 1000;
    peer_win = 16'd250;
    peer_send_seg(F_ACK, no_bytes());
    repeat (3000) @(posedge ap_clk);
    k = find_space(0, peer_ack[15:0]);
    ok = k >= 0 && txspace_q[k].sessionID == sid;
    sp_win = ok ? txspace_q[k].window : 32'hFFFF_FFFF;
    tb_check(ok, "notification for the data ACK");
    tb_check(sp_win == 1000, $sformatf("window %0d = peer window 1000", sp_win));

    // zero window: reported, a write is refused
    txspace_q.delete();
    peer_win = 16'd0;
    peer_send_seg(F_ACK, no_bytes());
    repeat (3000) @(posedge ap_clk);
    k = find_space(0, peer_ack[15:0]);
    ok = k >= 0 && txspace_q[k].sessionID == sid;
    sp_win = ok ? txspace_q[k].window : 32'hFFFF_FFFF;
    tb_check(ok && sp_win == 0, $sformatf("zero window reported (%0d, window %0d)", ok, sp_win));
    app_send(sid, gen_payload(8, 8'h51), rsp);
    tb_check(rsp.error == 2, $sformatf("write refused in a zero window (error %0d)", rsp.error));

    // window opens again
    txspace_q.delete();
    peer_win = 16'hFFFF;
    peer_send_seg(F_ACK, no_bytes());
    repeat (3000) @(posedge ap_clk);
    k = find_space(0, peer_ack[15:0]);
    ok = k >= 0 && txspace_q[k].sessionID == sid;
    sp_win = ok ? txspace_q[k].window : 32'hFFFF_FFFF;
    tb_check(ok && sp_win != 0, $sformatf("window open again (%0d, window %0d)", ok, sp_win));
    app_send(sid, gen_payload(8, 8'h52), rsp);
    tb_check(rsp.error == 0, $sformatf("write accepted after the window opens (error %0d)", rsp.error));
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_passive_open();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80) accepted");

    do_passive_handshake(16'd80, 16'd41000);
    if (err_count) return;

    // --- peer sends 32B data ---
    pay = gen_payload(32, 8'h10);
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 100000, ok);
    tb_check(ok, "data notification received");
    if (!ok) return;
    tb_check(n.length == 32, $sformatf("notification length=%0d expected 32", n.length));
    tb_check(n.dstPort == 80, "notification dst port");
    sid = n.sessionID;
    peer_seq += 32;

    // app reads the data
    app_read(sid, 32, rdata);
    tb_check(rdata.size() == 32, "app_read got 32 bytes");
    for (int i = 0; i < 32 && i < rdata.size(); i++)
      if (rdata[i] != pay[i]) begin
        tb_check(0, $sformatf("payload byte %0d mismatch: %h != %h", i, rdata[i], pay[i]));
        break;
      end

    // expect (delayed) ACK covering the data
    expect_flags(F_ACK, "ACK of data", p, 300000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("data ACK ack=%0d expected %0d", f_ack(p), peer_seq));

    // --- peer closes: FIN ---
    peer_send_seg(F_FIN | F_ACK, no_bytes());
    peer_seq += 1;
    // TOE notifies app of close
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "close notification");
    // half-close: TOE ACKs the FIN and stays in CLOSE_WAIT
    expect_flags(F_ACK, "ACK of peer FIN", p, 400000, 0);
    if (err_count) return;
    tb_check((f_flags(p) & F_FIN) == 0, "no premature FIN from TOE (CLOSE_WAIT)");
    tb_check(f_ack(p) == peer_seq, $sformatf("FIN ACK ack=%0d expected %0d", f_ack(p), peer_seq));
    // app closes -> now the TOE sends its FIN
    app_close(sid);
    expect_flags(F_FIN, "FIN after app close", p, 400000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("FIN ack=%0d expected %0d", f_ack(p), peer_seq));
    peer_ack = f_seq(p) + f_payload_len(p) + 1;
    // final ACK ->
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic peer_ack_fin(input bytes_t fin_pkt);
    bytes_t p;
    // ACK of TOE FIN
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, f_seq(fin_pkt) + 1, F_ACK, peer_win,
                      no_bytes(), no_bytes()));
    // our FIN
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, f_seq(fin_pkt) + 1, F_FIN | F_ACK, peer_win,
                      no_bytes(), no_bytes()));
    peer_seq += 1;
    // TOE should ACK our FIN (goes to TIME_WAIT)
    expect_flags(F_ACK, "ACK of peer FIN (TIME_WAIT)", p, 400000, 0);
    if (!err_count)
      tb_check(f_ack(p) == peer_seq, $sformatf("TIME_WAIT ack=%0d expected %0d", f_ack(p), peer_seq));
  endtask

  task automatic test_active_open();
    bytes_t p, pay;
    bit ok;
    bit [31:0] toe_iss;
    bit [15:0] sid;
    txrsp_t rsp;
    openrsp_t orsp;
    int n;

    // app initiates connection to PEER_IP:60000
    // (openConnReq takes the IP in display/big-endian order, the port in host order)
    app_open(PEER_IP, 16'd60000);
    // <- SYN
    expect_flags(F_SYN, "SYN", p, 100000, 0);
    if (err_count) return;
    tb_check((f_flags(p) & F_ACK) == 0, "SYN has no ACK flag");
    tb_check(f_dst_ip(p) == PEER_IP, $sformatf("SYN dst ip %h expected %h", f_dst_ip(p), PEER_IP));
    tb_check(f_dst_port(p) == 16'd60000, $sformatf("SYN dst port %0d expected 60000", f_dst_port(p)));
    // check options: MSS + window scale expected
    begin
      bytes_t o;
      bit seen_mss, seen_ws;
      int i;
      o = f_options(p);
      seen_mss = 0; seen_ws = 0; i = 0;
      while (i < o.size()) begin
        if (o[i] == 8'h00) break;
        else if (o[i] == 8'h01) i++;
        else if (o[i] == 8'h02) begin
          seen_mss = 1;
          tb_check({o[i+2], o[i+3]} == MSS[15:0], "SYN MSS option value");
          i += 4;
        end
        else if (o[i] == 8'h03) begin seen_ws = 1; i += 3; end
        else i += (i+1 < o.size() && o[i+1] > 0) ? o[i+1] : 1;
      end
      tb_check(seen_mss, "SYN carries MSS option");
      tb_check(seen_ws, "SYN carries window-scale option");
    end
    toe_iss   = f_seq(p);
    toe_port  = f_src_port(p);
    peer_port = 16'd60000;
    peer_seq  = 32'h2000_0000;
    peer_ack  = toe_iss + 1;
    peer_win  = 16'hFFFF;
    // SYN-ACK ->
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_SYN | F_ACK, 16'hFFFF,
                      syn_options(1), no_bytes()));
    peer_seq += 1;
    // <- ACK
    expect_flags(F_ACK, "final ACK of 3WHS", p, 100000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, "3WHS ACK number");
    // open response to app
    n = 0;
    while (openrsp_q.size() == 0 && n < 50000) begin @(posedge ap_clk); n++; end
    tb_check(openrsp_q.size() > 0, "openConnRsp received");
    if (openrsp_q.size() == 0) return;
    orsp = openrsp_q.pop_front();
    tb_check(orsp.success != 0, "openConnRsp success");
    sid = orsp.sessionID;

    // --- app sends 64B ---
    pay = gen_payload(64, 8'hA0);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, $sformatf("app_send accepted (err=%0d)", rsp.error));
    expect_flags(F_ACK, "data segment", p, 300000, 0);
    if (err_count) return;
    tb_check(f_payload_len(p) == 64, $sformatf("data len=%0d expected 64", f_payload_len(p)));
    tb_check(f_seq(p) == peer_ack, "data seq");
    begin
      bytes_t d;
      d = f_payload(p);
      for (int i = 0; i < 64 && i < d.size(); i++)
        if (d[i] != pay[i]) begin
          tb_check(0, $sformatf("tx payload byte %0d mismatch %h != %h", i, d[i], pay[i]));
          break;
        end
    end
    peer_ack += 64;
    peer_send_seg(F_ACK, no_bytes());

    // --- app closes ---
    app_close(sid);
    expect_flags(F_FIN, "FIN after app close", p, 300000, 1);
    if (err_count) return;
    tb_check(f_seq(p) == peer_ack, "FIN seq");
    peer_ack_fin(p);
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_rx_out_of_order();
    bytes_t p, payA, payB;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41001);
    if (err_count) return;
    base_seq = peer_seq;

    payA = gen_payload(1000, 8'h20);
    payB = gen_payload(500, 8'h60);

`ifdef NO_RX_BYPASS
    // --- RX_DDR_BYPASS=0: single-gap OOO buffering ---
    // send segment B first (seq skips 1000 bytes) -> buffered as premature
    // data in DDR; dup-ACK sent; the internal length-0 notification is
    // filtered by rxAppNotificationDelayer, so the app sees nothing yet
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, payB);
    expect_flags(F_ACK, "dup ACK for OOO segment", p, 100000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq, $sformatf("dup ACK ack=%0d expected %0d (gap open)", f_ack(p), base_seq));
    tb_check(notif_q.size() == 0, "no app notification for buffered OOO segment");

    // segment A fills the gap exactly -> one notification covering A+B (1500B)
    peer_seq = base_seq;
    peer_send_seg(F_ACK, payA);
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 1500, $sformatf("gap-fill notified len=%0d expected 1500", n.length));
    if (!ok) return;
    sid = n.sessionID;
    peer_seq = base_seq + 1500;

    app_read(sid, 1500, rdata);
    tb_check(rdata.size() == 1500, "app_read got 1500 bytes");
    for (int i = 0; i < 1000 && i < rdata.size(); i++)
      if (rdata[i] != payA[i]) begin tb_check(0, "segment A payload mismatch"); break; end
    for (int i = 0; i < 500 && (1000+i) < rdata.size(); i++)
      if (rdata[1000+i] != payB[i]) begin tb_check(0, "segment B payload mismatch"); break; end
`else
    // --- RX_DDR_BYPASS=1: OOO segments are dropped ---
    // send segment B first (seq skips 1000 bytes) -> dropped in bypass mode
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, payB);
    // expect immediate dup-ACK with ack == base_seq (nothing accepted)
    expect_flags(F_ACK, "dup ACK for OOO segment", p, 100000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq, $sformatf("dup ACK ack=%0d expected %0d (OOO dropped)", f_ack(p), base_seq));
    tb_check(notif_q.size() == 0, "no app notification for OOO segment");

    // now send segment A in order -> accepted
    peer_seq = base_seq;
    peer_send_seg(F_ACK, payA);
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 1000, "in-order segment A notified");
    if (!ok) return;
    sid = n.sessionID;

    // resend segment B, now in order -> accepted
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, payB);
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 500, "retransmitted segment B notified");
    peer_seq = base_seq + 1500;

    app_read(sid, 1000, rdata);
    for (int i = 0; i < 1000 && i < rdata.size(); i++)
      if (rdata[i] != payA[i]) begin tb_check(0, "segment A payload mismatch"); break; end
    app_read(sid, 500, rdata);
    for (int i = 0; i < 500 && i < rdata.size(); i++)
      if (rdata[i] != payB[i]) begin tb_check(0, "segment B payload mismatch"); break; end
`endif
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_fast_retransmit();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq, d0_end;
    int got;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41002);
    if (err_count) return;

    // learn session id: peer sends 8B first
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;

    // app sends 5 x 1000B
    for (int i = 0; i < 5; i++) begin
      pay = gen_payload(1000, 8'h30 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
    end
    // collect the 5 data segments (skip delayed ACK of the 8B)
    got = 0; d0_seq = 0;
    while (got < 5) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1000) begin
        if (got == 0) d0_seq = f_seq(p);
        got++;
      end
    end
    d0_end = d0_seq + 1000;

    // 1 regular ACK for first segment, then 3 duplicate ACKs
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_end, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (100) @(posedge ap_clk);
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_end, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (50) @(posedge ap_clk);
    end

    // expect fast retransmission starting at d0_end (go-back-N)
    got = 0;
    while (got == 0) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout waiting for fast retransmit"); return; end
      if (f_payload_len(p) > 0) begin
        tb_check(f_seq(p) == d0_end,
          $sformatf("fast-rtx seq=%0d expected %0d", f_seq(p), d0_end));
        // 4000B outstanding: the first retransmitted MSS is not the last
        tb_check((f_flags(p) & F_PSH) == 0, "fast-rtx head segment has no PSH");
        got = 1;
      end
    end
    // ACK everything to clean up
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 5000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_rst_handling();
    bytes_t p;
    bit ok;
    notif_t n;

    // 1) data segment to a port nobody listens on -> RST from TOE
    net_send(make_tcp(PEER_IP, TOE_IP, 16'd50000, 16'd12345,
                      32'h0300_0000, 32'h0, F_ACK, 16'hFFFF,
                      no_bytes(), gen_payload(4, 8'h55)));
    expect_flags(F_RST, "RST for closed port", p, 100000, 0);
    if (err_count) return;

    // 2) established session + RST with seq == recvd -> session closed, app notified
    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41003);
    if (err_count) return;
    peer_send_seg(F_RST, no_bytes());
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "app notified of RST close");
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_zero_window();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41004);
    if (err_count) return;

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;

    // consume the delayed ACK of the 8B data
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // peer advertises zero window
    peer_win = 16'h0000;
    peer_send_seg(F_ACK, no_bytes());
    repeat (5000) @(posedge ap_clk);

    // app tries to send -> must be rejected (no window)
    pay = gen_payload(1000, 8'h77);
    app_send(sid, pay, rsp);
    tb_check(rsp.error != 0, $sformatf("send with zero window rejected (err=%0d)", rsp.error));
    begin
      wait_pkt(p, 30000, ok);
      if (ok && f_payload_len(p) > 0)
        tb_check(0, "TOE sent data despite zero window");
    end

    // window update
    peer_win = 16'h4000;
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, $sformatf("send after window update accepted (err=%0d)", rsp.error));
    // skip pure ACKs (e.g. the persist-resume probe fired on the window update)
    begin
      bit got_data = 0;
      while (!got_data) begin
        wait_pkt(p, 400000, ok);
        if (!ok) begin tb_error("timeout waiting for data after window update"); return; end
        if (f_payload_len(p) != 0) got_data = 1;
      end
    end
    tb_check(f_payload_len(p) == 1000, "1000B data segment after window opened");
    peer_win = 16'hFFFF;
    repeat (2000) @(posedge ap_clk);
  endtask

  // B4 regression (issue #31 + rxAppMemAccessBreakdown 64KB bug): memory
  // accesses that wrap the per-session 256KB circular buffer (or merely cross
  // a 64KB boundary on the legacy rx-app read splitter) must return correct
  // data.
  localparam int BUF_SIZE = 1 << 18;   // WINDOW_BITS = 18

  task automatic wrap_rx_subtest(input bit [15:0] rport, input bit [31:0] init_seq,
                                 input int dlen, input string what);
    bytes_t pay;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    do_passive_handshake(16'd80, rport, init_seq);
    if (err_count) return;
    pay = gen_payload(dlen, 8'h33);
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == dlen[15:0], {what, ": data notification"});
    if (!ok) return;
    peer_seq += dlen;
    app_read(n.sessionID, dlen, rdata);
    tb_check(rdata.size() == dlen, {what, ": read length"});
    for (int i = 0; i < dlen && i < rdata.size(); i++)
      if (rdata[i] != pay[i]) begin
        tb_check(0, $sformatf("%s: payload mismatch at byte %0d (%h != %h)",
                              what, i, rdata[i], pay[i]));
        break;
      end
    tb_info({what, ": data verified"});
  endtask

  task automatic test_buffer_wrap();
    bytes_t p;
    bit ok, found;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    int tries;
    bit [31:0] iss;
    bit [17:0] off;
    byte unsigned sent[$];
    bit [31:0] data_base;
    int got, rt_bytes;
    bytes_t pay;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

`ifdef NO_RX_BYPASS
    // --- RX side: peer seq crossing the 256KB buffer wrap ---
    wrap_rx_subtest(16'd42000, 32'h0003FF69, 400, "rx 256KB wrap");
    if (err_count) return;
    // --- RX side: crossing only a 64KB boundary (legacy splitter bug) ---
    wrap_rx_subtest(16'd42001, 32'h0000FF00, 400, "rx 64KB crossing");
    if (err_count) return;
`endif

    // --- TX side: find a connection whose TOE ISS lands just below the
    // 256KB boundary, then trigger go-back-N retransmission across the wrap ---
    tries = 0; found = 0;
    while (tries < 400 && !found) begin
      peer_port = 16'd43000 + tries[15:0];
      toe_port  = 16'd80;
      peer_seq  = 32'h5000_0000 + tries * 32'd100;
      peer_ack  = 0;
      peer_win  = 16'hFFFF;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes()));
      expect_flags(F_SYN | F_ACK, "SYN-ACK (ISS hunt)", p, 100000, 1);
      if (err_count) return;
      iss = f_seq(p);
      off = iss[17:0];
      peer_ack = iss + 1;
      peer_seq += 1;
      if (off > (BUF_SIZE - 5000) && off < (BUF_SIZE - 2000)) begin
        peer_send_seg(F_ACK, no_bytes());   // establish
        found = 1;
      end
      else begin
        peer_send_seg(F_RST, no_bytes());   // abort, free the session
        repeat (300) @(posedge ap_clk);
      end
      tries++;
    end
    tb_check(found, $sformatf("found ISS near buffer boundary after %0d tries", tries));
    if (!found) return;
    tb_info($sformatf("using ISS=%0d (offset %0d, %0d bytes below wrap)",
                      iss, off, BUF_SIZE - off));
    notif_q.delete();   // drop close notifications from aborted tries

    // learn session id: peer sends 8B
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;

    // app sends 4x1400B; payload stream crosses the buffer boundary
    data_base = iss + 1;
    sent.delete();
    for (int i = 0; i < 4; i++) begin
      pay = gen_payload(1400, 8'h50 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
      foreach (pay[j]) sent.push_back(pay[j]);
    end
    // collect the 4 original data segments
    got = 0;
    while (got < 4) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1400) got++;
    end

    // ACK first segment, then 3 dup ACKs -> fast retransmit replays from
    // ackd across the buffer wrap (DDR read gets split)
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, data_base + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (100) @(posedge ap_clk);
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, data_base + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (50) @(posedge ap_clk);
    end

    // verify every retransmitted byte against the original stream
    rt_bytes = 0;
    while (rt_bytes < 4200) begin
      bytes_t d;
      int soff;
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout waiting for retransmissions"); return; end
      if (f_payload_len(p) == 0) continue;
      d = f_payload(p);
      soff = f_seq(p) - data_base;
      tb_check(soff >= 0 && soff + d.size() <= 5600, "rtx segment within sent range");
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== sent[soff + i]) begin
          tb_check(0, $sformatf("rtx payload mismatch at stream offset %0d (%h != %h)",
                                soff + i, d[i], sent[soff + i]));
          return;
        end
      tb_info($sformatf("rtx segment seq-off=%0d len=%0d verified", soff, d.size()));
      rt_bytes += d.size();
    end

    // clean up: ACK everything
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, data_base + 5600, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // F4 regression: the peer's MSS option from its SYN must cap the size of
  // retransmitted segments (session MSS = min(peer MSS, local MSS)).
  task automatic test_mss_option();
    bytes_t p, opts, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] toe_iss, d0_seq;
    int got, rt_bytes;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // SYN with MSS = 536
    opts = new[8];
    opts[0]=8'h02; opts[1]=8'h04; opts[2]=8'h02; opts[3]=8'h18;   // MSS 536
    opts[4]=8'h03; opts[5]=8'h03; opts[6]=8'h02; opts[7]=8'h01;   // WS 2 + NOP
    peer_port = 16'd41070; toe_port = 16'd80;
    peer_seq  = 32'h6000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    toe_iss  = f_seq(p);
    peer_ack = toe_iss + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // app sends 1000B; since P1 the initial transmission is also segmented
    // by the session MSS (536+464); peer never ACKs it
    pay = gen_payload(1000, 8'h90);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send accepted");
    got = 0;
    d0_seq = 0;
    while (got < 1000) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for data segment"); return; end
      if (f_payload_len(p) == 0) continue;
      if (got == 0) d0_seq = f_seq(p);
      tb_check(f_payload_len(p) <= 536,
               $sformatf("initial segment len=%0d respects peer MSS 536", f_payload_len(p)));
      if (f_payload_len(p) > 536) return;
      got += f_payload_len(p);
    end

    // 3 dup ACKs (ack = snd_una) -> fast retransmit, now chunked by MSS 536
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_seq, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (50) @(posedge ap_clk);
    end
    rt_bytes = 0;
    while (rt_bytes < 1000) begin
      bytes_t d;
      int soff;
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout waiting for retransmissions"); return; end
      if (f_payload_len(p) == 0) continue;
      tb_check(f_payload_len(p) <= 536,
               $sformatf("rtx segment len=%0d respects peer MSS 536", f_payload_len(p)));
      if (f_payload_len(p) > 536) return;
      d = f_payload(p);
      soff = f_seq(p) - d0_seq;
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== pay[soff + i]) begin
          tb_check(0, $sformatf("rtx payload mismatch at offset %0d", soff + i));
          return;
        end
      rt_bytes += d.size();
    end
    tb_check(rt_bytes == 1000, "all 1000 bytes retransmitted in MSS-sized chunks");

    // clean up
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 1000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // P1 regression: an app write larger than the session MSS must be sent as
  // multiple MSS-sized segments read back from the TX buffer (previously it
  // went out as one oversized segment via the bypass stream).
  task automatic test_tx_segmentation();
    bytes_t p, opts, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] toe_iss, data_base;
    int got_bytes;
    bytes_t d;
    int soff;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // SYN with MSS = 536
    opts = new[8];
    opts[0]=8'h02; opts[1]=8'h04; opts[2]=8'h02; opts[3]=8'h18;   // MSS 536
    opts[4]=8'h03; opts[5]=8'h03; opts[6]=8'h02; opts[7]=8'h01;   // WS 2 + NOP
    peer_port = 16'd41080; toe_port = 16'd80;
    peer_seq  = 32'h7000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    toe_iss  = f_seq(p);
    peer_ack = toe_iss + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // oversized app write: 1400B > session MSS 536 -> 536+536+328
    data_base = toe_iss + 1;
    pay = gen_payload(1400, 8'hB0);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send 1400B accepted");
    got_bytes = 0;
    while (got_bytes < 1400) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout collecting segmented data"); return; end
      if (f_payload_len(p) == 0) continue;
      tb_check(f_payload_len(p) <= 536,
               $sformatf("segment len=%0d respects session MSS", f_payload_len(p)));
      if (f_payload_len(p) > 536) return;
      d = f_payload(p);
      soff = f_seq(p) - data_base;
      tb_check(soff == got_bytes, $sformatf("segment seq offset %0d contiguous (expect %0d)", soff, got_bytes));
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== pay[soff + i]) begin
          tb_check(0, $sformatf("segmented payload mismatch at offset %0d", soff + i));
          return;
        end
      // PSH only on the segment that completes the app write
      tb_check(((f_flags(p) & F_PSH) != 0) == (soff + d.size() == 1400),
               $sformatf("PSH %s on segment ending at %0d", (f_flags(p) & F_PSH) ? "set" : "clear", soff + d.size()));
      got_bytes += d.size();
    end
    tb_check(got_bytes == 1400, "all 1400 bytes sent in MSS-sized segments");
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, data_base + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));

    // bypass fast path must still work right after (arbiter not desynced)
    pay = gen_payload(100, 8'hC5);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send 100B accepted");
    got_bytes = 0;
    while (!got_bytes) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for 100B segment"); return; end
      if (f_payload_len(p) == 0) continue;
      tb_check(f_payload_len(p) == 100, "single 100B bypass segment");
      d = f_payload(p);
      tb_check(f_seq(p) == data_base + 1400, "100B segment seq");
      // PSH only on a segment that ends in a new 64 KB block of the sequence
      // space (not on every write: the receiver's GRO would flush per packet)
      begin
        bit [31:0] sq = f_seq(p);
        bit [31:0] se = sq + 100;
        tb_check(((f_flags(p) & F_PSH) != 0) == (se[31:16] != sq[31:16]),
                 $sformatf("PSH %s on the 100B single-segment write", (f_flags(p) & F_PSH) ? "set" : "clear"));
      end
      for (int i = 0; i < d.size() && i < 100; i++)
        if (d[i] !== pay[i]) begin
          tb_check(0, $sformatf("bypass payload mismatch at %0d", i));
          return;
        end
      got_bytes = 1;
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, data_base + 1500, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // P3 regression: RFC 5681 fast recovery. The congestion-window trajectory
  // is verified by probing the tx_sar_table BRAMs:
  //   IW10 (14600) -> +MSS on new ACK (16060) -> 3rd dup ACK enters recovery
  //   (ssthresh = flight/2 = 4900, cwnd = ssthresh+3*MSS = 9280) -> 4th dup
  //   inflates (+MSS = 10740) -> recovery-exit ACK deflates to ssthresh (4900).
  task automatic test_fast_recovery();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq;
    int got;
    int unsigned cw, ssth;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41100);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // IW10 = 14600, plus one slow-start increment from the handshake ACK
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 14600 + 1460, $sformatf("initial cwnd=%0d expected 16060 (IW10 + handshake ACK)", cw));

    // 8 x 1400B in flight
    for (int i = 0; i < 8; i++) begin
      pay = gen_payload(1400, 8'h30 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
    end
    got = 0;
    while (got < 8) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1400) begin
        if (got == 0) d0_seq = f_seq(p);
        got++;
      end
    end

    // new ACK for the first segment: slow start grows cwnd by one MSS
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 16060 + 1460, $sformatf("cwnd=%0d expected 17520 after slow-start +MSS", cw));

    // 3 duplicate ACKs -> fast recovery entry
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_seq + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    repeat (3000) @(posedge ap_clk);
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    cw   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(ssth == 4900, $sformatf("ssthresh=%0d expected 4900 (flight 9800 / 2)", ssth));
    tb_check(cw == 9280, $sformatf("cwnd=%0d expected 9280 (ssthresh + 3*MSS) on recovery entry", cw));

    // one more duplicate ACK -> window inflation
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 10740, $sformatf("cwnd=%0d expected 10740 (inflation +MSS)", cw));

    // full ACK -> recovery exit, cwnd deflates to ssthresh
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 11200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 4900, $sformatf("cwnd=%0d expected 4900 (deflated to ssthresh)", cw));

    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
    repeat (2000) @(posedge ap_clk);
  endtask

  // N1 regression: half-close. After the peer's FIN the session enters
  // CLOSE_WAIT: the application can keep sending data and the TOE's own FIN
  // goes out only when the app closes. Also exercises FIN_WAIT_1->FIN_WAIT_2
  // (peer keeps sending data after ACKing our FIN).
  task automatic test_half_close();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] fin_seq, data_seq;
    int base_deletes, nn;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- part 1: peer half-closes, app keeps sending ---
    do_passive_handshake(16'd80, 16'd41130);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    app_read(sid, 8, rdata); //drain so later reads start at fresh data
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    peer_send_seg(F_FIN | F_ACK, no_bytes());
    peer_seq += 1;
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "close notification (peer FIN)");
    // the ACK of the FIN must arrive with NO FIN from our side
    expect_flags(F_ACK, "ACK of peer FIN", p, 400000, 0);
    if (err_count) return;
    tb_check((f_flags(p) & F_FIN) == 0, "no FIN from TOE while in CLOSE_WAIT");
    tb_check(f_ack(p) == peer_seq, "FIN ACK number");

    // app can still send after the peer's FIN (this is the half-close)
    pay = gen_payload(500, 8'hE0);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send in CLOSE_WAIT accepted");
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout waiting for CLOSE_WAIT data"); return; end
      if (f_payload_len(p) == 500) ok = 1;
    end
    tb_check(f_ack(p) == peer_seq, "CLOSE_WAIT data acks the peer FIN");
    data_seq = f_seq(p);
    begin
      bytes_t d;
      d = f_payload(p);
      for (int i = 0; i < 500 && i < d.size(); i++)
        if (d[i] !== pay[i]) begin
          tb_check(0, $sformatf("CLOSE_WAIT payload mismatch at %0d", i));
          return;
        end
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, data_seq + 500, F_ACK, peer_win, no_bytes(), no_bytes()));

    // app closes -> FIN, peer ACKs -> LAST_ACK -> CLOSED (session released)
    base_deletes = cam_delete_count;
    app_close(sid);
    expect_flags(F_FIN, "FIN after app close", p, 400000, 1);
    if (err_count) return;
    tb_check(f_seq(p) == data_seq + 500, "FIN seq follows the CLOSE_WAIT data");
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, f_seq(p) + 1, F_ACK, peer_win, no_bytes(), no_bytes()));
    nn = 0;
    while (cam_delete_count == base_deletes && nn < 200000) begin
      @(posedge ap_clk); nn++;
    end
    tb_check(cam_delete_count > base_deletes, "session released after LAST_ACK");

    // --- part 2: we half-close first, peer keeps sending (FIN_WAIT_2) ---
    do_passive_handshake(16'd80, 16'd41131);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h02));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification (part 2)");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    app_read(sid, 8, rdata); //drain so the FIN_WAIT_2 read starts at fresh data
    expect_flags(F_ACK, "ACK of 8B (part 2)", p, 400000, 0);

    app_close(sid);
    expect_flags(F_FIN, "our FIN", p, 400000, 1);
    if (err_count) return;
    fin_seq = f_seq(p);
    // peer ACKs our FIN (no FIN of its own yet) -> FIN_WAIT_2
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, fin_seq + 1, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
    // peer keeps sending data; the TOE must accept and deliver it
    pay = gen_payload(300, 8'hF0);
    peer_ack = fin_seq + 1;
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 300000, ok);
    tb_check(ok && n.length == 300, "data delivered in FIN_WAIT_2");
    if (!ok) return;
    peer_seq += 300;
    app_read(sid, 300, rdata);
    for (int i = 0; i < 300 && i < rdata.size(); i++)
      if (rdata[i] != pay[i]) begin
        tb_check(0, $sformatf("FIN_WAIT_2 payload mismatch at %0d", i));
        break;
      end
    // finally the peer closes too -> TIME_WAIT ACK
    peer_send_seg(F_FIN | F_ACK, no_bytes());
    peer_seq += 1;
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout waiting for TIME_WAIT ACK"); return; end
      if ((f_flags(p) & F_ACK) && f_payload_len(p) == 0 && f_ack(p) == peer_seq) ok = 1;
    end
    tb_check(ok, "peer FIN acked (TIME_WAIT)");
    repeat (2000) @(posedge ap_clk);
  endtask

  // S2 regression: SACK blocks from the peer suppress retransmission of the
  // already-received range - selective retransmit instead of pure go-back-N.
  task automatic test_sack_selective_rtx();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0;
    int got, rt_bytes, soff;
    bytes_t d;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    peer_port = 16'd41120; toe_port = 16'd80;
    peer_seq  = 32'h9000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // --- scenario A: first segment lost, peer SACKs [d0+1000, d0+4000) ---
    for (int i = 0; i < 4; i++) begin
      pay = gen_payload(1000, 8'h40 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send A%0d accepted", i));
    end
    got = 0;
    while (got < 4) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout collecting A data"); return; end
      if (f_payload_len(p) == 1000) begin
        if (got == 0) d0 = f_seq(p);
        got++;
      end
    end
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0, F_ACK, peer_win,
                        sack_opt(d0 + 1000, d0 + 4000), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    rt_bytes = 0;
    while (rt_bytes < 1000) begin
      wait_pkt(p, 500000, ok2);
      if (!ok2) begin tb_error("timeout waiting for selective rtx (A)"); return; end
      if (f_payload_len(p) == 0) continue;
      soff = f_seq(p) - d0;
      tb_check(soff >= 0 && soff + f_payload_len(p) <= 1000,
               $sformatf("rtx seq-off=%0d len=%0d stays outside the SACKed range",
                         soff, f_payload_len(p)));
      if (soff < 0 || soff + f_payload_len(p) > 1000) return;
      rt_bytes += f_payload_len(p);
    end
    tb_check(rt_bytes == 1000, "exactly the missing 1000B retransmitted (A)");
    // no further data may follow (the SACKed 3000B must not be resent)
    got = 0;
    while (!got) begin
      wait_pkt(p, 200000, ok2);
      if (!ok2) got = 1;
      else if (f_payload_len(p) != 0) begin
        tb_check(0, $sformatf("unexpected rtx of SACKed data at seq-off=%0d", f_seq(p) - d0));
        return;
      end
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 4000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);

    // --- scenario B: middle hole, peer SACKs [b+1000, b+3000) ---
    // fresh connection: scenario A's recovery correctly deflated cwnd to
    // ssthresh (2000), which would reject 4 back-to-back 1000B writes
    begin
      bit [31:0] b;
      peer_port = 16'd41121;
      peer_seq  = 32'h9100_0000; peer_win = 16'hFFFF;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
      expect_flags(F_SYN | F_ACK, "SYN-ACK (B)", p, 100000, 1);
      if (err_count) return;
      peer_ack = f_seq(p) + 1;
      peer_seq += 1;
      peer_send_seg(F_ACK, no_bytes());
      peer_send_seg(F_ACK, gen_payload(8, 8'h02));
      wait_notif(n, 200000, ok);
      tb_check(ok, "data notification (B)");
      if (!ok) return;
      sid = n.sessionID;
      peer_seq += 8;
      expect_flags(F_ACK, "ACK of 8B (B)", p, 400000, 0);
      for (int i = 0; i < 4; i++) begin
        pay = gen_payload(1000, 8'h80 + i[7:0]);
        app_send(sid, pay, rsp);
        tb_check(rsp.error == 0, $sformatf("app_send B%0d accepted", i));
      end
      got = 0;
      while (got < 4) begin
        wait_pkt(p, 400000, ok2);
        if (!ok2) begin tb_error("timeout collecting B data"); return; end
        if (f_payload_len(p) == 1000) begin
          if (got == 0) b = f_seq(p);
          got++;
        end
      end
      for (int i = 0; i < 3; i++) begin
        net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                          peer_seq, b, F_ACK, peer_win,
                          sack_opt(b + 1000, b + 3000), no_bytes()));
        repeat (100) @(posedge ap_clk);
      end
      rt_bytes = 0;
      while (rt_bytes < 2000) begin
        wait_pkt(p, 500000, ok2);
        if (!ok2) begin tb_error("timeout waiting for selective rtx (B)"); return; end
        if (f_payload_len(p) == 0) continue;
        soff = f_seq(p) - b;
        tb_check((soff >= 0 && soff + f_payload_len(p) <= 1000) ||
                 (soff >= 3000 && soff + f_payload_len(p) <= 4000),
                 $sformatf("rtx seq-off=%0d len=%0d avoids the SACKed hole",
                           soff, f_payload_len(p)));
        if (!((soff >= 0 && soff + f_payload_len(p) <= 1000) ||
              (soff >= 3000 && soff + f_payload_len(p) <= 4000))) return;
        rt_bytes += f_payload_len(p);
      end
      tb_check(rt_bytes == 2000, "both unSACKed regions retransmitted (B)");
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, b + 4000, F_ACK, peer_win, no_bytes(), no_bytes()));
    end
    repeat (2000) @(posedge ap_clk);
  endtask

  // F3 regression: a FIN carrying no ACK flag must still close the
  // connection (it previously fell into the ignored default flag case).
  task automatic test_pure_fin_close();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41060);
    if (err_count) return;

    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 8, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // pure FIN (ACK flag clear)
    peer_send_seg(F_FIN, no_bytes());
    peer_seq += 1;
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "close notification for pure FIN");
    // half-close: ACK only, FIN comes after the app closes
    expect_flags(F_ACK, "ACK of pure FIN", p, 400000, 0);
    if (err_count) return;
    tb_check((f_flags(p) & F_FIN) == 0, "no premature FIN (CLOSE_WAIT)");
    tb_check(f_ack(p) == peer_seq, "FIN ACK number");
    app_close(sid);
    expect_flags(F_FIN, "FIN after app close", p, 400000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, "TOE FIN acks the peer FIN");
    peer_ack = f_seq(p) + 1;
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
  endtask

  // F1 regression: after the application drains the receive buffer, the TOE
  // must send a window-update ACK on its own (previously the peer could only
  // recover from a shrunken/zero window via its persist timer - issue #21).
  task automatic test_window_update();
    bytes_t p, pay;
    bit ok, got_ack;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [15:0] w_before, w_after;
    int nn;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41040);
    if (err_count) return;

    // peer sends 3 x 1400B; app does NOT read yet
    for (int i = 0; i < 3; i++) begin
      pay = gen_payload(1400, 8'h60 + i[7:0]);
      peer_send_seg(F_ACK, pay);
      wait_notif(n, 200000, ok);
      tb_check(ok && n.length == 1400, $sformatf("segment %0d notified", i));
      if (!ok) return;
      peer_seq += 1400;
    end
    sid = n.sessionID;

    // collect ACK covering all 4200B and note the shrunken window
    got_ack = 0; w_before = 16'hFFFF;
    while (!got_ack) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for ACK of 4200B"); return; end
      if ((f_flags(p) & F_ACK) && f_ack(p) == peer_seq) begin
        w_before = f_win(p);
        got_ack = 1;
      end
    end
    tb_check(w_before < 16'hFFFF, $sformatf("window shrunk to %0d while data unread", w_before));

    // drain any remaining queued packets
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());

    // app reads everything (one read per notification - required in the
    // RX_DDR_BYPASS build where data is delivered per packet boundary).
    // The window was far above half the buffer: no window-update ACK of its
    // own (one per read defeated the delayed ACK); zero_window covers the
    // update after the window was low.
    for (int i = 0; i < 3; i++) begin
      app_read(sid, 1400, rdata);
      tb_check(rdata.size() == 1400, $sformatf("app_read %0d got 1400 bytes", i));
    end
    got_ack = 0;
    nn = 0;
    while (!got_ack && nn < 3) begin
      wait_pkt(p, 100000, ok);
      if (!ok) break;
      if ((f_flags(p) & F_ACK) && f_payload_len(p) == 0 && f_win(p) > w_before)
        got_ack = 1;
      nn++;
    end
    tb_check(!got_ack, "no window-update ACK of its own while the window is above half the buffer");

    // the ACK of the next data carries the reopened window
    pay = gen_payload(1400, 8'h70);
    peer_send_seg(F_ACK, pay);
    peer_seq += 1400;
    got_ack = 0;
    while (!got_ack) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for the ACK of the next data"); return; end
      if ((f_flags(p) & F_ACK) && f_ack(p) == peer_seq) begin
        w_after = f_win(p);
        got_ack = 1;
      end
    end
    tb_check(w_after > w_before, $sformatf("data ACK carries the reopened window: %0d -> %0d", w_before, w_after));

`ifdef NO_RX_BYPASS
    // (RX_DDR_BYPASS=0 only: the bypass FIFO cannot hold such a backlog)
    // More than half the buffer unread (96 x 1400B of 256KB), then the app
    // reads: now the window update goes out on its own (without it a peer
    // that saw a small window had to wait for its persist timer).
    app_read(sid, 1400, rdata);
    for (int i = 0; i < 96; i++) begin
      pay = gen_payload(1400, i[7:0]);
      peer_send_seg(F_ACK, pay);
      wait_notif(n, 200000, ok);
      tb_check(ok && n.length == 1400, $sformatf("backlog segment %0d notified", i));
      if (!ok) return;
      peer_seq += 1400;
    end
    got_ack = 0; w_before = 16'hFFFF;
    while (!got_ack) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for the ACK of the backlog"); return; end
      if ((f_flags(p) & F_ACK) && f_ack(p) == peer_seq) begin
        w_before = f_win(p);
        got_ack = 1;
      end
    end
    flush_net(20000);
    for (int i = 0; i < 96; i++) begin
      app_read(sid, 1400, rdata);
      if (rdata.size() != 1400) begin tb_check(0, $sformatf("backlog read %0d got %0d bytes", i, rdata.size())); return; end
    end
    got_ack = 0;
    nn = 0;
    while (!got_ack && nn < 200) begin
      wait_pkt(p, 400000, ok);
      if (!ok) break;
      if ((f_flags(p) & F_ACK) && f_payload_len(p) == 0 && f_win(p) > w_before) begin
        w_after = f_win(p);
        got_ack = 1;
      end
      nn++;
    end
    tb_check(got_ack, "window-update ACK sent after the app drained a window below half the buffer");
    if (got_ack)
      tb_info($sformatf("window update: %0d -> %0d", w_before, w_after));
`endif
    repeat (2000) @(posedge ap_clk);
  endtask

`ifdef NO_RX_BYPASS
  // S1 regression (RFC 2018): SACK-Permitted negotiation on the handshake and
  // one SACK block on duplicate ACKs while the single receive gap is open.
  task automatic test_sack_rx_gen();
    bytes_t p, opts, stream_data, segA, segB, segC;
    bit ok, found;
    byte unsigned val;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq, sstart, send_;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- connection WITH SACK-Permitted ---
    peer_port = 16'd41110; toe_port = 16'd80;
    peer_seq  = 32'h8000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    found = find_option(p, 8'h04, val);
    tb_check(found, "SYN-ACK echoes SACK-Permitted");
    found = find_option(p, 8'h03, val);
    tb_check(found, "SYN-ACK still carries WS");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    base_seq = peer_seq;

    stream_data = gen_payload(2000, 8'hD0);
    segA = new[1000]; for (int i = 0; i < 1000; i++) segA[i] = stream_data[i];
    segB = new[500];  for (int i = 0; i < 500;  i++) segB[i] = stream_data[1000+i];
    segC = new[500];  for (int i = 0; i < 500;  i++) segC[i] = stream_data[1500+i];

    // OOO segment B opens a gap -> dup ACK with SACK block [B, B+500)
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, segB);
    expect_flags(F_ACK, "dup ACK (gap open)", p, 200000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq, "dup ACK number");
    found = get_sack_block(p, sstart, send_);
    tb_check(found, "dup ACK carries a SACK block");
    if (found) begin
      tb_check(sstart == base_seq + 1000 && send_ == base_seq + 1500,
               $sformatf("SACK block [%0d,%0d) expected [%0d,%0d)",
                         sstart, send_, base_seq+1000, base_seq+1500));
    end

    // contiguous OOO segment C extends the buffered range -> block grows
    peer_seq = base_seq + 1500;
    peer_send_seg(F_ACK, segC);
    expect_flags(F_ACK, "dup ACK (gap extended)", p, 200000, 0);
    if (err_count) return;
    found = get_sack_block(p, sstart, send_);
    tb_check(found, "second dup ACK carries a SACK block");
    if (found) begin
      tb_check(sstart == base_seq + 1000 && send_ == base_seq + 2000,
               $sformatf("SACK block [%0d,%0d) expected [%0d,%0d)",
                         sstart, send_, base_seq+1000, base_seq+2000));
    end

    // fill the gap -> combined notification, subsequent ACKs carry no SACK
    peer_seq = base_seq;
    peer_send_seg(F_ACK, segA);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 2000, "combined 2000B notified after gap fill");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq = base_seq + 2000;
    expect_flags(F_ACK, "ACK after gap fill", p, 400000, 0);
    if (err_count) return;
    found = get_sack_block(p, sstart, send_);
    tb_check(!found, "no SACK block once the gap is closed");
    app_read(sid, 2000, rdata);
    tb_check(rdata.size() == 2000, "read 2000 bytes");
    for (int i = 0; i < 2000 && i < rdata.size(); i++)
      if (rdata[i] != stream_data[i]) begin
        tb_check(0, $sformatf("data mismatch at byte %0d", i));
        break;
      end

    // --- connection WITHOUT SACK-Permitted: no SACK blocks may appear ---
    do_passive_handshake(16'd80, 16'd41111);
    if (err_count) return;
    base_seq = peer_seq;
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, segB);
    expect_flags(F_ACK, "dup ACK (no-SACK session)", p, 200000, 1);
    if (err_count) return;
    found = get_sack_block(p, sstart, send_);
    tb_check(!found, "no SACK block on a session without SACK-Permitted");
    // clean up the gap
    peer_seq = base_seq;
    peer_send_seg(F_ACK, gen_payload(1000, 8'h11));
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1500, "no-SACK session still reassembles");
    repeat (2000) @(posedge ap_clk);
  endtask

  // F2 regression: (A) a segment far beyond the advertised window used to be
  // accepted through a WINDOW_BITS-truncated check and aliased onto valid
  // buffer content, corrupting unread data; (B) OOO segments whose sequence
  // numbers cross the 2^32 wrap were mis-dropped by plain 32-bit compares.
  task automatic test_seq_window_check();
    bytes_t p, payA, stream_data, segA, segB;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- subtest A: far-future segment must not alias onto buffered data ---
    do_passive_handshake(16'd80, 16'd41050);
    if (err_count) return;
    base_seq = peer_seq;
    payA = gen_payload(1000, 8'hA5);
    peer_send_seg(F_ACK, payA);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1000, "in-order segment notified");
    if (!ok) return;
    sid = n.sessionID;
    // segment one full buffer size ahead - same physical offset as payA
    peer_seq = base_seq + BUF_SIZE;
    peer_send_seg(F_ACK, gen_payload(500, 8'hEE));
    expect_flags(F_ACK, "dup ACK for out-of-window segment", p, 200000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq + 1000, "ACK covers only in-order data");
    peer_seq = base_seq + 1000;
    // unread data must be intact (pre-fix: first 500B overwritten with 0xEE..)
    app_read(sid, 1000, rdata);
    for (int i = 0; i < 1000 && i < rdata.size(); i++)
      if (rdata[i] != payA[i]) begin
        tb_check(0, $sformatf("buffered data corrupted at byte %0d (%h != %h)",
                              i, rdata[i], payA[i]));
        break;
      end
    tb_info("subtest A done: no aliasing of out-of-window segment");

    // --- subtest B: OOO reassembly across the 2^32 sequence wrap ---
    do_passive_handshake(16'd80, 16'd41051, 32'hFFFFFE00);
    if (err_count) return;
    base_seq = peer_seq;   // 0xFFFFFE01
    stream_data = gen_payload(1500, 8'h5A);
    segA = new[1000]; for (int i = 0; i < 1000; i++) segA[i] = stream_data[i];
    segB = new[500];  for (int i = 0; i < 500;  i++) segB[i] = stream_data[1000+i];
    peer_seq = base_seq + 1000;   // wraps past 2^32
    peer_send_seg(F_ACK, segB);
    expect_flags(F_ACK, "dup ACK (wrap OOO gap open)", p, 200000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq, "gap-open ACK number");
    tb_check(notif_q.size() == 0, "no notification for wrapped OOO segment");
    peer_seq = base_seq;
    peer_send_seg(F_ACK, segA);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1500, "combined 1500B notified across seq wrap");
    if (!ok) return;
    peer_seq = base_seq + 1500;
    app_read(n.sessionID, 1500, rdata);
    tb_check(rdata.size() == 1500, "read 1500 bytes");
    for (int i = 0; i < 1500 && i < rdata.size(); i++)
      if (rdata[i] != stream_data[i]) begin
        tb_check(0, $sformatf("wrap reassembly mismatch at byte %0d", i));
        break;
      end
    repeat (2000) @(posedge ap_clk);
  endtask

  // B6 regression: with a gap open, a retransmitted segment that starts at
  // recvd but OVERLAPS the buffered premature data (seq+len > offset) hit a
  // branchless path in rx_engine - no SAR update, no drop token - wedging
  // rxPackageDropper and the whole RX data path permanently.
  task automatic test_rx_ooo_overlap();
    bytes_t p, stream_data, segA, segB, segC;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41020);
    if (err_count) return;
    base_seq = peer_seq;

    // consistent byte stream: A' = S[0:1200), B = S[1000:1500)
    stream_data = gen_payload(1500, 8'h70);
    segA = new[1200]; for (int i = 0; i < 1200; i++) segA[i] = stream_data[i];
    segB = new[500];  for (int i = 0; i < 500;  i++) segB[i] = stream_data[1000+i];

    // open a gap: B at base+1000
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, segB);
    expect_flags(F_ACK, "dup ACK (gap open)", p, 100000, 0);
    if (err_count) return;

    // overlapping retransmission: A' at base, len 1200 (> offset by 200)
    peer_seq = base_seq;
    peer_send_seg(F_ACK, segA);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1500, $sformatf("overlap fill notified len=%0d expected 1500",
                                               ok ? n.length : 16'd0));
    if (!ok) return;
    sid = n.sessionID;
    peer_seq = base_seq + 1500;

    app_read(sid, 1500, rdata);
    tb_check(rdata.size() == 1500, "read 1500 bytes");
    for (int i = 0; i < 1500 && i < rdata.size(); i++)
      if (rdata[i] != stream_data[i]) begin
        tb_check(0, $sformatf("stream mismatch at byte %0d (%h != %h)",
                              i, rdata[i], stream_data[i]));
        break;
      end

    // RX path must still be alive: one more in-order segment
    segC = gen_payload(100, 8'hC0);
    peer_send_seg(F_ACK, segC);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 100, "rx path alive after overlap handling");
    repeat (2000) @(posedge ap_clk);
  endtask

  // NetRV patch regression: filling a gap that makes >= 64 KiB contiguous at once.
  // appNotification.length is 16 bits; the merged length must not wrap (data would never be notified).
  task automatic test_big_gap_fill();
    bytes_t p, stream_data, seg;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq;
    int total, first, notified, nnotif, got, off, len;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41040);
    if (err_count) return;
    base_seq = peer_seq;
    first = 1000;
    total = first + 56 * 1460;                    // 82,760 bytes: the fill makes all of it contiguous
    stream_data = gen_payload(total, 8'h3C);

    // everything but the first 1000 bytes, in order (one gap)
    for (int k = 0; k < 56; k++) begin
      seg = new[1460];
      for (int i = 0; i < 1460; i++) seg[i] = stream_data[first + k*1460 + i];
      peer_seq = base_seq + first + k*1460;
      peer_send_seg(F_ACK, seg);
      repeat (400) @(posedge ap_clk);
    end
    flush_net(20000);
    tb_check(notif_q.size() == 0, "no notification while the gap is open");

    // fill the gap
    seg = new[first];
    for (int i = 0; i < first; i++) seg[i] = stream_data[i];
    peer_seq = base_seq;
    peer_send_seg(F_ACK, seg);
    notified = 0; nnotif = 0;
    while (notified < total) begin
      wait_notif(n, 400000, ok);
      if (!ok) break;
      if (nnotif == 0) sid = n.sessionID;
      notified += n.length; nnotif++;
    end
    tb_check(notified == total, $sformatf("gap fill notified %0d bytes in %0d notifications, expected %0d",
                                          notified, nnotif, total));
    if (notified != total) return;
    peer_seq = base_seq + total;

    // read everything back (requests of at most 32 KiB) and compare
    off = 0;
    while (off < total) begin
      len = (total - off > 32768) ? 32768 : total - off;
      app_read(sid, len, rdata);
      if (rdata.size() != len) begin tb_check(0, $sformatf("read %0d of %0d bytes at %0d", rdata.size(), len, off)); return; end
      for (int i = 0; i < len; i++)
        if (rdata[i] != stream_data[off + i]) begin
          tb_check(0, $sformatf("stream mismatch at byte %0d", off + i));
          return;
        end
      off += len;
    end
    tb_info($sformatf("big gap fill: %0d bytes in %0d notifications", total, nnotif));
    repeat (2000) @(posedge ap_clk);
  endtask
`endif


  // VEK385 feedback: an application that does not take the next notification before its read
  // request has been accepted (notification -> read request -> next notification, one at a time).
  // The TOE must accept the read request while notifications are waiting at its output.
  task automatic test_rx_notif_stall();
    bytes_t stream_data, seg;
    bit ok, accepted, sent;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base_seq;
    int total, notified, off, len, cyc, start_bytes;
    localparam int NSEG = 48;
    localparam int SLEN = 100;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41050);
    if (err_count) return;
    base_seq = peer_seq;
    total = NSEG * SLEN;
    stream_data = gen_payload(total, 8'h5A);

    // first segment: its notification gives the session
    seg = new[SLEN];
    for (int i = 0; i < SLEN; i++) seg[i] = stream_data[i];
    peer_seq = base_seq;
    peer_send_seg(F_ACK, seg);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == SLEN, "first data notification");
    if (!ok) return;
    sid = n.sessionID;
    notified = n.length;

    // the application stops taking notifications; the peer keeps sending. The TOE stops
    // taking segments once its notification FIFOs are full, so the sender runs on its own
    notif_tready <= 0;
    sent = 0;
    fork
      begin
        bytes_t sg;
        sg = new[SLEN];
        for (int k = 1; k < NSEG; k++) begin
          for (int i = 0; i < SLEN; i++) sg[i] = stream_data[k*SLEN + i];
          peer_seq = base_seq + k*SLEN;
          peer_send_seg(F_ACK, sg);
          repeat (300) @(posedge ap_clk);
        end
        peer_seq = base_seq + total;
        sent = 1;
      end
    join_none
    repeat (NSEG * 500 + 20000) @(posedge ap_clk);
    tb_check(notif_tvalid, "notifications are waiting at the output");
    tb_info($sformatf("sender %s", sent ? "finished" : "held by the TOE"));

    // read request for the first notification, notifications still not taken
    start_bytes = app_rx_bytes.size();
    rxreq_tdata[15:0]  <= sid;
    rxreq_tdata[31:16] <= SLEN;
    rxreq_tvalid <= 1;
    accepted = 0; cyc = 0;
    while (cyc < 50000) begin
      @(posedge ap_clk); cyc++;
      if (rxreq_tready) begin accepted = 1; break; end
    end
    rxreq_tvalid <= 0;
    tb_check(accepted, "read request accepted while notifications are not taken");
    if (accepted) begin
      cyc = 0;
      while (app_rx_bytes.size() < start_bytes + SLEN && cyc < 100000) begin @(posedge ap_clk); cyc++; end
      tb_check(app_rx_bytes.size() == start_bytes + SLEN, "data of the first read while notifications are not taken");
    end

    // the application takes notifications again: nothing was lost
    notif_tready <= 1;
    cyc = 0;
    while (!sent && cyc < 400000) begin @(posedge ap_clk); cyc++; end
    tb_check(sent, "all segments sent");
    if (!sent) return;
    while (notified < total) begin
      wait_notif(n, 400000, ok);
      if (!ok) break;
      notified += n.length;
    end
    tb_check(notified == total, $sformatf("notified %0d bytes, expected %0d", notified, total));
    if (!accepted || notified != total) return;
    for (int i = 0; i < SLEN; i++)
      if (app_rx_bytes[start_bytes + i] != stream_data[i]) begin
        tb_check(0, $sformatf("stream mismatch at byte %0d", i)); return;
      end
    off = SLEN;
    while (off < total) begin
      len = SLEN;
      app_read(sid, len, rdata);
      if (rdata.size() != len) begin tb_check(0, $sformatf("read %0d of %0d bytes at %0d", rdata.size(), len, off)); return; end
      for (int i = 0; i < len; i++)
        if (rdata[i] != stream_data[off + i]) begin
          tb_check(0, $sformatf("stream mismatch at byte %0d", off + i)); return;
        end
      off += len;
    end
    repeat (2000) @(posedge ap_clk);
  endtask

  // VEK385 feedback: bulk receive with an application that works strictly in turn: take one
  // notification, send the read request for it, and take the next notification only when the
  // request has been accepted. The peer sends as fast as the TOE takes the segments.
  bit notif_serial = 0;
  always @(posedge ap_clk) if (notif_serial && notif_tvalid && notif_tready) notif_tready <= 0;

  task automatic test_rx_serial_app();
    bytes_t stream_data;
    bit ok, sent, stuck;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] base_seq;
    int total, requested, cyc, start_bytes, nreq;
    localparam int NSEG = 120;
    localparam int SLEN = 1460;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41070);
    if (err_count) return;
    base_seq = peer_seq;
    total = NSEG * SLEN;
    stream_data = gen_payload(total, 8'hA7);
    start_bytes = app_rx_bytes.size();

    notif_serial = 1;
    sent = 0;
    fork
      begin
        bytes_t sg;
        sg = new[SLEN];
        for (int k = 0; k < NSEG; k++) begin
          // a sender that respects the receive buffer (2^18 bytes)
          while (k*SLEN + SLEN - (app_rx_bytes.size() - start_bytes) > 250000) @(posedge ap_clk);
          for (int i = 0; i < SLEN; i++) sg[i] = stream_data[k*SLEN + i];
          peer_seq = base_seq + k*SLEN;
          peer_send_seg(F_ACK, sg);
          while (net_pkts.size() > 0) void'(net_pkts.pop_front());
        end
        peer_seq = base_seq + total;
        sent = 1;
      end
    join_none

    requested = 0; nreq = 0; stuck = 0;
    while (requested < total) begin
      notif_tready <= 1;
      cyc = 0;
      while (notif_q.size() == 0 && cyc < 400000) begin @(posedge ap_clk); cyc++; end
      if (notif_q.size() == 0) begin
        tb_error($sformatf("no notification after %0d of %0d bytes (%0d requests)", requested, total, nreq));
        stuck = 1; break;
      end
      n = notif_q.pop_front();
      sid = n.sessionID;
      rxreq_tdata[15:0]  <= sid;
      rxreq_tdata[31:16] <= n.length;
      rxreq_tvalid <= 1;
      cyc = 0;
      do begin @(posedge ap_clk); cyc++; end while (!rxreq_tready && cyc < 400000);
      rxreq_tvalid <= 0;
      if (cyc >= 400000) begin
        tb_error($sformatf("read request not accepted after %0d of %0d bytes (%0d requests)", requested, total, nreq));
        stuck = 1; break;
      end
      requested += n.length; nreq++;
    end
    notif_serial = 0;
    notif_tready <= 1;
    if (stuck) return;
    cyc = 0;
    while ((!sent || app_rx_bytes.size() < start_bytes + total) && cyc < 400000) begin @(posedge ap_clk); cyc++; end
    tb_check(sent, "all segments sent");
    tb_check(app_rx_bytes.size() == start_bytes + total,
             $sformatf("received %0d bytes, expected %0d", app_rx_bytes.size() - start_bytes, total));
    for (int i = 0; i < total && start_bytes + i < app_rx_bytes.size(); i++)
      if (app_rx_bytes[start_bytes + i] != stream_data[i]) begin
        tb_check(0, $sformatf("stream mismatch at byte %0d", i)); break;
      end
    tb_info($sformatf("serial application: %0d bytes in %0d read requests", total, nreq));
    repeat (2000) @(posedge ap_clk);
  endtask


  // VEK385 feedback: the session table (hash table) can refuse an insert. The session must
  // then not exist: no SYN-ACK for a SYN, a failed open for the application, and the session
  // ID is free again.
  task automatic test_session_insert_fail();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    openrsp_t orsp;
    int cyc;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    cam_fail_insert = 1;
    // passive: SYN, the insert is refused
    peer_port = 16'd41060; toe_port = 16'd80; peer_seq = 32'h2000_0000; peer_win = 16'hFFFF;
    p = make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes());
    net_send(p);
    wait_pkt(p, 30000, ok);
    tb_check(!ok, "no answer to a SYN whose session could not be stored");
    tb_check(cam_refused_count == 1, $sformatf("one refused insert (%0d)", cam_refused_count));
    tb_check(sess_count == 0, $sformatf("session count %0d after the refused insert, expected 0", sess_count));

    // active: open, the insert is refused
    openrsp_q.delete();
    app_open(PEER_IP, 16'd60001);
    cyc = 0;
    while (openrsp_q.size() == 0 && cyc < 100000) begin @(posedge ap_clk); cyc++; end
    tb_check(openrsp_q.size() > 0, "open response");
    if (openrsp_q.size() > 0) begin
      orsp = openrsp_q.pop_front();
      tb_check(orsp.success == 0, "open fails when the session could not be stored");
    end
    wait_pkt(p, 30000, ok);
    tb_check(!ok, "no SYN for the failed open");
    tb_check(cam_refused_count == 2, $sformatf("two refused inserts (%0d)", cam_refused_count));
    tb_check(sess_count == 0, $sformatf("session count %0d after two refused inserts, expected 0", sess_count));

    // the table takes inserts again: the same peer port connects (a retried SYN)
    cam_fail_insert = 0;
    do_passive_handshake(16'd80, 16'd41060, 32'h2000_0000);
    if (err_count) return;
    pay = gen_payload(64, 8'h11);
    peer_send_seg(F_ACK, pay);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 64, "data notification on the session opened after the refusals");
    tb_check(sess_count == 1, $sformatf("session count %0d, expected 1", sess_count));
    repeat (2000) @(posedge ap_clk);
  endtask


  // NetRV (U25) feedback: data segments whose TCP options fill whole bus words (an even number of
  // 32-bit words at 64 bit, e.g. timestamps + SACK blocks from Linux) lost their first payload
  // word in drop_optional_header_fields. Every option length 0..10 words x payload lengths.
  task automatic test_rx_tcp_options();
    bytes_t pay, opts;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    int lens[8] = '{1, 7, 8, 9, 17, 64, 536, 1400};
    int nseg;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41095);
    if (err_count) return;
    nseg = 0;
    for (int w = 0; w <= 10; w++) begin
      // no payload: the packet ends inside the options
      opts = new[4*w];
      foreach (opts[i]) opts[i] = 8'h01;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, peer_ack, F_ACK, peer_win, opts, no_bytes()));
      for (int li = 0; li < 8; li++) begin
        int len;
        len = lens[li];
        // NOPs, or one option of an unknown kind that covers all the words
        foreach (opts[i]) opts[i] = 8'h01;
        if (w > 0 && (li & 1)) begin
          foreach (opts[i]) opts[i] = 8'h5A + i;
          opts[0] = 8'hFD; opts[1] = 4*w;
        end
        pay = gen_payload(len, 8'(8'h21 + w*8 + li));
        net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                          peer_seq, peer_ack, F_ACK, peer_win, opts, pay));
        wait_notif(n, 200000, ok);
        if (!ok) begin tb_error($sformatf("no notification: %0d option words, %0d bytes", w, len)); return; end
        tb_check(n.length == len, $sformatf("%0d option words: notified %0d of %0d bytes", w, n.length, len));
        if (err_count) return;
        sid = n.sessionID;
        peer_seq += len;
        app_read(sid, len, rdata);
        if (rdata.size() != len) begin tb_error($sformatf("%0d option words: read %0d of %0d bytes", w, rdata.size(), len)); return; end
        for (int i = 0; i < len; i++)
          if (rdata[i] != pay[i]) begin
            tb_error($sformatf("%0d option words, %0d bytes: mismatch at byte %0d", w, len, i));
            return;
          end
        nseg++;
      end
    end
    tb_info($sformatf("rx_tcp_options: %0d segments with 0..10 option words", nseg));
    flush_net(3000);
  endtask

  // NetRV (U25) feedback: an app write above the MSS is sent from the TX buffer and its copy in
  // the bypass FIFO is discarded. The discard used to hold the memory data (one cycle per word of
  // the write: half rate). Phase A: 4096 byte writes only, the read data must not wait for the
  // discard. Phase B: writes above and below the MSS mixed (memory, discard and bypass segments
  // back to back), the stream has to stay in order.
  task automatic test_tx_mem_rate();
    bytes_t p, pay, d;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] toe_iss, data_base;
    int sizes[$];
    int total, total_a, got, soff, x0, s0, nwr_a;
    int mixed[16] = '{4096, 100, 4096, 4096, 1460, 3000, 8, 4096, 1461, 1460, 4096, 700, 2920, 1, 4096, 64};

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    do_passive_handshake(16'd80, 16'd41096);
    if (err_count) return;
    data_base = peer_ack;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    nwr_a = 12;
    for (int i = 0; i < nwr_a; i++) sizes.push_back(4096);
    total_a = nwr_a * 4096;
    for (int i = 0; i < 16; i++) sizes.push_back(mixed[i]);
    total = 0;
    foreach (sizes[i]) total += sizes[i];
    pay = gen_payload(total, 8'h6D);
    x0 = txrd_xfer; s0 = txrd_stall;

    fork
      begin
        int off;
        off = 0;
        foreach (sizes[i]) begin
          bytes_t w;
          txrsp_t rsp;
          int tries;
          w = new[sizes[i]];
          foreach (w[k]) w[k] = pay[off + k];
          tries = 0;
          forever begin
            app_send(sid, w, rsp);
            if (rsp.error == 0) break;
            tries++;
            if (tries > 500) begin tb_error($sformatf("write %0d (%0d bytes) never accepted", i, sizes[i])); break; end
            repeat (1000) @(posedge ap_clk);
          end
          off += sizes[i];
        end
      end
    join_none

    got = 0;
    while (got < total) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error($sformatf("timeout at stream offset %0d of %0d", got, total)); break; end
      if (f_payload_len(p) == 0) continue;
      d = f_payload(p);
      soff = f_seq(p) - data_base;
      if (soff != got) begin tb_error($sformatf("segment at offset %0d, expected %0d", soff, got)); break; end
      tb_check(d.size() <= 1460, $sformatf("segment of %0d bytes", d.size()));
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== pay[soff + i]) begin
          tb_error($sformatf("payload mismatch at stream offset %0d", soff + i));
          break;
        end
      if (err_count) break;
      got += d.size();
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, data_base + got, F_ACK, peer_win, no_bytes(), no_bytes()));
      if (got >= total_a && x0 >= 0) begin
        int x, st;
        x = txrd_xfer - x0; st = txrd_stall - s0;
        tb_info($sformatf("tx_mem_rate: 4096 byte writes: %0d words read from the TX buffer, %0d cycles waiting", x, st));
        tb_check(x >= total_a / 8, "the 4096 byte writes are sent from the TX buffer");
        tb_check(st * 4 < x, $sformatf("TX buffer read data waited %0d cycles for %0d words", st, x));
        x0 = -1;
      end
    end
    wait fork;
    if (err_count) return;
    tb_info($sformatf("tx_mem_rate: %0d bytes in order; in all %0d words from the TX buffer, %0d cycles waiting",
                      total, txrd_xfer, txrd_stall));
    flush_net(3000);
  endtask

  // B5 regression (issues #42/#43): the SYN option parser must survive
  // malformed / exotic option lists and clamp window-scale shifts > 14.
  // Pre-fix RTL deadlocks the whole RX path on a zero-length unknown option.
  task automatic test_opt_parser_robust();
    bytes_t p, opts;
    bit ok, found;
    byte unsigned val;
    notif_t n;
    bit ws_expected;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- conn 1: SYN with malformed option (kind 254, length 0) ---
    // pre-fix: option parser spins forever -> no SYN-ACK ever
    opts = new[4];
    opts[0] = 8'hFE; opts[1] = 8'h00; opts[2] = 8'h00; opts[3] = 8'h00;
    peer_port = 16'd41010; toe_port = 16'd80;
    peer_seq  = 32'h4000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK for malformed-option SYN", p, 100000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq + 1, "SYN-ACK ack number (conn 1)");
    found = find_option(p, 8'h03, val);
    tb_check(!found, "no WS option echoed when peer WS was unparseable");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    // session must be functional: send 8B, expect notification
    peer_send_seg(F_ACK, gen_payload(8, 8'h11));
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 8, "conn 1 delivers data after malformed options");
    peer_seq += 8;

    // --- conn 2: exotic but legal list: MSS, unknown kind 253 len 4, NOP, WS=14 ---
    opts = new[12];
    opts[0]=8'h02; opts[1]=8'h04; opts[2]=8'h05; opts[3]=8'hB4;   // MSS 1460
    opts[4]=8'hFD; opts[5]=8'h04; opts[6]=8'hAA; opts[7]=8'hBB;   // unknown, len 4
    opts[8]=8'h01;                                                // NOP
    opts[9]=8'h03; opts[10]=8'h03; opts[11]=8'h0E;                // WS shift=14
    peer_port = 16'd41011;
    peer_seq  = 32'h4100_0000;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK for exotic-option SYN", p, 100000, 0);
    if (err_count) return;
    found = find_option(p, 8'h03, val);
    tb_check(found, "WS option present after skipping unknown option");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());

    // --- conn 3: out-of-range WS shift 15 (must be clamped, not corrupt state) ---
    opts = new[8];
    opts[0]=8'h02; opts[1]=8'h04; opts[2]=8'h05; opts[3]=8'hB4;   // MSS 1460
    opts[4]=8'h03; opts[5]=8'h03; opts[6]=8'h0F; opts[7]=8'h01;   // WS shift=15 + NOP
    peer_port = 16'd41012;
    peer_seq  = 32'h4200_0000;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK for WS=15 SYN", p, 100000, 0);
    if (err_count) return;
    found = find_option(p, 8'h03, val);
    tb_check(found, "WS option echoed for WS=15 SYN");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    peer_send_seg(F_ACK, gen_payload(16, 8'h22));
    wait_notif(n, 100000, ok);
    tb_check(ok && n.length == 16, "conn 3 delivers data with clamped WS");
    repeat (2000) @(posedge ap_clk);
  endtask

  // B1 regression: an actively-opened session's ephemeral port must be
  // returned to free_port_table when the session is torn down (peer RST ->
  // CLOSED -> releaseSession -> port release). Uses a hierarchical probe into
  // the freePortTable BRAM. Fails on RTL built before the endianness fix in
  // session_lookup_controller.cpp (reverseLookupTableInterface).
  task automatic test_port_release();
    bytes_t p;
    bit ok;
    notif_t n;
    int nn;
    bit [15:0] eph_port;
    int unsigned free_idx;
    bit [31:0] toe_iss;

    app_open(PEER_IP, 16'd60000);
    expect_flags(F_SYN, "SYN", p, 100000, 0);
    if (err_count) return;
    eph_port = f_src_port(p);
    tb_check(eph_port >= 16'd32768, $sformatf("ephemeral port %0d in 32768..65535", eph_port));
    free_idx = eph_port & 16'h7FFF;
    tb_check(dut.free_port_table_U0.freePortTable_U.ram[free_idx] === 1'b1,
             "freePortTable entry marked used after allocation");

    toe_iss   = f_seq(p);
    toe_port  = eph_port;
    peer_port = 16'd60000;
    peer_seq  = 32'h3000_0000;
    peer_ack  = toe_iss + 1;
    peer_win  = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_SYN | F_ACK, 16'hFFFF,
                      syn_options(1), no_bytes()));
    peer_seq += 1;
    expect_flags(F_ACK, "final ACK of 3WHS", p, 100000, 0);
    if (err_count) return;
    nn = 0;
    while (openrsp_q.size() == 0 && nn < 50000) begin @(posedge ap_clk); nn++; end
    tb_check(openrsp_q.size() > 0, "openConnRsp received");
    if (openrsp_q.size()) void'(openrsp_q.pop_front());

    // peer resets the connection -> immediate teardown (no TIME_WAIT)
    peer_send_seg(F_RST, no_bytes());
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "app notified of RST close");

    nn = 0;
    while (dut.free_port_table_U0.freePortTable_U.ram[free_idx] !== 1'b0 && nn < 200000) begin
      @(posedge ap_clk); nn++;
    end
    tb_check(dut.free_port_table_U0.freePortTable_U.ram[free_idx] === 1'b0,
             $sformatf("ephemeral port %0d released in freePortTable", eph_port));
    nn = 0;
    while (cam_delete_count == 0 && nn < 50000) begin
      @(posedge ap_clk); nn++;
    end
    tb_check(cam_delete_count > 0, "CAM DELETE issued on session teardown");
    repeat (2000) @(posedge ap_clk);
  endtask

  // P2 regression. Requires a timer-scaled RTL build. After a few RTT
  // samples the RTO must shrink from the initial 1s to ~RTO_MIN (250ms
  // scaled), and consecutive RTOs must back off exponentially (RFC 6298).
  task automatic test_adaptive_rto();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    realtime t_data, t_rtx1, t_rtx2;
    real d1, d2;
    bit [31:0] seqd;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41090);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // three prompt data/ACK exchanges -> RTT samples -> RTO converges to RTO_MIN
    for (int k = 0; k < 3; k++) begin
      pay = gen_payload(100, 8'h20 + k[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send sample %0d accepted", k));
      ok = 0;
      while (!ok) begin
        wait_pkt(p, 400000, ok2);
        if (!ok2) begin tb_error("timeout waiting for sample data segment"); return; end
        if (f_payload_len(p) == 100) ok = 1;
      end
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, f_seq(p) + 100, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (3000) @(posedge ap_clk); // let the estimator update the RTO
    end

    // send data and stay silent: measure the RTO retransmission spacing
    pay = gen_payload(200, 8'h55);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send probe accepted");
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout waiting for original segment"); return; end
      if (f_payload_len(p) == 200) begin t_data = $realtime; seqd = f_seq(p); ok = 1; end
    end
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 2000000, ok2);
      if (!ok2) begin tb_error("timeout waiting for 1st RTO retransmission"); return; end
      if (f_payload_len(p) == 200 && f_seq(p) == seqd) begin t_rtx1 = $realtime; ok = 1; end
    end
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 2000000, ok2);
      if (!ok2) begin tb_error("timeout waiting for 2nd RTO retransmission"); return; end
      if (f_payload_len(p) == 200 && f_seq(p) == seqd) begin t_rtx2 = $realtime; ok = 1; end
    end
    d1 = t_rtx1 - t_data;
    d2 = t_rtx2 - t_rtx1;
    // scaled RTO_MIN (250ms/1000) ~= 40 ticks -> ~256us; pre-P2 fixed 1s/1000 ~= 1ms
    tb_info($sformatf("RTO gaps: first=%.0fns second=%.0fns", d1, d2));
    tb_check(d1 > 100000 && d1 < 700000,
             $sformatf("first RTO %.0fns ~ RTO_MIN (adaptive), not the fixed 1s", d1));
    tb_check(d2 > d1 * 1.4 && d2 < d1 * 3.0,
             $sformatf("second RTO %.0fns ~ 2x first (exponential backoff)", d2));
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, seqd + 200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // B7 regression. Requires a timer-scaled RTL build. After the TOE sends a
  // FIN and the peer stays silent, the RTO must retransmit the FIN itself -
  // pre-fix the RT path treated the FIN's phantom sequence byte as 1 byte of
  // data and emitted a bogus 1-byte data segment at the FIN's seq number.
  task automatic test_fin_retransmit();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] fin_seq;
    int got;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41030);
    if (err_count) return;

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // app closes; peer neither ACKs the FIN nor responds
    app_close(sid);
    expect_flags(F_FIN, "original FIN", p, 300000, 1);
    if (err_count) return;
    fin_seq = f_seq(p);
    tb_check(f_payload_len(p) == 0, "FIN carries no payload");

    // wait for the retransmission (scaled RTO1 ~157k cycles); any data
    // segment before it is the phantom-byte bug
    got = 0;
    while (!got) begin
      wait_pkt(p, 1000000, ok);
      if (!ok) begin tb_error("timeout waiting for FIN retransmission"); return; end
      if (f_payload_len(p) != 0) begin
        tb_check(0, $sformatf("bogus %0d-byte data segment at seq=%0d before FIN rtx",
                              f_payload_len(p), f_seq(p)));
        return;
      end
      if (f_flags(p) & F_FIN) begin
        tb_check(f_seq(p) == fin_seq, $sformatf("FIN rtx seq=%0d expected %0d", f_seq(p), fin_seq));
        got = 1;
      end
      // pure ACKs are ignored
    end

    // ACK the FIN to clean up
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, fin_seq + 1, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // Requires the timer-scaled RTL build (buildsim, TCP_STACK_SIM_TIMER_SCALE=1000):
  // first RTO = "1s"/1000 ~= 157k cycles. With the normal build this test
  // would need ~156M cycles and will just time out.
  task automatic test_rto_retransmit();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d_seq;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41005);
    if (err_count) return;

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    // consume delayed ACK of the 8B
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // app sends 500B; peer does NOT acknowledge
    pay = gen_payload(500, 8'h44);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send accepted");
    expect_flags(F_ACK, "original data segment", p, 300000, 0);
    if (err_count) return;
    tb_check(f_payload_len(p) == 500, "original segment length");
    d_seq = f_seq(p);

    // wait for RTO retransmission (scaled RTO1 ~157k cycles)
    expect_flags(F_ACK, "RTO retransmission", p, 1000000, 0);
    if (err_count) return;
    tb_check(f_payload_len(p) == 500, "retransmitted segment length");
    tb_check(f_seq(p) == d_seq, $sformatf("rtx seq=%0d expected %0d", f_seq(p), d_seq));

    // now ACK it - connection should recover
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d_seq + 500, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // N2: TCP keepalive (RFC 1122 4.2.3.6). Requires the timer-scaled RTL build
  // (buildsim, TCP_STACK_SIM_TIMER_SCALE=1000): scaled KEEPALIVE_IDLE =
  // "60s"/1000 -> 9376 ticks ~ 9.38M cycles, probes every "10s"/1000 ~ 1.56M
  // cycles, 4 unanswered probes abort the session. Run with the 40M-cycle
  // watchdog (selected automatically by testname).
  task automatic test_keepalive();
    bytes_t p;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] snd_nxt;
    bit [35:0] ka_raw;
    bit [31:0] ka_time;
    realtime t_prev, t_now;
    real d;
    int nn;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41300);
    if (err_count) return;

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 100000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;
    snd_nxt = f_seq(p);

    // (A) whitebox: the idle counter counts down while the session is quiet
    // and is reloaded by any received in-window segment
    repeat (1_500_000) @(posedge ap_clk);
    ka_raw = dut.keepalive_timer_U0.keepaliveTimerTable_U.ram[sid_idx(sid)];
    ka_time = ka_raw[31:0];
    tb_check(ka_raw[35], "keepalive entry active");
    tb_check(ka_time > 32'd7000 && ka_time < 32'd8500,
             $sformatf("idle counter ran down (time=%0d)", ka_time));
    peer_send_seg(F_ACK, gen_payload(8, 8'h02));
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 2nd 8B", p, 400000, 0);
    wait_notif(n, 100000, ok);   // consume the data notification of the 2nd 8B
    tb_check(ok, "2nd data notification");
    repeat (5000) @(posedge ap_clk);
    ka_raw = dut.keepalive_timer_U0.keepaliveTimerTable_U.ram[sid_idx(sid)];
    ka_time = ka_raw[31:0];
    tb_check(ka_time > 32'd9000,
             $sformatf("idle counter reloaded by rx activity (time=%0d)", ka_time));
    if (err_count) return;

    // (B) total silence -> 4 probes: pure ACKs with seq = snd_nxt - 1
    for (int k = 1; k <= 4; k++) begin
      got = 0;
      while (!got) begin
        wait_pkt(p, (k == 1) ? 11_000_000 : 2_500_000, ok);
        if (!ok) begin
          tb_error($sformatf("timeout waiting for keepalive probe %0d", k));
          return;
        end
        // skip stragglers (e.g. a delayed ACK at seq == snd_nxt)
        if (f_payload_len(p) == 0 && f_seq(p) == snd_nxt - 1) got = 1;
      end
      t_now = $realtime;
      tb_check((f_flags(p) & F_ACK) != 0, $sformatf("probe %0d is an ACK", k));
      tb_check(f_ack(p) == peer_seq, $sformatf("probe %0d ack field", k));
      if (k > 1) begin
        d = t_now - t_prev;
        // scaled KEEPALIVE_INTERVAL = 1564 ticks ~1.56M cycles ~= 10ms
        // ($realtime is in ns: timescale 1ns/1ps)
        tb_check(d > 7_000_000.0 && d < 14_000_000.0,
                 $sformatf("probe %0d spacing %.0fns ~ 10ms(scaled)", k, d));
      end
      t_prev = t_now;
      tb_info($sformatf("keepalive probe %0d seq=%0d", k, f_seq(p)));
      // whitebox: probe counter tracks the unanswered probes
      ka_raw = dut.keepalive_timer_U0.keepaliveTimerTable_U.ram[sid_idx(sid)];
      tb_check(ka_raw[34:32] == k[2:0], $sformatf("probe counter == %0d", k));
    end

    // (C) after 4 unanswered probes the session is aborted
    wait_notif(n, 3_000_000, ok);
    tb_check(ok, "close notification after unanswered probes");
    if (ok) begin
      tb_check(n.sessionID == sid, "notification session id");
      tb_check(n.closed == 1, "notification marks session closed");
    end
    nn = 0;
    while (cam_delete_count == 0 && nn < 200_000) begin @(posedge ap_clk); nn++; end
    tb_check(cam_delete_count > 0, "CAM DELETE issued on keepalive abort");
    // and probing stops
    wait_pkt(p, 2_000_000, ok);
    tb_check(!ok, "no further probes after abort");
  endtask

  // T1: RFC 7323 timestamps negotiation, echo and payload realignment.
  // Verifies: TS on SYN-ACK with correct TSecr, TS on pure ACKs and data
  // segments (dataOffset 8), TSecr always echoes the newest peer TSval, and
  // that payload behind the 12B option is intact (the TX body is shifted by
  // 4 bytes in the header builder) for aligned and unaligned lengths.
  task automatic test_ts_negotiate();
    bytes_t p, pay;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] toe_ts, tv, te;
    bit [31:0] peer_tsclock;
    txrsp_t rsp;
    int lens[3];

    app_listen(16'd80, ok);
    peer_tsclock = 32'd10_000;
    do_ts_handshake(16'd80, 16'd41400, 32'h3000_0000, peer_tsclock, toe_ts);
    if (err_count) return;

    // 8B data with a fresh timestamp -> delivered, ACK echoes the new TSval
    peer_tsclock += 10;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win,
                      ts_opt(peer_tsclock, toe_ts), gen_payload(8, 8'h11)));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, "ACK number");
    ok = get_ts_option(p, tv, te);
    tb_check(ok, "ACK carries timestamps");
    if (ok) tb_check(te == peer_tsclock, $sformatf("ACK TSecr=%0d expected %0d", te, peer_tsclock));
    toe_ts = tv;

    // TOE data segments: 100B (unaligned tail), 4B (fits the merged word)
    // and 8B; each must arrive with TS option and undamaged payload
    lens[0] = 100; lens[1] = 4; lens[2] = 8;
    for (int k = 0; k < 3; k++) begin
      pay = gen_payload(lens[k], 8'h40 + k[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0dB accepted", lens[k]));
      got = 0;
      while (!got) begin
        wait_pkt(p, 400000, ok);
        if (!ok) begin tb_error($sformatf("timeout waiting for %0dB data", lens[k])); return; end
        if (f_payload_len(p) == lens[k]) got = 1;
      end
      ok = get_ts_option(p, tv, te);
      tb_check(ok, $sformatf("%0dB data segment carries timestamps", lens[k]));
      if (ok) tb_check(te == peer_tsclock, $sformatf("data TSecr=%0d expected %0d", te, peer_tsclock));
      tb_check(f_options(p).size() == 12, "data segment option length 12B");
      begin
        bytes_t rx = f_payload(p);
        bit match = 1;
        foreach (pay[i]) if (rx[i] !== pay[i]) match = 0;
        tb_check(match, $sformatf("%0dB payload intact behind TS option", lens[k]));
      end
      // ACK the data with a fresh peer timestamp
      peer_tsclock += 5;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, f_seq(p) + lens[k], F_ACK, peer_win,
                        ts_opt(peer_tsclock, tv), no_bytes()));
      repeat (2000) @(posedge ap_clk);
    end
  endtask

  // T1: RFC 7323 PAWS - a segment with a timestamp older than TS.Recent is
  // dropped (no data delivery, no rcv_nxt advance) and answered with a
  // duplicate ACK whose TSecr still reflects the newest valid peer TSval.
  task automatic test_paws_drop();
    bytes_t p;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] toe_ts, tv, te;
    txrsp_t rsp;

    app_listen(16'd80, ok);
    do_ts_handshake(16'd80, 16'd41410, 32'h3100_0000, 32'd50_000, toe_ts);
    if (err_count) return;

    // establish TS.Recent = 50_010 with a first data segment
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win,
                      ts_opt(32'd50_010, toe_ts), gen_payload(8, 8'h21)));
    wait_notif(n, 200000, ok);
    tb_check(ok, "first data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of first 8B", p, 400000, 0);
    if (err_count) return;
    ok = get_ts_option(p, tv, te);
    toe_ts = tv;

    // in-order segment with an OLD timestamp -> PAWS reject:
    // no notification, duplicate ACK without rcv_nxt advance
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win,
                      ts_opt(32'd1_000, toe_ts), gen_payload(8, 8'h22)));
    expect_flags(F_ACK, "duplicate ACK on PAWS reject", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("PAWS dup-ACK ack=%0d (rcv_nxt not advanced)", f_ack(p)));
    ok = get_ts_option(p, tv, te);
    tb_check(ok, "PAWS dup-ACK carries timestamps");
    if (ok) tb_check(te == 32'd50_010, $sformatf("TSecr=%0d still the last valid TSval", te));
    wait_notif(n, 100000, ok);
    tb_check(!ok, "no data notification for the PAWS-rejected segment");

    // same bytes with a fresh timestamp -> accepted
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win,
                      ts_opt(32'd50_020, toe_ts), gen_payload(8, 8'h22)));
    wait_notif(n, 200000, ok);
    tb_check(ok, "fresh-timestamp segment delivered");
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of retried 8B", p, 400000, 0);
    if (!err_count) begin
      tb_check(f_ack(p) == peer_seq, "rcv_nxt advanced after valid segment");
      ok = get_ts_option(p, tv, te);
      if (ok) tb_check(te == 32'd50_020, "TS.Recent advanced to the fresh TSval");
    end
  endtask

  // R1: segments arriving in TIME_WAIT are answered with an ACK, not a RST
  // (RFC 793). Path to TIME_WAIT: app closes first (FIN), peer ACKs and sends
  // its own FIN, TOE ACKs it -> TIME_WAIT. Then a retransmitted FIN and a
  // stray pure ACK must both draw an ACK.
  task automatic test_time_wait_ack();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] fin_seq;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41500);
    if (err_count) return;

    // learn session id
    peer_send_seg(F_ACK, gen_payload(8, 8'h31));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    // active close by the TOE
    app_close(sid);
    expect_flags(F_FIN, "TOE FIN", p, 400000, 1);
    if (err_count) return;
    fin_seq = f_seq(p);
    // ACK the FIN -> TOE enters FIN_WAIT_2
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, fin_seq + 1, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
    // peer FIN -> TOE ACKs, enters TIME_WAIT
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, fin_seq + 1, F_FIN | F_ACK, peer_win, no_bytes(), no_bytes()));
    peer_seq += 1;
    expect_flags(F_ACK, "ACK of peer FIN", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, "FIN ACK number");
    wait_notif(n, 200000, ok); // closed notification
    repeat (2000) @(posedge ap_clk);

    // (1) retransmitted FIN in TIME_WAIT -> ACK, not RST
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq - 1, fin_seq + 1, F_FIN | F_ACK, peer_win, no_bytes(), no_bytes()));
    wait_pkt(p, 400000, ok);
    tb_check(ok, "response to retransmitted FIN");
    if (ok) begin
      tb_check((f_flags(p) & F_RST) == 0, "no RST for retransmitted FIN in TIME_WAIT");
      tb_check((f_flags(p) & F_ACK) != 0, "ACK for retransmitted FIN in TIME_WAIT");
    end

    // (2) stray pure ACK in TIME_WAIT -> ACK, not RST (pre-fix: RST)
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, fin_seq + 1, F_ACK, peer_win, no_bytes(), no_bytes()));
    wait_pkt(p, 400000, ok);
    tb_check(ok, "response to stray ACK in TIME_WAIT");
    if (ok) begin
      tb_check((f_flags(p) & F_RST) == 0, "no RST for stray ACK in TIME_WAIT");
      tb_check((f_flags(p) & F_ACK) != 0, "ACK for stray ACK in TIME_WAIT");
    end
    repeat (2000) @(posedge ap_clk);
  endtask

  // R1: ISN quality - two connections must not draw the old LFSR pattern
  // (identical low 6 bits = 6'b111111) and must differ from each other
  task automatic test_isn_quality();
    bytes_t p;
    bit ok;
    bit [31:0] iss[2];
    bit [15:0] rports[2];

    app_listen(16'd80, ok);
    rports[0] = 16'd41510; rports[1] = 16'd41511;
    for (int k = 0; k < 2; k++) begin
      peer_port = rports[k]; toe_port = 16'd80;
      peer_seq  = 32'h6000_0000 + (k << 16);
      peer_win  = 16'hFFFF;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes()));
      expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
      if (err_count) return;
      iss[k] = f_seq(p);
      tb_info($sformatf("connection %0d ISS=%08h", k, iss[k]));
      peer_ack = iss[k] + 1;
      peer_seq += 1;
      peer_send_seg(F_ACK, no_bytes());
      repeat (1000) @(posedge ap_clk);
    end
    tb_check(iss[0] != iss[1], "ISNs differ between connections");
    tb_check(!(iss[0][5:0] == 6'h3F && iss[1][5:0] == 6'h3F),
             "low ISN bits are not the fixed pre-fix 111111 pattern");
  endtask

  // Z1: zero-window persist probe (RFC 1122 4.2.2.17). Requires the
  // timer-scaled build: TIME_50ms/1000 ~= 8 ticks -> a probe (pure ACK with
  // seq = snd_nxt - 1) every ~8k cycles while the peer advertises win=0.
  task automatic test_zero_window_probe();
    bytes_t p;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] snd_nxt;
    realtime t1, t2;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41600);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h51));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;
    snd_nxt = f_seq(p);

    // peer closes its window
    peer_win = 16'h0000;
    peer_send_seg(F_ACK, no_bytes());

    // first persist probe: pure ACK at seq = snd_nxt - 1
    got = 0;
    while (!got) begin
      wait_pkt(p, 100000, ok);
      if (!ok) begin tb_error("timeout waiting for 1st persist probe"); return; end
      if (f_payload_len(p) == 0 && f_seq(p) == snd_nxt - 1) got = 1;
    end
    t1 = $realtime;
    tb_info("1st persist probe received");
    // peer still advertises zero window -> another probe ~50ms(scaled) later
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, snd_nxt, F_ACK, 16'h0000, no_bytes(), no_bytes()));
    got = 0;
    while (!got) begin
      wait_pkt(p, 100000, ok);
      if (!ok) begin tb_error("timeout waiting for 2nd persist probe"); return; end
      if (f_payload_len(p) == 0 && f_seq(p) == snd_nxt - 1) got = 1;
    end
    t2 = $realtime;
    // scaled TIME_50ms = 8 ticks ~ 8k cycles ~ 51us; allow generous margin
    tb_check((t2 - t1) < 400_000.0, $sformatf("probe spacing %.0fns ~ 50ms(scaled)", t2 - t1));
    tb_info("2nd persist probe received");

    // window opens: at most one resume probe, then silence
    peer_win = 16'h4000;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, snd_nxt, F_ACK, peer_win, no_bytes(), no_bytes()));
    wait_pkt(p, 50000, ok); // optional resume probe
    wait_pkt(p, 100000, ok);
    tb_check(!ok, "probing stops after the window opens");
    repeat (2000) @(posedge ap_clk);
  endtask

  // W1: receiver SWS avoidance (RFC 1122 4.2.3.3). The advertised window
  // right edge only advances in steps of >= 1 MSS: freeing 700B must not
  // grow the advertised window; freeing another 800B (cumulative 1500) must
  // grow it by exactly 1500 (>> win_shift).
  task automatic test_sws_avoidance();
    bytes_t p;
    bit ok, got;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [15:0] w0, w1, w2;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41700);
    if (err_count) return;

    // segments sized so the app can read exactly per packet boundary
    peer_send_seg(F_ACK, gen_payload(700, 8'h71));
    wait_notif(n, 200000, ok); if (!ok) begin tb_error("notif 700"); return; end
    sid = n.sessionID; peer_seq += 700;
    peer_send_seg(F_ACK, gen_payload(800, 8'h72));
    wait_notif(n, 200000, ok); if (!ok) begin tb_error("notif 800"); return; end
    peer_seq += 800;
    peer_send_seg(F_ACK, gen_payload(1000, 8'h73));
    wait_notif(n, 200000, ok); if (!ok) begin tb_error("notif 1000"); return; end
    peer_seq += 1000;

    // ACK covering all 2500B carries the shrunken window
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for ACK of 2500B"); return; end
      if ((f_flags(p) & F_ACK) && f_ack(p) == peer_seq) begin w0 = f_win(p); got = 1; end
    end
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());

    // free 700B: below one MSS -> the next ACK must advertise the SAME window
    app_read(sid, 700, rdata);
    tb_check(rdata.size() == 700, "app_read 700B");
    // no window update ACK of its own this far from a low window: a repeated
    // old segment makes the TOE send an ACK with its current window
    repeat (2000) @(posedge ap_clk);
    peer_seq -= 1000;
    peer_send_seg(F_ACK, gen_payload(1000, 8'h73));
    peer_seq += 1000;
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for the ACK after 700B freed"); return; end
      if ((f_flags(p) & F_ACK) && f_payload_len(p) == 0) begin w1 = f_win(p); got = 1; end
    end
    tb_check(w1 == w0, $sformatf("window unchanged after 700B freed (SWS): %0d vs %0d", w1, w0));

    // free another 800B: cumulative 1500 >= MSS -> edge advances by 1500
    app_read(sid, 800, rdata);
    tb_check(rdata.size() == 800, "app_read 800B");
    // no window update ACK of its own this far from a low window: a repeated
    // old segment makes the TOE send an ACK with its current window
    repeat (2000) @(posedge ap_clk);
    peer_seq -= 1000;
    peer_send_seg(F_ACK, gen_payload(1000, 8'h73));
    peer_seq += 1000;
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for the ACK after 800B freed"); return; end
      if ((f_flags(p) & F_ACK) && f_payload_len(p) == 0 && f_win(p) != w1) begin w2 = f_win(p); got = 1; end
    end
    tb_check(w2 == w1 + (16'd1500 >> 2), $sformatf("window grew by 1500>>2 (%0d -> %0d)", w1, w2));
    repeat (2000) @(posedge ap_clk);
  endtask

`ifdef NO_RX_BYPASS
  // M1: two concurrent receive gaps (RFC 2018 multi-block SACK). Sequence:
  // A[0,1k) in order, C[2k,3k) -> 1 SACK block, E[4k,5k) -> 2 blocks,
  // E2[5k,6k) extends block 1, fill B[1k,2k) -> cumulative ACK 3k + 1 block,
  // fill D[3k,4k) -> ACK 6k, no SACK; then the app reads 6000 intact bytes.
  task automatic test_multi_gap_sack();
    bytes_t p;
    bit ok, got;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid;
    bit [31:0] base, s0, e0, s1, e1;
    int nblk;

    app_listen(16'd80, ok);
    peer_port = 16'd41800; toe_port = 16'd80;
    peer_seq  = 32'h7000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    base = peer_seq;

    // A: in order
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h81)));
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1000, "A notified");
    if (!ok) return;
    sid = n.sessionID;

    // C: opens gap 0
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base + 2000, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h83)));
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for dup ACK (C)"); return; end
      nblk = get_sack_blocks(p, s0, e0, s1, e1);
      if (f_payload_len(p) == 0 && nblk > 0) got = 1;
    end
    tb_check(nblk == 1, "one SACK block after C");
    tb_check(s0 == base + 2000 && e0 == base + 3000, "block 0 = [2000,3000)");
    tb_check(f_ack(p) == base + 1000, "dup ACK number (C)");

    // E: opens gap 1 -> two blocks
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base + 4000, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h85)));
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for dup ACK (E)"); return; end
      nblk = get_sack_blocks(p, s0, e0, s1, e1);
      if (f_payload_len(p) == 0 && nblk == 2) got = 1;
    end
    tb_check(s0 == base + 2000 && e0 == base + 3000, "block 0 still [2000,3000)");
    tb_check(s1 == base + 4000 && e1 == base + 5000, "block 1 = [4000,5000)");

    // E2: extends range 1
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base + 5000, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h86)));
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for dup ACK (E2)"); return; end
      nblk = get_sack_blocks(p, s0, e0, s1, e1);
      if (f_payload_len(p) == 0 && nblk == 2 && e1 == base + 6000) got = 1;
    end
    tb_check(s1 == base + 4000, "block 1 extended to [4000,6000)");

    // fill B: cumulative ACK jumps over range 0, range 1 remains
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base + 1000, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h82)));
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for ACK (B fill)"); return; end
      if (f_payload_len(p) == 0 && f_ack(p) == base + 3000) got = 1;
    end
    nblk = get_sack_blocks(p, s0, e0, s1, e1);
    tb_check(nblk == 1, "one SACK block after filling gap 0");
    tb_check(s0 == base + 4000 && e0 == base + 6000, "remaining block = [4000,6000)");

    // fill D: everything contiguous
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      base + 3000, peer_ack, F_ACK, peer_win, no_bytes(), gen_payload(1000, 8'h84)));
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for ACK (D fill)"); return; end
      if (f_payload_len(p) == 0 && f_ack(p) == base + 6000) got = 1;
    end
    nblk = get_sack_blocks(p, s0, e0, s1, e1);
    tb_check(nblk == 0, "no SACK block once contiguous");
    peer_seq = base + 6000;

    // application data integrity across the reassembled 6000 bytes
    app_read(sid, 6000, rdata);
    tb_check(rdata.size() == 6000, "app_read 6000B");
    begin
      bit match = 1;
      for (int i = 0; i < 6000; i++) begin
        byte unsigned exp;
        exp = ((8'h81 + i/1000) + (i % 1000)) & 8'hFF;
        if (rdata[i] !== exp) match = 0;
      end
      tb_check(match, "reassembled data intact across both gaps");
    end
    repeat (2000) @(posedge ap_clk);
  endtask
`endif

  // C1: congestion avoidance byte counting (RFC 3465). After fast recovery
  // deflates cwnd to ssthresh=4900, each full-MSS ACK adds 1460 acked bytes
  // to the accumulator; cwnd grows by one MSS only when a whole cwnd worth
  // of bytes has been acked: 4900,4900,4900,6360,6360,6360,6360,7820.
  task automatic test_ca_growth();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq, d_seq;
    int got;
    int unsigned cw;
    int unsigned exp_cw[8];

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd41900);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // enter and leave fast recovery (as in test_fast_recovery) to get a low
    // ssthresh so congestion avoidance is actually exercised
    for (int i = 0; i < 8; i++) begin
      pay = gen_payload(1400, 8'h30 + i[7:0]);
      app_send(sid, pay, rsp);
    end
    got = 0;
    while (got < 8) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1400) begin
        if (got == 0) d0_seq = f_seq(p);
        got++;
      end
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    for (int i = 0; i < 4; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_seq + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    repeat (3000) @(posedge ap_clk);
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 11200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 4900, $sformatf("cwnd=%0d expected 4900 after recovery exit", cw));
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());

    // congestion avoidance: 8 full-MSS round trips
    exp_cw[0] = 4900; exp_cw[1] = 4900; exp_cw[2] = 4900; exp_cw[3] = 6360;
    exp_cw[4] = 6360; exp_cw[5] = 6360; exp_cw[6] = 6360; exp_cw[7] = 7820;
    for (int k = 0; k < 8; k++) begin
      pay = gen_payload(1460, 8'h90 + k[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("CA app_send %0d accepted", k));
      got = 0;
      while (!got) begin
        wait_pkt(p, 400000, ok2);
        if (!ok2) begin tb_error($sformatf("timeout waiting for CA segment %0d", k)); return; end
        if (f_payload_len(p) == 1460) begin d_seq = f_seq(p); got = 1; end
      end
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d_seq + 1460, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (3000) @(posedge ap_clk);
      cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
      tb_check(cw == exp_cw[k], $sformatf("CA step %0d: cwnd=%0d expected %0d", k, cw, exp_cw[k]));
    end
    repeat (2000) @(posedge ap_clk);
  endtask

  // C3: retransmission gives up after 7 data retries (SYN keeps 4).
  // Requires the timer-scaled build; the exponential ladder sums to ~10M
  // cycles, so this test (like keepalive) runs with the 40M-cycle watchdog.
  task automatic test_rt_abort();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] d_seq;
    int rtx, nn;
    txrsp_t rsp_dummy;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42000);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    // 200B that the peer never ACKs
    pay = gen_payload(200, 8'h44);
    app_send(sid, pay, rsp_dummy);
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for original segment"); return; end
      if (f_payload_len(p) != 200) ok = 0;
    end
    d_seq = f_seq(p);

    // exactly 7 retransmissions of the same segment
    for (rtx = 1; rtx <= 7; rtx++) begin
      ok = 0;
      while (!ok) begin
        wait_pkt(p, 6_000_000, ok);
        if (!ok) begin tb_error($sformatf("timeout waiting for retransmission %0d", rtx)); return; end
        if (f_payload_len(p) != 200) ok = 0; // skip keepalive/pure ACKs
      end
      tb_check(f_seq(p) == d_seq, $sformatf("rtx %0d seq", rtx));
      tb_info($sformatf("retransmission %0d seen", rtx));
    end

    // then the connection is aborted: closed notification + CAM delete,
    // and no further data retransmissions
    ok = 0; nn = 0;
    while (!ok && nn < 3) begin
      wait_notif(n, 6_000_000, ok);
      if (ok && !n.closed) ok = 0;
      nn++;
    end
    tb_check(ok && n.closed, "closed notification after retry exhaustion");
    if (ok) tb_check(n.sessionID == sid, "notification session id");
    nn = 0;
    while (cam_delete_count == 0 && nn < 200_000) begin @(posedge ap_clk); nn++; end
    tb_check(cam_delete_count > 0, "CAM DELETE issued on abort");
    ok = 1;
    while (ok) begin
      wait_pkt(p, 1_000_000, ok);
      if (ok && f_payload_len(p) == 200) begin
        tb_check(0, "no further retransmissions after abort");
        return;
      end
    end
  endtask

  // C2: selective retransmit honours BOTH SACK blocks of a duplicate ACK.
  // 5 x 1000B in flight, peer got segments 0, 2 and 4 (blocks [2000,3000)
  // and [4000,5000)) -> fast retransmit must resend exactly [1000,2000) and
  // [3000,4000), skipping both SACKed ranges.
  task automatic test_sack_multi_rtx();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq;
    int got;
    bit got1, got3, extra;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42100);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    for (int i = 0; i < 5; i++) begin
      pay = gen_payload(1000, 8'hA0 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
    end
    got = 0;
    while (got < 5) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1000) begin
        if (got == 0) d0_seq = f_seq(p);
        got++;
      end
    end

    // 3 duplicate ACKs (no cumulative progress) carrying both SACK blocks
    // [1000,2000) and [3000,4000) -> fast retransmit of the three holes
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_seq, F_ACK, peer_win,
                        sack_opt2(d0_seq + 1000, d0_seq + 2000,
                                  d0_seq + 3000, d0_seq + 4000), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end

    // expect exactly the three un-SACKed holes
    got1 = 0; got3 = 0; extra = 0;
    begin
      bit got0 = 0;
      for (int k = 0; k < 3; k++) begin
        ok2 = 0;
        while (!ok2) begin
          wait_pkt(p, 400000, ok2);
          if (!ok2) begin tb_error("timeout waiting for selective retransmissions"); return; end
          if (f_payload_len(p) == 0) ok2 = 0; // skip pure ACKs
        end
        if (f_seq(p) == d0_seq && f_payload_len(p) == 1000) got0 = 1;
        else if (f_seq(p) == d0_seq + 2000 && f_payload_len(p) == 1000) got1 = 1;
        else if (f_seq(p) == d0_seq + 4000 && f_payload_len(p) == 1000) got3 = 1;
        else extra = 1;
      end
      tb_check(got0, "hole [0,1000) retransmitted");
      tb_check(got1, "hole [2000,3000) retransmitted");
      tb_check(got3, "hole [4000,5000) retransmitted");
      tb_check(!extra, "no SACKed data retransmitted");
    end
    // and nothing further
    wait_pkt(p, 200000, ok2);
    if (ok2 && f_payload_len(p) != 0)
      tb_check(0, $sformatf("unexpected extra retransmission seq=%0d len=%0d", f_seq(p), f_payload_len(p)));

    // clean up: cumulative ACK for everything
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 5000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // L1: stop-listening. A listen request with bit 15 set closes the listen
  // port; a SYN to the closed port then draws a RST, and re-listening
  // restores normal passive open.
  task automatic test_listen_close();
    bytes_t p;
    bit ok;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    // close the listening port (bit 15 = close-listen flag)
    app_listen(16'h8000 | 16'd80, ok);
    tb_check(ok, "stop-listening(80) accepted");
    repeat (100) @(posedge ap_clk);

    // SYN to the closed port -> RST
    peer_port = 16'd42200; toe_port = 16'd80;
    peer_seq = 32'h7800_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes()));
    expect_flags(F_RST, "RST for closed listen port", p, 100000, 0);
    if (err_count) return;

    // listening again restores passive open
    app_listen(16'd80, ok);
    tb_check(ok, "re-listen(80)");
    do_passive_handshake(16'd80, 16'd42201, 32'h7810_0000);
    tb_check(err_count == 0, "handshake works after re-listen");
    repeat (2000) @(posedge ap_clk);
  endtask

  // G1: RFC 5681 duplicate-ACK definition - an ACK whose advertised window
  // CHANGED is a window update, not a duplicate, and must not trigger fast
  // retransmit. Three same-ack/changing-window ACKs -> no retransmission and
  // cwnd untouched; three identical ones -> fast retransmit.
  task automatic test_dupack_win_change();
    bytes_t p, pay;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq;
    int unsigned cw0, cw1;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42300);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    // 1000B outstanding, never cumulatively ACKed
    pay = gen_payload(1000, 8'hB1);
    app_send(sid, pay, rsp);
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for data segment"); return; end
      if (f_payload_len(p) == 1000) begin d0_seq = f_seq(p); got = 1; end
    end
    cw0 = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];

    // 3 same-ack ACKs with a CHANGING advertised window -> window updates
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq, F_ACK, 16'h4000, no_bytes(), no_bytes()));
    repeat (500) @(posedge ap_clk);
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq, F_ACK, 16'h4100, no_bytes(), no_bytes()));
    repeat (500) @(posedge ap_clk);
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq, F_ACK, 16'h4200, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    got = 0;
    wait_pkt(p, 30000, ok);
    if (ok && f_payload_len(p) == 1000) got = 1;
    tb_check(!got, "no fast retransmit on pure window updates");
    cw1 = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw1 == cw0, $sformatf("cwnd unchanged (%0d vs %0d)", cw1, cw0));

    // 3 REAL duplicate ACKs (same ack, same window) -> fast retransmit
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0_seq, F_ACK, 16'h4200, no_bytes(), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for fast retransmit"); return; end
      if (f_payload_len(p) == 1000 && f_seq(p) == d0_seq) got = 1;
    end
    tb_check(got, "fast retransmit on identical duplicate ACKs");
    // clean up
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 1000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // R2: RFC 5961 blind-injection defenses. In-window RST / SYN / unacceptable
  // ACK are answered with a challenge ACK and do not affect the connection;
  // out-of-window RSTs are dropped silently; only an exact RST resets.
  task automatic flush_net(input int cycles);
    repeat (cycles) @(posedge ap_clk);
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
  endtask

  task automatic expect_challenge_ack(input string what);
    bytes_t p;
    bit ok;
    wait_pkt(p, 100000, ok);
    tb_check(ok, $sformatf("challenge ACK for %s", what));
    if (!ok) return;
    tb_check(f_flags(p) == F_ACK && f_payload_len(p) == 0,
             $sformatf("%s: pure ACK expected, got %s len=%0d", what, flags_str(f_flags(p)), f_payload_len(p)));
    tb_check(f_ack(p) == peer_seq, $sformatf("%s: ack=%0d expected %0d", what, f_ack(p), peer_seq));
    tb_check(f_seq(p) == peer_ack, $sformatf("%s: seq=%0d expected %0d", what, f_seq(p), peer_ack));
  endtask

  // R7: ECN (RFC 3168), accepted like Linux tcp_ecn=2
  task automatic ecn_peer_seg(input bit [7:0] flags, input bytes_t payload, input bit [1:0] ecn);
    net_send(with_ecn(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                               peer_seq, peer_ack, flags, peer_win, no_bytes(), payload), ecn));
  endtask

  // wait for the next segment from the TOE that acknowledges `ack`
  task automatic ecn_expect_ack(input bit [31:0] ack, input string what, output bytes_t p);
    bit ok;
    forever begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error($sformatf("timeout waiting for %s", what)); return; end
      if ((f_flags(p) & F_ACK) && f_ack(p) == ack) return;
      tb_info($sformatf("(skipping segment ack=%0d while waiting for %s)", f_ack(p), what));
    end
  endtask

  // app write of `len` bytes that must be sent as one segment; checks ECT/CWR
  task automatic ecn_send_data(input bit [15:0] sid, input int len, input bit exp_ect,
                               input bit exp_cwr, input string what);
    bytes_t p;
    txrsp_t rsp;
    app_send(sid, gen_payload(len, 8'h70), rsp);
    tb_check(rsp.error == 0, $sformatf("%s: app_send accepted (err=%0d)", what, rsp.error));
    if (rsp.error != 0) return;
    expect_flags(F_ACK, what, p, 300000, 1);
    if (err_count) return;
    tb_check(f_payload_len(p) == len && f_seq(p) == peer_ack,
             $sformatf("%s: seq=%0d len=%0d expected %0d/%0d", what, f_seq(p), f_payload_len(p), peer_ack, len));
    tb_check(f_ecn(p) == (exp_ect ? 2'b10 : 2'b00),
             $sformatf("%s: IP ECN=%0d expected %0d", what, f_ecn(p), exp_ect ? 2 : 0));
    tb_check(((f_flags(p) & F_CWR) != 0) == exp_cwr,
             $sformatf("%s: CWR=%0d expected %0d", what, (f_flags(p) & F_CWR) != 0, exp_cwr));
    tb_check((f_flags(p) & F_ECE) == 0, $sformatf("%s: no ECE", what));
    peer_ack += len;
  endtask

  // R9: D-SACK (RFC 2883).
  // Receiver: a duplicate segment is reported as the first SACK block of the
  // next ACK (once), a partly old segment reports its old head, and with a
  // receive gap open the D-SACK block is followed by the out-of-order range.
  // Sender: a peer D-SACK block (below the cumulative ACK) must not replace
  // the real SACK scoreboard.
  // deterministic stream bytes by stream offset (retransmissions repeat them)
  function automatic bytes_t dsack_stream(input int off, input int len);
    bytes_t b;
    b = new[len];
    for (int i = 0; i < len; i++) b[i] = ((off + i) * 13 + 5) & 8'hFF;
    return b;
  endfunction

  task automatic test_dsack();
    bytes_t p, segA, pay, segOv;
    bit ok, found;
    byte unsigned val;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] base_seq, s0, e0, s1, e1, d0_seq, d0_end;
    int nb, got;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    peer_port = 16'd41300; toe_port = 16'd80;
    peer_seq  = 32'h9000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    found = find_option(p, 8'h04, val);
    tb_check(found, "SYN-ACK echoes SACK-Permitted");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    base_seq = peer_seq;

    // in-order 1000B
    segA = gen_payload(1000, 8'h51);
    peer_send_seg(F_ACK, segA);
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 1000, "in-order 1000B notified");
    if (!ok) return;
    sid = n.sessionID;
    expect_flags(F_ACK, "ACK of 1000B", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq + 1000, "ACK covers 1000B");
    tb_check(get_sack_blocks(p, s0, e0, s1, e1) == 0, "no SACK block on a plain ACK");

    // full duplicate -> D-SACK [base, base+1000)
    peer_seq = base_seq;
    peer_send_seg(F_ACK, segA);
    expect_flags(F_ACK, "ACK of duplicate", p, 200000, 0);
    if (err_count) return;
    nb = get_sack_blocks(p, s0, e0, s1, e1);
    tb_check(f_ack(p) == base_seq + 1000, "duplicate ACK number");
    tb_check(nb == 1 && s0 == base_seq && e0 == base_seq + 1000,
             $sformatf("D-SACK block n=%0d [%0d,%0d) expected [%0d,%0d)",
                       nb, s0 - base_seq, e0 - base_seq, 0, 1000));

    // next ACK no longer carries it
    peer_seq = base_seq + 1000;
    peer_send_seg(F_ACK, gen_payload(500, 8'h52));
    wait_notif(n, 200000, ok);
    tb_check(ok && n.length == 500, "in-order 500B notified");
    expect_flags(F_ACK, "ACK of 500B", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == base_seq + 1500, "ACK covers 1500B");
    tb_check(get_sack_blocks(p, s0, e0, s1, e1) == 0, "D-SACK reported only once");

    // partly old segment [1200,1800) -> D-SACK of its old head [1200,1500);
    // the old head repeats the original bytes, as a retransmission does
    segOv = gen_payload(600, 8'h53);
    pay = gen_payload(500, 8'h52);
    for (int i = 0; i < 300; i++) segOv[i] = pay[200 + i];
    peer_seq = base_seq + 1200;
    peer_send_seg(F_ACK, segOv);
    expect_flags(F_ACK, "ACK of partly old segment", p, 200000, 0);
    if (err_count) return;
    nb = get_sack_blocks(p, s0, e0, s1, e1);
    tb_check(nb >= 1 && s0 == base_seq + 1200 && e0 == base_seq + 1500,
             $sformatf("partial D-SACK n=%0d [%0d,%0d) expected [1200,1500)",
                       nb, s0 - base_seq, e0 - base_seq));
    // the new tail of the overlapping segment is accepted: the DDR path
    // rewrites the unread head with the same bytes, the bypass path trims it
    tb_check(f_ack(p) == base_seq + 1800, $sformatf("overlap accepted: ACK %0d expected 1800", f_ack(p) - base_seq));
    begin
      byte unsigned rdata[$];
      bytes_t pb, pc;
      pb = gen_payload(500, 8'h52);
      pc = segOv;
`ifdef NO_RX_BYPASS
      app_read(sid, 1800, rdata);
`else
      // bypass: one read request releases one received segment
      begin
        byte unsigned part[$];
        int lens[3];
        lens = '{1000, 500, 300};
        rdata.delete();
        foreach (lens[k]) begin
          app_read(sid, lens[k], part);
          foreach (part[m]) rdata.push_back(part[m]);
        end
      end
`endif
      tb_check(rdata.size() == 1800, "read 1800 bytes");
      for (int i = 0; i < 1800 && i < rdata.size(); i++)
        if (rdata[i] != ((i < 1000) ? segA[i] : (i < 1500) ? pb[i-1000] : pc[i-1200])) begin
          tb_check(0, $sformatf("data mismatch at byte %0d after overlap accept", i));
          break;
        end
    end
    // let the window-update ACKs of the reads go out first
    repeat (30000) @(posedge ap_clk);
    net_pkts.delete();
    peer_seq = base_seq + 1700;
    peer_send_seg(F_ACK, dsack_stream(1700, 400));
    expect_flags(F_ACK, "ACK of overlap with a read head", p, 200000, 0);
    if (err_count) return;
    nb = get_sack_blocks(p, s0, e0, s1, e1);
    tb_check(nb >= 1 && s0 == base_seq + 1700 && e0 == base_seq + 1800, "D-SACK [1700,1800)");
`ifdef NO_RX_BYPASS
    // head already read by the app: rewriting it could alias onto the far
    // end of the window, so the segment is dropped
    tb_check(f_ack(p) == base_seq + 1800, "overlap with a read head is dropped");
`else
    // bypass: trimmed regardless of the app read pointer. Cases exercise the
    // package dropper paths: skip+shift (100), shift only (4), skip only (8),
    // a single-word payload with shift (4 of 6)
    begin
      int cs[4], cl[4], prev_end;
      byte unsigned rdata[$];
      bytes_t exp;
      cs = '{1700, 2096, 2192, 2296}; cl = '{400, 104, 108, 6};
      prev_end = 1800;
      for (int c = 0; c < 4; c++) begin
        if (c != 0) begin
          repeat (30000) @(posedge ap_clk);
          net_pkts.delete();
          peer_seq = base_seq + cs[c];
          peer_send_seg(F_ACK, dsack_stream(cs[c], cl[c]));
          expect_flags(F_ACK, $sformatf("ACK of overlap case %0d", c), p, 200000, 0);
          if (err_count) return;
        end
        tb_check(f_ack(p) == base_seq + cs[c] + cl[c],
                 $sformatf("trim case %0d: ACK %0d expected %0d", c, f_ack(p) - base_seq, cs[c] + cl[c]));
        exp = dsack_stream(prev_end, cs[c] + cl[c] - prev_end);
        app_read(sid, exp.size(), rdata);
        tb_check(rdata.size() == exp.size(), $sformatf("trim case %0d: read %0d bytes", c, exp.size()));
        for (int i = 0; i < exp.size() && i < rdata.size(); i++)
          if (rdata[i] != exp[i]) begin
            tb_check(0, $sformatf("trim case %0d: data mismatch at byte %0d (%h != %h)", c, i, rdata[i], exp[i]));
            break;
          end
        prev_end = cs[c] + cl[c];
      end
    end
`endif
    peer_seq = f_ack(p);
`ifdef NO_RX_BYPASS
    // gap open: OOO [+500 .. +1000) beyond rcv_nxt, then a duplicate
    // -> blocks: D-SACK first, then the out-of-order range
    begin
      bit [31:0] rn;
      rn = f_ack(p);
      peer_seq = rn + 500;
      peer_send_seg(F_ACK, gen_payload(500, 8'h54));
      expect_flags(F_ACK, "dup ACK (gap open)", p, 200000, 0);
      if (err_count) return;
      nb = get_sack_blocks(p, s0, e0, s1, e1);
      tb_check(nb == 1 && s0 == rn + 500 && e0 == rn + 1000, "SACK block of the OOO range");
      peer_seq = base_seq;
      peer_send_seg(F_ACK, gen_payload(500, 8'h55));
      expect_flags(F_ACK, "ACK of duplicate with gap", p, 200000, 0);
      if (err_count) return;
      nb = get_sack_blocks(p, s0, e0, s1, e1);
      tb_check(nb == 2 && s0 == base_seq && e0 == base_seq + 500
               && s1 == rn + 500 && e1 == rn + 1000,
               $sformatf("D-SACK + SACK n=%0d [%0d,%0d) [%0d,%0d)",
                         nb, s0 - base_seq, e0 - base_seq, s1 - base_seq, e1 - base_seq));
      // fill the gap
      peer_seq = rn;
      peer_send_seg(F_ACK, gen_payload(500, 8'h56));
      expect_flags(F_ACK, "ACK after gap fill", p, 400000, 0);
      if (err_count) return;
      tb_check(f_ack(p) == rn + 1000, "gap filled");
      tb_check(get_sack_blocks(p, s0, e0, s1, e1) == 0, "no SACK block after gap fill");
      peer_seq = rn + 1000;
    end
`endif
    notif_q.delete();

    // --- sender side: peer D-SACK must not clobber the SACK scoreboard ---
    for (int i = 0; i < 5; i++) begin
      pay = gen_payload(1000, 8'h60 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
    end
    got = 0; d0_seq = 0;
    while (got < 5) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1000) begin
        if (got == 0) d0_seq = f_seq(p);
        got++;
      end
    end
    d0_end = d0_seq + 1000;
    // new ACK with a real SACK block [2000,3000)
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, d0_end, F_ACK, peer_win,
                      sack_opt(d0_seq + 2000, d0_seq + 3000), no_bytes()));
    repeat (100) @(posedge ap_clk);
    // 3 dup ACKs that carry only a D-SACK block below the ACK
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, d0_end, F_ACK, peer_win,
                        sack_opt(d0_seq, d0_end), no_bytes()));
      repeat (50) @(posedge ap_clk);
    end
    // fast retransmit at d0_end, clamped at the (kept) SACK block start
    got = 0;
    while (got == 0) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout waiting for fast retransmit"); return; end
      if (f_payload_len(p) > 0) begin
        tb_check(f_seq(p) == d0_end, $sformatf("fast-rtx seq offset %0d expected 1000", f_seq(p) - d0_seq));
        tb_check(f_payload_len(p) == 1000,
                 $sformatf("fast-rtx len=%0d expected 1000 (stops at the SACKed block)", f_payload_len(p)));
        got = 1;
      end
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 5000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // R13: D-SACK undo (RFC 2883, Linux tcp_try_undo_dsack). Three duplicate
  // ACKs cause a fast recovery; the peer later reports a D-SACK for the first
  // retransmitted segment (the original was only reordered), which restores
  // the cwnd/ssthresh from before the recovery. A D-SACK for another range
  // must not undo.
  task automatic test_dsack_undo();
    bytes_t p, pay;
    bit ok, ok2;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0;
    int got;
    int unsigned cw, ssth, cw0, ssth0, cwr, ssthr;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");
    peer_port = 16'd42600; toe_port = 16'd80;
    peer_seq  = 32'hA100_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    for (int i = 0; i < 8; i++) begin
      pay = gen_payload(1400, 8'h70 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
    end
    got = 0;
    while (got < 8) begin
      wait_pkt(p, 400000, ok2);
      if (!ok2) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1400) begin
        if (got == 0) d0 = f_seq(p);
        got++;
      end
    end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw0   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    ssth0 = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];

    // 3 duplicate ACKs -> fast recovery (retransmits from d0+1400)
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0 + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    repeat (3000) @(posedge ap_clk);
    ssthr = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(ssthr == 4900, $sformatf("ssthresh=%0d expected 4900 on recovery entry", ssthr));
    // full ACK ends the recovery: cwnd deflates to ssthresh
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cwr = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cwr == 4900, $sformatf("cwnd=%0d expected 4900 after recovery", cwr));

    // D-SACK of a later segment: no undo
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win,
                      sack_opt(d0 + 2800, d0 + 4200), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(cw == cwr && ssth == ssthr,
             $sformatf("D-SACK of another range keeps cwnd=%0d ssthresh=%0d", cw, ssth));

    // D-SACK of the first retransmitted segment: undo
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win,
                      sack_opt(d0 + 1400, d0 + 2800), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(cw == cw0, $sformatf("undo restores cwnd=%0d expected %0d", cw, cw0));
    tb_check(ssth == ssth0, $sformatf("undo restores ssthresh=%0d expected %0d", ssth, ssth0));

    // the undo is applied once
    tb_check(dut.tx_sar_table_U0.tx_table_undoValid_U.ram[sid_idx(sid)] == 0, "undo state cleared");

    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
    repeat (2000) @(posedge ap_clk);
  endtask

  // R15: the TOE's own sequence numbers crossing 2^32. The ISN generator
  // registers are steered so that ISS lands ~4.5KB below the wrap; then new
  // ACKs, SACK-guided fast retransmit, recovery exit, D-SACK undo and RFC 5961
  // ACK validation all run with snd_una/snd_nxt/SACK blocks across the wrap.
  task automatic test_tx_seq_wrap();
    bytes_t p, pay, d;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] iss, d0, clk_set, target;
    byte unsigned sent[$];
    int got, diff, tries, soff, rt_bytes, nseg;
    bit found;
    int unsigned cw, cw0, ssth, ssth0;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- steer the ISS: ISN = (rand ^ sid<<16) + isnClock ---
    target = 32'hFFFF_EE6C;              // 2^32 - 4500
    clk_set = 32'hFFFF_0000;
    found = 0;
    for (tries = 0; tries < 8 && !found; tries++) begin
      peer_port = 16'd42700 + tries[15:0]; toe_port = 16'd80;
      peer_seq  = 32'hB200_0000 + tries * 32'd1000; peer_win = 16'hFFFF; peer_ack = 0;
      @(negedge ap_clk);
      dut.metaLoader_U0.ml_randomValue_V = 32'd0;
      dut.metaLoader_U0.isnClock = clk_set;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, 0, F_SYN, 16'hFFFF, syn_options_sack(), no_bytes()));
      expect_flags(F_SYN | F_ACK, "SYN-ACK (ISS steering)", p, 100000, 1);
      if (err_count) return;
      iss = f_seq(p);
      peer_ack = iss + 1;
      peer_seq += 1;
      diff = $signed(target - iss);
      if (diff > -1000 && diff < 1000) begin
        peer_send_seg(F_ACK, no_bytes());
        found = 1;
      end
      else begin
        peer_send_seg(F_RST, no_bytes());
        repeat (300) @(posedge ap_clk);
        // the next try gets the next session id: (rand ^ sid<<16) grows by
        // 1<<16 (rand's upper half is 0 here)
        clk_set += diff - 32'h1_0000;
      end
    end
    tb_check(found, $sformatf("ISS steered below 2^32 (iss=%h after %0d tries)", iss, tries));
    if (!found) return;
    notif_q.delete();
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    // --- 8 x 1400B across the wrap: contiguous seqs, intact payload ---
    d0 = iss + 1;
    sent.delete();
    for (int i = 0; i < 8; i++) begin
      pay = gen_payload(1400, 8'h20 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
      foreach (pay[j]) sent.push_back(pay[j]);
    end
    got = 0;
    while (got < 8) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 0) continue;
      soff = f_seq(p) - d0;
      tb_check(soff == got * 1400 && f_payload_len(p) == 1400,
               $sformatf("segment %0d at offset %0d len %0d", got, soff, f_payload_len(p)));
      d = f_payload(p);
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== sent[soff + i]) begin
          tb_check(0, $sformatf("payload mismatch at stream offset %0d", soff + i));
          return;
        end
      got++;
    end
    tb_info($sformatf("stream wraps 2^32 at offset %0d", 32'h0 - d0));

    // --- new ACK across the wrap point: slow start growth ---
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw0   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    ssth0 = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(dut.tx_sar_table_U0.tx_table_ackd_V_U.ram[sid_idx(sid)] == d0 + 1400, "snd_una advanced");

    // --- 3 dup ACKs, SACK block straddling 2^32 -> selective retransmit ---
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0 + 1400, F_ACK, peer_win,
                        sack_opt(d0 + 2800, d0 + 5600), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    // fast retransmit sends at most 4 segments per event (go-back-N bound)
    rt_bytes = 0; nseg = 0;
    while (nseg < 4) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error($sformatf("timeout waiting for retransmissions (%0d B)", rt_bytes)); return; end
      if (f_payload_len(p) == 0) continue;
      soff = f_seq(p) - d0;
      if (nseg == 0)
        tb_check(soff == 1400, $sformatf("first retransmit at offset %0d expected 1400", soff));
      tb_check(soff >= 1400 && soff + f_payload_len(p) <= 11200
               && (soff + f_payload_len(p) <= 2800 || soff >= 5600),
               $sformatf("retransmit [%0d,+%0d) avoids the SACKed [2800,5600)", soff, f_payload_len(p)));
      d = f_payload(p);
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== sent[soff + i]) begin
          tb_check(0, $sformatf("retransmit payload mismatch at stream offset %0d", soff + i));
          return;
        end
      rt_bytes += f_payload_len(p);
      nseg++;
    end
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(ssth == 4900, $sformatf("ssthresh=%0d expected 4900", ssth));

    // --- full ACK ends the recovery ---
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 4900, $sformatf("cwnd=%0d expected 4900 after recovery", cw));
    tb_check(dut.tx_sar_table_U0.tx_table_ackd_V_U.ram[sid_idx(sid)] == d0 + 11200, "snd_una past the wrap");

    // --- D-SACK of the first retransmitted segment (below the ACK, across
    // the wrap) undoes the reduction ---
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win,
                      sack_opt(d0 + 1400, d0 + 2800), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    tb_check(cw == cw0 && ssth == ssth0,
             $sformatf("D-SACK undo cwnd=%0d ssthresh=%0d expected %0d/%0d", cw, ssth, cw0, ssth0));

    // --- RFC 5961: ACK above snd_nxt is not accepted, answered with an ACK ---
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200 + 1000, F_ACK, peer_win, no_bytes(), no_bytes()));
    expect_flags(F_ACK, "challenge ACK for ACK above snd_nxt", p, 200000, 0);
    if (err_count) return;
    tb_check(f_seq(p) == d0 + 11200, "challenge ACK seq = snd_nxt");
    tb_check(dut.tx_sar_table_U0.tx_table_ackd_V_U.ram[sid_idx(sid)] == d0 + 11200, "snd_una unchanged");

    // --- new data after the wrap goes out at snd_nxt ---
    pay = gen_payload(600, 8'h90);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send after wrap accepted");
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for post-wrap data"); return; end
      if (f_payload_len(p) == 600) got = 1;
    end
    tb_check(f_seq(p) == d0 + 11200, "post-wrap data seq");
    d = f_payload(p);
    for (int i = 0; i < 600; i++)
      if (d[i] !== pay[i]) begin
        tb_check(0, $sformatf("post-wrap payload mismatch at %0d", i));
        return;
      end
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11800, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // R16: NewReno partial ACKs (RFC 6582). A fast retransmit burst is bounded
  // to 4 segments; a partial ACK that covers the burst sends the next one
  // from the new snd_una, a partial ACK below its end sends nothing (no
  // duplicate retransmissions). cwnd is deflated by the acked data + 1 MSS
  // per partial ACK and set to ssthresh on the full ACK.
  task automatic test_newreno_partial();
    bytes_t p, pay, d;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0;
    byte unsigned sent[$];
    int got, soff, nseg, rt_end;
    int unsigned cw, ssth;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42800);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);

    sent.delete();
    for (int i = 0; i < 8; i++) begin
      pay = gen_payload(1400, 8'hA0 + i[7:0]);
      app_send(sid, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("app_send %0d accepted", i));
      foreach (pay[j]) sent.push_back(pay[j]);
    end
    got = 0;
    while (got < 8) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1400) begin
        if (got == 0) d0 = f_seq(p);
        got++;
      end
    end

    // 3 dup ACKs at d0 -> recovery, first burst [0, 4 segments)
    for (int i = 0; i < 3; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, d0, F_ACK, peer_win, no_bytes(), no_bytes()));
      repeat (100) @(posedge ap_clk);
    end
    nseg = 0; rt_end = 0;
    while (nseg < 4) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error("timeout waiting for the first burst"); return; end
      if (f_payload_len(p) == 0) continue;
      soff = f_seq(p) - d0;
      tb_check(soff == rt_end, $sformatf("burst 1 segment at %0d expected %0d", soff, rt_end));
      rt_end = soff + f_payload_len(p);
      nseg++;
    end
    repeat (3000) @(posedge ap_clk);
    ssth = dut.tx_sar_table_U0.tx_table_slowstart_threshold_V_U.ram[sid_idx(sid)];
    cw   = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(ssth == 5600 && cw == 9980,
             $sformatf("recovery entry ssthresh=%0d cwnd=%0d expected 5600/9980", ssth, cw));
    tb_check(rt_end == 5840, $sformatf("first burst ends at %0d expected 5840 (4 x MSS)", rt_end));

    // partial ACK inside the burst: deflate, no retransmission
    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 1400, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (5000) @(posedge ap_clk);
    got = 0;
    while (net_pkts.size() > 0) begin
      p = net_pkts.pop_front();
      if (f_payload_len(p) > 0) got++;
    end
    tb_check(got == 0, $sformatf("no retransmission on a partial ACK inside the burst (%0d sent)", got));
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 10040, $sformatf("partial ACK cwnd=%0d expected 10040 (9980-1400+1460)", cw));
    tb_check(dut.tx_sar_table_U0.tx_table_fastRetransmitted_U.ram[sid_idx(sid)] == 1, "still in recovery");

    // partial ACK covering the burst: next burst from 5840 up to snd_nxt
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 5840, F_ACK, peer_win, no_bytes(), no_bytes()));
    rt_end = 5840;
    while (rt_end < 11200) begin
      wait_pkt(p, 500000, ok);
      if (!ok) begin tb_error($sformatf("timeout waiting for the second burst at %0d", rt_end)); return; end
      if (f_payload_len(p) == 0) continue;
      soff = f_seq(p) - d0;
      tb_check(soff == rt_end, $sformatf("burst 2 segment at %0d expected %0d", soff, rt_end));
      if (soff != rt_end) return;
      d = f_payload(p);
      for (int i = 0; i < d.size(); i++)
        if (d[i] !== sent[soff + i]) begin
          tb_check(0, $sformatf("burst 2 payload mismatch at %0d", soff + i));
          return;
        end
      rt_end = soff + f_payload_len(p);
    end
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 7060, $sformatf("partial ACK cwnd=%0d expected 7060 (10040-4440+1460)", cw));

    // full ACK: recovery ends, cwnd = ssthresh
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0 + 11200, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 5600, $sformatf("full ACK cwnd=%0d expected 5600 (ssthresh)", cw));
    tb_check(dut.tx_sar_table_U0.tx_table_fastRetransmitted_U.ram[sid_idx(sid)] == 0, "recovery ended");

    while (net_pkts.size() > 0) void'(net_pkts.pop_front());
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_ecn();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid, sid2;
    txrsp_t rsp;
    bit [31:0] recover;
    int cwnd0;

    app_listen(16'd80, ok);
    tb_check(ok, "listen(80)");

    // --- ECN-setup SYN (ECE+CWR) -> ECN-setup SYN-ACK (ECE, no CWR), Not-ECT
    peer_port = 16'd42500; toe_port = 16'd80;
    peer_seq = 32'h2000_0000; peer_win = 16'hFFFF;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, 0,
                      F_SYN | F_ECE | F_CWR, 16'hFFFF, syn_options(1), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 50000, 1);
    if (err_count) return;
    tb_check((f_flags(p) & F_ECE) != 0, "SYN-ACK has ECE (ECN accepted)");
    tb_check((f_flags(p) & F_CWR) == 0, "SYN-ACK has no CWR");
    tb_check(f_ecn(p) == 0, "SYN-ACK is Not-ECT");
    peer_ack = f_seq(p) + 1;
    peer_seq += 1;
    peer_send_seg(F_ACK, no_bytes());
    // first data from the peer gives us the session id
    ecn_peer_seg(F_ACK, gen_payload(16, 8'h01), 2'b10);
    wait_notif(n, 200000, ok);
    tb_check(ok, "first data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 16;
    ecn_expect_ack(peer_seq, "ACK of first data", p);
    if (err_count) return;
    tb_check((f_flags(p) & F_ECE) == 0, "no ECE without a CE mark");
    tb_check(f_ecn(p) == 0, "pure ACK is Not-ECT");
    flush_net(2000);

    // --- receiver: CE mark -> immediate ACK with ECE, kept until CWR
    ecn_peer_seg(F_ACK, gen_payload(100, 8'h02), 2'b11);
    peer_seq += 100;
    wait_pkt(p, 3000, ok);   // quick ACK, well before the delayed-ACK timer
    tb_check(ok, "immediate ACK for the CE-marked segment");
    if (!ok) return;
    tb_check(f_ack(p) == peer_seq && (f_flags(p) & F_ECE) != 0,
             $sformatf("CE ACK: ack=%0d ECE=%0d", f_ack(p), (f_flags(p) & F_ECE) != 0));
    tb_check(f_ecn(p) == 0, "ECE ACK is Not-ECT");
    ecn_peer_seg(F_ACK, gen_payload(100, 8'h03), 2'b10);
    peer_seq += 100;
    ecn_expect_ack(peer_seq, "ACK after CE, before CWR", p);
    if (err_count) return;
    tb_check((f_flags(p) & F_ECE) != 0, "ECE repeated until the peer sends CWR");
    ecn_peer_seg(F_ACK | F_CWR, gen_payload(100, 8'h04), 2'b10);
    peer_seq += 100;
    ecn_expect_ack(peer_seq, "ACK of the CWR segment", p);
    if (err_count) return;
    tb_check((f_flags(p) & F_ECE) == 0, "ECE stops after CWR");
    flush_net(2000);

    // --- sender: data is ECT(0); ECE halves cwnd once per window, CWR follows
    // (an oversized write is refused with the usable window = cwnd here)
    app_send(sid, gen_payload(60000, 8'h80), rsp);
    tb_check(rsp.error != 0, "60000B write refused (window probe)");
    cwnd0 = rsp.remaining_space;
    tb_info($sformatf("cwnd before the ECE = %0d", cwnd0));
    ecn_send_data(sid, 1000, 1, 0, "D1");
    if (err_count) return;
    ecn_peer_seg(F_ACK | F_ECE, no_bytes(), 2'b00);
    recover = peer_ack;
    repeat (500) @(posedge ap_clk);
    app_send(sid, gen_payload(60000, 8'h80), rsp);
    tb_check(rsp.error != 0, "60000B write refused (window probe)");
    tb_check(rsp.remaining_space == cwnd0 / 2,
             $sformatf("usable window after ECE = %0d expected %0d", rsp.remaining_space, cwnd0 / 2));
    ecn_send_data(sid, 1000, 1, 1, "D2 (first data after the reduction)");
    if (err_count) return;
    // ECE echoed for data sent before our CWR (ACK up to the recover point):
    // within the hold, no new reduction
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, recover,
                      F_ACK | F_ECE, peer_win, no_bytes(), no_bytes()));
    repeat (500) @(posedge ap_clk);
    ecn_send_data(sid, 1000, 1, 0, "D3 (ECE inside the hold window)");
    if (err_count) return;
    // ECE beyond the recover point: a new congestion event
    ecn_peer_seg(F_ACK | F_ECE, no_bytes(), 2'b00);
    repeat (500) @(posedge ap_clk);
    ecn_send_data(sid, 1000, 1, 1, "D4 (after a second ECE window)");
    if (err_count) return;
    peer_send_seg(F_ACK, no_bytes());
    repeat (500) @(posedge ap_clk);
    flush_net(2000);

    // --- a peer without ECN: no ECE on the SYN-ACK, Not-ECT data, CE ignored
    notif_q.delete();   // unread data notifications of the first session
    do_passive_handshake(16'd80, 16'd42501, 32'h3000_0000);
    if (err_count) return;
    ecn_peer_seg(F_ACK, gen_payload(16, 8'h05), 2'b11);
    wait_notif(n, 200000, ok);
    tb_check(ok, "non-ECN session data notification");
    if (!ok) return;
    sid2 = n.sessionID;
    peer_seq += 16;
    ecn_expect_ack(peer_seq, "ACK on the non-ECN session", p);
    if (err_count) return;
    tb_check((f_flags(p) & F_ECE) == 0, "non-ECN session: CE mark not echoed");
    flush_net(2000);
    ecn_send_data(sid2, 500, 0, 0, "non-ECN session data");
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_challenge_ack();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    byte unsigned rd[$];

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42400);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h11));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    app_read(sid, 8, rd);
    flush_net(5000);

    // (1) RST inside the window but not at RCV.NXT -> challenge ACK
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq + 100, peer_ack, F_RST, peer_win, no_bytes(), no_bytes()));
    expect_challenge_ack("in-window RST");
    // (2) RST+ACK inside the window -> challenge ACK as well
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq + 1, peer_ack, F_RST | F_ACK, peer_win, no_bytes(), no_bytes()));
    expect_challenge_ack("in-window RST+ACK");
    // (3) RST far outside the window -> silently dropped
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq + 32'h4000_0000, peer_ack, F_RST, peer_win, no_bytes(), no_bytes()));
    wait_pkt(p, 20000, ok);
    tb_check(!ok, "no response to out-of-window RST");
    // (4) SYN on the established connection -> challenge ACK
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq + 5000, 0, F_SYN, peer_win, syn_options(1), no_bytes()));
    expect_challenge_ack("SYN in ESTABLISHED");
    // (5) data with an ACK for bytes never sent -> data dropped, ACK
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack + 5000, F_ACK, peer_win, no_bytes(), gen_payload(16, 8'h21)));
    expect_challenge_ack("ACK > SND.NXT");
    // (6) data with an ancient ACK -> data dropped, ACK
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack - 32'h1000_0000, F_ACK, peer_win, no_bytes(), gen_payload(16, 8'h31)));
    expect_challenge_ack("ACK < SND.UNA - MAX.SND.WND");
    repeat (2000) @(posedge ap_clk);
    tb_check(notif_q.size() == 0, $sformatf("no app notification for rejected segments (%0d queued)", notif_q.size()));
    notif_q.delete();

    // (7) the connection is unaffected: valid data is accepted
    peer_send_seg(F_ACK, gen_payload(16, 8'h41));
    wait_notif(n, 200000, ok);
    tb_check(ok && !n.closed && n.length == 16, "valid data after the rejected segments");
    peer_seq += 16;
    expect_flags(F_ACK, "ACK of valid data", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("ACK of valid data ack=%0d expected %0d", f_ack(p), peer_seq));
    app_read(sid, 16, rd);
    tb_check(rd.size() == 16 && rd[0] == 8'h41, "valid data content");
    flush_net(5000);

    // (8) RST exactly at RCV.NXT still resets the connection
    peer_send_seg(F_RST, no_bytes());
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "exact RST closes the connection");
    repeat (2000) @(posedge ap_clk);
  endtask

  // R2: challenge ACK throttling (timer-scaled build only: the 1s budget
  // window is ~156k cycles there). A burst of 2500 in-window RSTs spans at
  // most two budget windows, so between 1000 and 2000 ACKs may come back.
  task automatic test_challenge_ack_limit();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    byte unsigned rd[$];
    int acks;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42410);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h11));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    app_read(sid, 8, rd);
    flush_net(5000);

    tb_quiet = 1;
    acks = 0;
    for (int i = 0; i < 2500; i++) begin
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq + 100 + i, peer_ack, F_RST, peer_win, no_bytes(), no_bytes()));
      while (net_pkts.size() > 0) begin
        p = net_pkts.pop_front();
        if (f_flags(p) == F_ACK) acks++;
      end
    end
    repeat (20000) @(posedge ap_clk);
    while (net_pkts.size() > 0) begin
      p = net_pkts.pop_front();
      if (f_flags(p) == F_ACK) acks++;
    end
    tb_quiet = 0;
    tb_info($sformatf("2500 in-window RSTs -> %0d challenge ACKs", acks));
    tb_check(acks >= 1000 && acks <= 2000, $sformatf("challenge ACKs throttled (%0d)", acks));

    // after a full budget window challenge ACKs are sent again
    repeat (170000) @(posedge ap_clk);
    flush_net(10);
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq + 7, peer_ack, F_RST, peer_win, no_bytes(), no_bytes()));
    expect_challenge_ack("in-window RST after the budget window");
    tb_check(notif_q.size() == 0, "connection survived the RST burst");
    peer_send_seg(F_RST, no_bytes());
    wait_notif(n, 300000, ok);
    tb_check(ok && n.closed, "exact RST closes the connection");
  endtask

  // R3: SYN backlog limit (SYN_BACKLOG_MAX = MAX_SESSIONS/2 = 500). A SYN
  // flood fills the backlog; further SYNs get no SYN-ACK. Leaving
  // SYN_RECEIVED (RST, completed handshake) frees a backlog slot again.
  task automatic syn_from(input bit [15:0] rport, input bit [31:0] seq);
    net_send(make_tcp(PEER_IP, TOE_IP, rport, 16'd80, seq, 0, F_SYN, 16'hFFFF,
                      syn_options(1), no_bytes()));
  endtask

  task automatic test_syn_backlog();
    bytes_t p;
    bit ok;
    int synacks;
    bit [31:0] iss;
    localparam int BACKLOG = 500;

    app_listen(16'd80, ok);
    // flood: BACKLOG half-open sessions
    tb_quiet = 1;
    synacks = 0;
    for (int i = 0; i < BACKLOG; i++) begin
      syn_from(16'd30000 + i, 32'h2000_0000 + i * 32'h100);
      while (net_pkts.size() > 0) begin
        p = net_pkts.pop_front();
        if (f_flags(p) == (F_SYN | F_ACK)) synacks++;
      end
    end
    repeat (20000) @(posedge ap_clk);
    while (net_pkts.size() > 0) begin
      p = net_pkts.pop_front();
      if (f_flags(p) == (F_SYN | F_ACK)) synacks++;
    end
    tb_quiet = 0;
    tb_check(synacks == BACKLOG, $sformatf("%0d SYN-ACKs for %0d SYNs", synacks, BACKLOG));
    tb_info($sformatf("half-open count = %0d", dut.state_table_U0.stt_halfOpen));

    // backlog full: the next SYN is dropped
    syn_from(16'd31000, 32'h3000_0000);
    wait_pkt(p, 30000, ok);
    tb_check(!ok, "no SYN-ACK while the SYN backlog is full");

    // RST on one half-open session frees a slot
    net_send(make_tcp(PEER_IP, TOE_IP, 16'd30000, 16'd80, 32'h2000_0001, 0, F_RST,
                      16'hFFFF, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    flush_net(10);
    syn_from(16'd31000, 32'h3000_0000);
    expect_flags(F_SYN | F_ACK, "SYN-ACK after a backlog slot was freed", p, 50000, 0);
    if (err_count) return;
    iss = f_seq(p);
    // complete this handshake -> ESTABLISHED frees its slot too
    net_send(make_tcp(PEER_IP, TOE_IP, 16'd31000, 16'd80, 32'h3000_0001, iss + 1, F_ACK,
                      16'hFFFF, no_bytes(), no_bytes()));
    repeat (3000) @(posedge ap_clk);
    flush_net(10);
    syn_from(16'd31001, 32'h3100_0000);
    expect_flags(F_SYN | F_ACK, "SYN-ACK after a handshake completed", p, 50000, 0);
    if (err_count) return;
    // ... and the backlog is full again
    repeat (3000) @(posedge ap_clk);
    flush_net(10);
    syn_from(16'd31002, 32'h3200_0000);
    wait_pkt(p, 30000, ok);
    tb_check(!ok, "backlog full again");
    tb_check(dut.state_table_U0.stt_halfOpen == BACKLOG,
             $sformatf("half-open count %0d expected %0d", dut.state_table_U0.stt_halfOpen, BACKLOG));

    // the established connection is unaffected and carries data
    net_send(make_tcp(PEER_IP, TOE_IP, 16'd31000, 16'd80, 32'h3000_0001, iss + 1, F_ACK,
                      16'hFFFF, no_bytes(), gen_payload(8, 8'h51)));
    expect_flags(F_ACK, "ACK of data on the established connection", p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == 32'h3000_0009, $sformatf("data ACK=%0h", f_ack(p)));
  endtask

  // R4: TIME_WAIT reuse (RFC 1122 4.2.2.13 / RFC 6191)
  // active close by the TOE on the current connection -> TIME_WAIT;
  // returns the session id
  task automatic close_to_time_wait(output bit [15:0] sid);
    bytes_t p;
    bit ok;
    notif_t n;
    bit [31:0] fin_seq;
    peer_send_seg(F_ACK, gen_payload(8, 8'h41));
    wait_notif(n, 200000, ok);
    tb_check(ok, "data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;
    app_close(sid);
    expect_flags(F_FIN, "TOE FIN", p, 400000, 1);
    if (err_count) return;
    fin_seq = f_seq(p);
    peer_ack = fin_seq + 1;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, peer_ack, F_FIN | F_ACK, peer_win, no_bytes(), no_bytes()));
    peer_seq += 1;
    expect_flags(F_ACK, "ACK of peer FIN", p, 400000, 0);
    if (err_count) return;
    wait_notif(n, 200000, ok); // closed notification
    repeat (2000) @(posedge ap_clk);
    tb_check(dut.close_timer_U0.closeTimerTable_U.ram[sid_idx(sid)][32] == 1'b1,
             "TIME_WAIT timer running");
  endtask

  // SYN in TIME_WAIT that must be accepted: SYN-ACK, handshake, data on the
  // same (reused) session
  task automatic expect_tw_reuse(input string what, input bit [31:0] seq, input bytes_t opts,
                                 input bit [15:0] sid);
    bytes_t p;
    bit ok;
    notif_t n;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, seq, 0, F_SYN, 16'hFFFF,
                      opts, no_bytes()));
    expect_flags(F_SYN | F_ACK, $sformatf("SYN-ACK for %s", what), p, 100000, 1);
    if (err_count) return;
    tb_check(f_ack(p) == seq + 1, $sformatf("%s: SYN-ACK ack=%0d expected %0d", what, f_ack(p), seq + 1));
    peer_seq = seq + 1;
    peer_ack = f_seq(p) + 1;
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
    peer_send_seg(F_ACK, gen_payload(16, 8'h51));
    wait_notif(n, 200000, ok);
    tb_check(ok, $sformatf("%s: data notification on the new connection", what));
    if (ok) tb_check(n.sessionID == sid, $sformatf("%s: session %0d reused (got %0d)", what, sid, n.sessionID));
    peer_seq += 16;
    expect_flags(F_ACK, $sformatf("%s: ACK of new data", what), p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("%s: ack=%0d expected %0d", what, f_ack(p), peer_seq));
    tb_check(dut.close_timer_U0.closeTimerTable_U.ram[sid_idx(sid)][32] == 1'b0,
             $sformatf("%s: TIME_WAIT timer cancelled", what));
  endtask

  task automatic test_time_wait_reuse();
    bit ok;
    bit [15:0] sid;
    bit [31:0] toe_ts, old_seq;

    app_listen(16'd80, ok);
    // (1) no timestamps: decided by sequence number
    do_passive_handshake(16'd80, 16'd42600, 32'h4000_0000);
    if (err_count) return;
    close_to_time_wait(sid);
    if (err_count) return;
    // old SYN (seq not beyond RCV.NXT) -> ACK, no new connection
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq - 32'd100, 0, F_SYN,
                      16'hFFFF, syn_options(1), no_bytes()));
    expect_challenge_ack("old SYN in TIME_WAIT");
    if (err_count) return;
    expect_tw_reuse("new SYN", peer_seq + 32'h0010_0000, syn_options(1), sid);
    if (err_count) return;

    // (2) timestamps: decided by TSval, not by sequence number
    do_ts_handshake(16'd80, 16'd42601, 32'h5000_0000, 32'd60_000, toe_ts);
    if (err_count) return;
    close_to_time_wait(sid);
    if (err_count) return;
    old_seq = peer_seq;
    // newer sequence number but older TSval -> rejected
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, old_seq + 32'h0010_0000, 0, F_SYN,
                      16'hFFFF, ts_syn_options(32'd10_000), no_bytes()));
    expect_challenge_ack("SYN with old TSval in TIME_WAIT");
    if (err_count) return;
    // older sequence number but newer TSval -> accepted
    expect_tw_reuse("SYN with new TSval", old_seq - 32'h0010_0000, ts_syn_options(32'd90_000), sid);
  endtask

  // R5: an unanswered SYN-ACK is retransmitted 4 times, then the half-open
  // session is released silently - no notification to the application,
  // which never saw the connection (timer-scaled build)
  task automatic test_synack_giveup();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [31:0] iss;
    int rtx, nn, base_deletes;

    app_listen(16'd80, ok);
    base_deletes = cam_delete_count;
    syn_from(16'd42700, 32'h7000_0000);
    expect_flags(F_SYN | F_ACK, "SYN-ACK", p, 100000, 1);
    if (err_count) return;
    iss = f_seq(p);
    for (rtx = 1; rtx <= 4; rtx++) begin
      ok = 0;
      while (!ok) begin
        wait_pkt(p, 6_000_000, ok);
        if (!ok) begin tb_error($sformatf("timeout waiting for SYN-ACK retransmission %0d", rtx)); return; end
        if (f_flags(p) != (F_SYN | F_ACK)) ok = 0;
      end
      tb_check(f_seq(p) == iss, $sformatf("SYN-ACK rtx %0d seq", rtx));
      tb_info($sformatf("SYN-ACK retransmission %0d seen", rtx));
    end
    // give-up: CAM entry deleted, backlog slot freed, no app notification
    nn = 0;
    while (cam_delete_count == base_deletes && nn < 8_000_000) begin @(posedge ap_clk); nn++; end
    tb_check(cam_delete_count > base_deletes, "half-open session released after SYN-ACK retries");
    repeat (1000) @(posedge ap_clk);
    tb_check(dut.state_table_U0.stt_halfOpen == 0,
             $sformatf("half-open count %0d expected 0", dut.state_table_U0.stt_halfOpen));
    wait_notif(n, 200000, ok);
    tb_check(!ok, $sformatf("no application notification for the dropped half-open session (got sid=%0d closed=%0d)",
                            n.sessionID, n.closed));
    // the port still accepts new connections
    syn_from(16'd42701, 32'h7100_0000);
    expect_flags(F_SYN | F_ACK, "SYN-ACK for a new SYN", p, 100000, 1);
  endtask

  // R6: simultaneous open (RFC 793 fig. 8). The app opens, the peer's SYN
  // crosses ours; the TOE answers with a SYN-ACK that keeps its ISS.
  // returns the TOE ISS; peer_* are set up for the crossing SYN
  task automatic sim_open_start(input bit [15:0] rport, input bit [31:0] pseq,
                                output bit [31:0] iss);
    bytes_t p;
    openrsp_t orsp;
    while (openrsp_q.size() > 0) orsp = openrsp_q.pop_front();
    app_open(PEER_IP, rport);
    expect_flags(F_SYN, "SYN", p, 100000, 0);
    if (err_count) return;
    iss       = f_seq(p);
    toe_port  = f_src_port(p);
    peer_port = rport;
    peer_seq  = pseq;
    peer_win  = 16'hFFFF;
    // crossing SYN (no ACK)
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, 0, F_SYN, 16'hFFFF,
                      syn_options(1), no_bytes()));
    expect_flags(F_SYN | F_ACK, "SYN-ACK of simultaneous open", p, 100000, 1);
    if (err_count) return;
    tb_check(f_seq(p) == iss, $sformatf("SYN-ACK keeps the ISS (seq=%0d iss=%0d)", f_seq(p), iss));
    tb_check(f_ack(p) == peer_seq + 1, $sformatf("SYN-ACK ack=%0d expected %0d", f_ack(p), peer_seq + 1));
    peer_seq += 1;
    peer_ack  = iss + 1;
  endtask

  task automatic expect_open_rsp(input string what, input bit success, output bit [15:0] sid);
    openrsp_t orsp;
    int n;
    n = 0;
    while (openrsp_q.size() == 0 && n < 100000) begin @(posedge ap_clk); n++; end
    tb_check(openrsp_q.size() > 0, $sformatf("%s: openConnRsp received", what));
    if (openrsp_q.size() == 0) return;
    orsp = openrsp_q.pop_front();
    tb_check((orsp.success != 0) == success, $sformatf("%s: openConnRsp success=%0d expected %0d", what, orsp.success, success));
    sid = orsp.sessionID;
  endtask

  // data in both directions on an opened connection
  task automatic sim_open_data(input string what, input bit [15:0] sid);
    bytes_t p, pay;
    bit ok;
    notif_t n;
    txrsp_t rsp;
    peer_send_seg(F_ACK, gen_payload(8, 8'h61));
    wait_notif(n, 200000, ok);
    tb_check(ok, $sformatf("%s: rx data notification", what));
    if (ok) tb_check(n.sessionID == sid, $sformatf("%s: rx notification session", what));
    peer_seq += 8;
    expect_flags(F_ACK, $sformatf("%s: ACK of rx data", what), p, 400000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq, $sformatf("%s: ack=%0d expected %0d", what, f_ack(p), peer_seq));
    pay = gen_payload(32, 8'h71);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, $sformatf("%s: app_send accepted (err=%0d)", what, rsp.error));
    ok = 0;
    while (!ok) begin
      wait_pkt(p, 300000, ok);
      if (!ok) begin tb_error($sformatf("%s: timeout waiting for tx data", what)); return; end
      if (f_payload_len(p) == 0) ok = 0;
    end
    tb_check(f_payload_len(p) == 32 && f_seq(p) == peer_ack,
             $sformatf("%s: tx data len=%0d seq=%0d expected 32/%0d", what, f_payload_len(p), f_seq(p), peer_ack));
    peer_ack += 32;
    peer_send_seg(F_ACK, no_bytes());
    repeat (2000) @(posedge ap_clk);
  endtask

  task automatic test_simultaneous_open();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] iss;

    // (A) the peer's SYN-ACK completes the handshake -> ACK + open success
    sim_open_start(16'd60100, 32'h8000_0000, iss);
    if (err_count) return;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq - 1, peer_ack,
                      F_SYN | F_ACK, 16'hFFFF, syn_options(1), no_bytes()));
    expect_flags(F_ACK, "ACK of the peer's SYN-ACK", p, 100000, 0);
    if (err_count) return;
    tb_check(f_ack(p) == peer_seq && f_seq(p) == peer_ack,
             $sformatf("(A) ACK seq/ack %0d/%0d expected %0d/%0d", f_seq(p), f_ack(p), peer_ack, peer_seq));
    expect_open_rsp("(A)", 1, sid);
    if (err_count) return;
    sim_open_data("(A)", sid);
    if (err_count) return;

    // (B) a plain ACK of our SYN completes it
    sim_open_start(16'd60101, 32'h8100_0000, iss);
    if (err_count) return;
    peer_send_seg(F_ACK, no_bytes());
    expect_open_rsp("(B)", 1, sid);
    if (err_count) return;
    sim_open_data("(B)", sid);
    if (err_count) return;

    // (C) a RST refuses it -> open failure, no rx notification
    sim_open_start(16'd60102, 32'h8200_0000, iss);
    if (err_count) return;
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port, peer_seq, 0, F_RST, 16'h0,
                      no_bytes(), no_bytes()));
    expect_open_rsp("(C)", 0, sid);
    wait_notif(n, 100000, ok);
    tb_check(!ok, "(C) no rx notification for the refused open");
    repeat (1000) @(posedge ap_clk);
    tb_check(dut.state_table_U0.stt_halfOpen == 0,
             $sformatf("half-open count %0d expected 0", dut.state_table_U0.stt_halfOpen));
  endtask

  // R6: a simultaneous open whose SYN-ACK is never answered reports a
  // failed open to the application after the retries (timer-scaled build)
  task automatic test_simopen_giveup();
    bytes_t p;
    bit ok;
    notif_t n;
    bit [15:0] sid;
    bit [31:0] iss;
    int rtx;

    sim_open_start(16'd60200, 32'h8300_0000, iss);
    if (err_count) return;
    for (rtx = 1; rtx <= 4; rtx++) begin
      ok = 0;
      while (!ok) begin
        wait_pkt(p, 6_000_000, ok);
        if (!ok) begin tb_error($sformatf("timeout waiting for SYN-ACK retransmission %0d", rtx)); return; end
        if (f_flags(p) != (F_SYN | F_ACK)) ok = 0;
      end
      tb_check(f_seq(p) == iss, $sformatf("SYN-ACK rtx %0d keeps the ISS", rtx));
    end
    // give-up: failed open reported (wait past the last backoff)
    rtx = 0;
    while (openrsp_q.size() == 0 && rtx < 8_000_000) begin @(posedge ap_clk); rtx++; end
    expect_open_rsp("give-up", 0, sid);
    wait_notif(n, 100000, ok);
    tb_check(!ok, "no rx notification for the failed simultaneous open");
  endtask

  // G2: idle restart (RFC 5681 4.1). Requires the timer-scaled build: the
  // idle threshold is ~153 units of 1024 cycles ~= 157k cycles. After the
  // connection sits idle with nothing outstanding, the next transmission
  // restarts from the initial window (14600) instead of the stale cwnd.
  task automatic test_cwnd_idle_restart();
    bytes_t p, pay;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    int unsigned cw;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42400);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 16060, $sformatf("cwnd=%0d expected 16060 (> IW) before idle", cw));

    // idle well past the scaled threshold, nothing outstanding
    repeat (400_000) @(posedge ap_clk);

    // next transmission triggers the restart check
    pay = gen_payload(100, 8'hC1);
    app_send(sid, pay, rsp);
    tb_check(rsp.error == 0, "app_send after idle accepted");
    got = 0;
    while (!got) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout waiting for post-idle segment"); return; end
      if (f_payload_len(p) == 100) got = 1;
    end
    repeat (2000) @(posedge ap_clk);
    cw = dut.tx_sar_table_U0.tx_table_cong_window_V_U.ram[sid_idx(sid)];
    tb_check(cw == 14600, $sformatf("cwnd=%0d expected 14600 (restart window) after idle", cw));
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, f_seq(p) + 100, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask

  // G3: a timer RTO retransmits exactly ONE segment (loss window = 1 MSS);
  // the old go-back-N burst of up to 4 segments is kept only for fast
  // retransmit. Requires the timer-scaled build.
  task automatic test_rto_single_seg();
    bytes_t p, pay;
    bit ok, got;
    notif_t n;
    bit [15:0] sid;
    txrsp_t rsp;
    bit [31:0] d0_seq;
    int nseg;

    app_listen(16'd80, ok);
    do_passive_handshake(16'd80, 16'd42500);
    if (err_count) return;
    peer_send_seg(F_ACK, gen_payload(8, 8'h01));
    wait_notif(n, 200000, ok);
    tb_check(ok, "initial data notification");
    if (!ok) return;
    sid = n.sessionID;
    peer_seq += 8;
    expect_flags(F_ACK, "ACK of 8B", p, 400000, 0);
    if (err_count) return;

    // 3 x 1000B in flight, peer stays silent
    for (int i = 0; i < 3; i++) begin
      pay = gen_payload(1000, 8'hD0 + i[7:0]);
      app_send(sid, pay, rsp);
    end
    nseg = 0;
    while (nseg < 3) begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin tb_error("timeout collecting data segments"); return; end
      if (f_payload_len(p) == 1000) begin
        if (nseg == 0) d0_seq = f_seq(p);
        nseg++;
      end
    end

    // RTO: exactly one retransmission (the first segment)
    got = 0;
    while (!got) begin
      wait_pkt(p, 1_000_000, ok);
      if (!ok) begin tb_error("timeout waiting for RTO retransmission"); return; end
      if (f_payload_len(p) != 0) got = 1;
    end
    // go-back-N repacketizes: one full-MSS segment from snd_una is correct
    tb_check(f_seq(p) == d0_seq && f_payload_len(p) == 1460, "RTO resends one full-MSS segment from snd_una");
    // quiet window shorter than the backed-off next RTO: no further data
    got = 0;
    wait_pkt(p, 30000, ok);
    if (ok && f_payload_len(p) != 0) got = 1;
    tb_check(!got, "only one segment retransmitted per RTO");

    // clean up: ACK everything
    net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                      peer_seq, d0_seq + 3000, F_ACK, peer_win, no_bytes(), no_bytes()));
    repeat (2000) @(posedge ap_clk);
  endtask


  //---------------------------------------------------------------------------
  // Multiple local interfaces (4 IP addresses on one core)
  //---------------------------------------------------------------------------
  // waits for the next packet of the TOE that carries payload
  task automatic wait_data_pkt(output bytes_t p, input string what);
    bit ok;
    forever begin
      wait_pkt(p, 200000, ok);
      if (!ok) begin
        tb_error($sformatf("timeout waiting for %s", what));
        return;
      end
      if (f_payload_len(p) != 0) return;
    end
  endtask

  // One connection per interface, all with the same peer address, peer port
  // and local port: only the local address tells them apart. Checks that
  //  - each is its own session and answers from its own address
  //  - notifications, rx meta data and open responses carry the interface ID
  //    in sessionID[15:14]
  //  - tx, rx and close requests work with and without the interface ID in
  //    the session ID
  //  - an active open leaves from the interface of the request
  task automatic test_multi_if();
    bytes_t p, pay;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    txrsp_t rsp;
    openrsp_t orsp;
    int nn;
    bit [15:0] sid  [NUM_IF];
    bit [31:0] pseq [NUM_IF];
    bit [31:0] pack [NUM_IF];
    bit [15:0] eport[NUM_IF];
    bit [15:0] h;

    tb_if_strict = 0;
    for (int k = 0; k < NUM_IF; k++) begin
      app_listen(16'd80, ok, k);
      tb_check(ok, $sformatf("listen(80) on if %0d accepted", k));
    end

    // --- passive open on every interface: same peer, same ports ---
    for (int k = 0; k < NUM_IF; k++) begin
      TOE_IP = IF_IP[k];
      do_passive_handshake(16'd80, 16'd41000, 32'h1000_0000 + k * 32'h0100_0000);
      if (err_count) return;
      pseq[k] = peer_seq; pack[k] = peer_ack;
    end
    repeat (2000) @(posedge ap_clk);
    tb_check(cam.size() == NUM_IF, $sformatf("%0d sessions in the CAM, expected %0d", cam.size(), NUM_IF));
    tb_check(cam_insert_count == NUM_IF, "one CAM insert per interface");

    // --- data to each of them (reverse order): notification with interface ID ---
    for (int k = NUM_IF-1; k >= 0; k--) begin
      TOE_IP = IF_IP[k];
      peer_seq = pseq[k]; peer_ack = pack[k];
      pay = gen_payload(40 + k, 8'h10 * (k + 1));
      peer_send_seg(F_ACK, pay);
      wait_notif(n, 100000, ok);
      tb_check(ok, $sformatf("if %0d: data notification", k));
      if (!ok) return;
      tb_check(n.length == 40 + k, $sformatf("if %0d: notification length %0d", k, n.length));
      tb_check(sid_if(n.sessionID) == k, $sformatf("if %0d: notification carries interface %0d", k, sid_if(n.sessionID)));
      tb_check(n.dstPort == 80 && !n.closed, $sformatf("if %0d: notification port/closed", k));
      sid[k] = n.sessionID;
      pseq[k] += 40 + k;
    end
    // (written with begin/end and variables: xsim 2026.1 compared wrong values in the one-line form)
    for (int a = 0; a < NUM_IF; a++) begin
      for (int b = a + 1; b < NUM_IF; b++) begin
        int ia, ib;
        ia = sid_idx(sid[a]);
        ib = sid_idx(sid[b]);
        tb_check(ia != ib, $sformatf("if %0d and if %0d have different sessions", a, b));
      end
    end

    // --- app reads: the request may or may not carry the interface ID, the
    //     meta data of the response always does. Read in the order of
    //     arrival: with RX_DDR_BYPASS the data of all sessions is in one FIFO ---
    for (int k = NUM_IF-1; k >= 0; k--) begin
      pay = gen_payload(40 + k, 8'h10 * (k + 1));
      rxmeta_q.delete();
      h = k[0] ? {2'b00, sid_idx(sid[k])} : sid[k];
      app_read(h, 40 + k, rdata);
      tb_check(rdata.size() == 40 + k, $sformatf("if %0d: app_read size %0d", k, rdata.size()));
      for (int i = 0; i < 40 + k && i < rdata.size(); i++)
        if (rdata[i] != pay[i]) begin
          tb_check(0, $sformatf("if %0d: payload byte %0d mismatch", k, i));
          break;
        end
      nn = 0;
      while (rxmeta_q.size() == 0 && nn < 1000) begin @(posedge ap_clk); nn++; end
      tb_check(rxmeta_q.size() == 1 && rxmeta_q[0] == sid[k],
               $sformatf("if %0d: rxDataRspMeta %h expected %h", k, rxmeta_q.size() ? rxmeta_q[0] : 16'hFFFF, sid[k]));
    end
    flush_net(40000);

    // --- app sends: leaves from the address of the session's interface;
    //     txDataRsp echoes the session ID as given ---
    for (int k = 0; k < NUM_IF; k++) begin
      pay = gen_payload(100 + k, 8'h50 + k);
      h = k[0] ? {2'b00, sid_idx(sid[k])} : sid[k];
      app_send(h, pay, rsp);
      tb_check(rsp.error == 0, $sformatf("if %0d: txDataRsp error %0d", k, rsp.error));
      tb_check(rsp.sessionID == h, $sformatf("if %0d: txDataRsp session ID %h expected %h", k, rsp.sessionID, h));
      wait_data_pkt(p, $sformatf("data from if %0d", k));
      if (err_count) return;
      tb_check(f_src_ip(p) == IF_IP[k], $sformatf("if %0d: data src ip %h expected %h", k, f_src_ip(p), IF_IP[k]));
      tb_check(f_dst_ip(p) == PEER_IP && f_src_port(p) == 80 && f_dst_port(p) == 16'd41000, $sformatf("if %0d: data tuple", k));
      tb_check(f_seq(p) == pack[k], $sformatf("if %0d: data seq %0d expected %0d", k, f_seq(p), pack[k]));
      tb_check(f_ack(p) == pseq[k], $sformatf("if %0d: data ack %0d expected %0d", k, f_ack(p), pseq[k]));
      tb_check(f_payload_len(p) == 100 + k, $sformatf("if %0d: data length %0d", k, f_payload_len(p)));
      begin
        bytes_t d;
        d = f_payload(p);
        for (int i = 0; i < d.size() && i < pay.size(); i++)
          if (d[i] != pay[i]) begin
            tb_check(0, $sformatf("if %0d: tx payload byte %0d mismatch", k, i));
            break;
          end
      end
      pack[k] += 100 + k;
      TOE_IP = IF_IP[k];
      peer_seq = pseq[k]; peer_ack = pack[k];
      peer_send_seg(F_ACK, no_bytes());
    end
    flush_net(2000);

    // --- a segment for the session of interface 0 sent to the address of
    //     interface 1 with a sequence number that only fits interface 0:
    //     it belongs to the (other) session of interface 1 and must not
    //     reach the application as data of either ---
    TOE_IP = IF_IP[1];
    peer_seq = pseq[0]; peer_ack = pack[0];
    peer_send_seg(F_ACK, gen_payload(16, 8'hEE));
    wait_notif(n, 20000, ok);
    tb_check(!ok, "segment of the interface 0 session is not accepted on interface 1");
    flush_net(20000);

    // --- app closes: FIN from the right address ---
    for (int k = 0; k < NUM_IF; k++) begin
      h = k[0] ? sid[k] : {2'b00, sid_idx(sid[k])};
      app_close(h);
      TOE_IP = IF_IP[k];
      peer_seq = pseq[k]; peer_ack = pack[k];
      expect_flags(F_FIN, $sformatf("FIN of if %0d", k), p, 400000, 1);
      if (err_count) return;
      tb_check(f_src_ip(p) == IF_IP[k], $sformatf("if %0d: FIN src ip %h expected %h", k, f_src_ip(p), IF_IP[k]));
      tb_check(f_seq(p) == pack[k], $sformatf("if %0d: FIN seq", k));
      peer_ack_fin(p);
      if (err_count) return;
    end
    flush_net(2000);

    // --- active open from every interface to the same peer address/port ---
    for (int k = 0; k < NUM_IF; k++) begin
      TOE_IP = IF_IP[k];
      app_open(PEER_IP, 16'd60000, k);
      // delayed ACKs of the sessions opened before may still come out
      // (builds with scaled timers): skip them
      expect_flags(F_SYN, $sformatf("SYN of if %0d", k), p, 100000, 1);
      if (err_count) return;
      tb_check(f_src_ip(p) == IF_IP[k], $sformatf("if %0d: SYN src ip %h expected %h", k, f_src_ip(p), IF_IP[k]));
      tb_check(f_dst_ip(p) == PEER_IP && f_dst_port(p) == 16'd60000, $sformatf("if %0d: SYN destination", k));
      eport[k]  = f_src_port(p);
      toe_port  = eport[k];
      peer_port = 16'd60000;
      peer_seq  = 32'h2000_0000 + k * 32'h0100_0000;
      peer_ack  = f_seq(p) + 1;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, peer_ack, F_SYN | F_ACK, 16'hFFFF,
                        syn_options(1), no_bytes()));
      peer_seq += 1;
      do begin
        expect_flags(F_ACK, "final ACK of 3WHS", p, 100000, 0);
        if (err_count) return;
      end while (f_src_port(p) != eport[k]); // not a late ACK of an earlier session
      tb_check(f_src_ip(p) == IF_IP[k], $sformatf("if %0d: 3WHS ACK src ip", k));
      nn = 0;
      while (openrsp_q.size() == 0 && nn < 50000) begin @(posedge ap_clk); nn++; end
      tb_check(openrsp_q.size() > 0, $sformatf("if %0d: openConnRsp received", k));
      if (openrsp_q.size() == 0) return;
      orsp = openrsp_q.pop_front();
      tb_check(orsp.success != 0, $sformatf("if %0d: openConnRsp success", k));
      tb_check(sid_if(orsp.sessionID) == k, $sformatf("if %0d: openConnRsp carries interface %0d", k, sid_if(orsp.sessionID)));
      // data from the peer: notification of the new session
      peer_send_seg(F_ACK, gen_payload(8, 8'h70 + k));
      peer_seq += 8;
      wait_notif(n, 100000, ok);
      tb_check(ok && n.sessionID == orsp.sessionID && n.length == 8, $sformatf("if %0d: data notification of the opened session", k));
      // peer resets: close notification with the interface ID
      peer_send_seg(F_RST, no_bytes());
      wait_notif(n, 300000, ok);
      tb_check(ok && n.closed && n.sessionID == orsp.sessionID, $sformatf("if %0d: close notification of the opened session", k));
    end
    repeat (2000) @(posedge ap_clk);
  endtask


  // waits for a packet of interface k that acknowledges ackval
  task automatic wait_ack_from(input int k, input bit [31:0] ackval, input string what);
    bytes_t p;
    bit ok;
    forever begin
      wait_pkt(p, 400000, ok);
      if (!ok) begin
        tb_error($sformatf("timeout waiting for %s", what));
        return;
      end
      if (f_src_ip(p) == IF_IP[k] && f_ack(p) == ackval) return;
    end
  endtask

  // Out of order segments on all interfaces at the same time. The four
  // connections only differ in the local address, and their segments are
  // interleaved: segment B (behind a 1000 byte hole) goes to every interface
  // first, then the holes are filled in another order.
  //  RX_DDR_BYPASS=0: B is buffered per session, filling the hole delivers
  //                   A+B of that interface and nothing of the others
  //  RX_DDR_BYPASS=1: B is dropped and has to be sent again
  task automatic test_multi_if_ooo();
    bytes_t p, payA, payB;
    bit ok;
    notif_t n;
    byte unsigned rdata[$];
    bit [15:0] sid  [NUM_IF];
    bit [31:0] base [NUM_IF];
    bit [31:0] pack [NUM_IF];
    int order [NUM_IF] = '{2, 0, 3, 1};
    int rorder[NUM_IF] = '{1, 3, 0, 2};
    int k;

    tb_if_strict = 0;
    for (int i = 0; i < NUM_IF; i++) begin
      app_listen(16'd80, ok, i);
      tb_check(ok, $sformatf("listen(80) on if %0d", i));
    end
    for (int i = 0; i < NUM_IF; i++) begin
      TOE_IP = IF_IP[i];
      do_passive_handshake(16'd80, 16'd41002, 32'h3000_0000 + i * 32'h0010_0000);
      if (err_count) return;
      base[i] = peer_seq; pack[i] = peer_ack;
    end
    flush_net(2000);

    // --- segment B of every interface arrives before its segment A ---
    for (int i = 0; i < NUM_IF; i++) begin
      TOE_IP = IF_IP[i];
      peer_seq = base[i] + 1000; peer_ack = pack[i];
      peer_send_seg(F_ACK, gen_payload(500, 8'h90 + i * 8'h13));
      expect_flags(F_ACK, $sformatf("dup ACK of if %0d", i), p, 100000, 0);
      if (err_count) return;
      tb_check(f_src_ip(p) == IF_IP[i], $sformatf("if %0d: dup ACK src ip %h", i, f_src_ip(p)));
      tb_check(f_ack(p) == base[i], $sformatf("if %0d: dup ACK ack=%0d expected %0d", i, f_ack(p), base[i]));
    end
    repeat (5000) @(posedge ap_clk);
    tb_check(notif_q.size() == 0, "no notification while all holes are open");
    flush_net(100);

    // --- fill the holes in another order ---
    for (int j = 0; j < NUM_IF; j++) begin
      k = order[j];
      payA = gen_payload(1000, 8'h20 + k * 8'h11);
      payB = gen_payload(500, 8'h90 + k * 8'h13);
      TOE_IP = IF_IP[k];
      peer_seq = base[k]; peer_ack = pack[k];
      peer_send_seg(F_ACK, payA);
      wait_notif(n, 100000, ok);
      tb_check(ok, $sformatf("if %0d: notification after segment A", k));
      if (!ok) return;
      tb_check(sid_if(n.sessionID) == k, $sformatf("if %0d: notification carries interface %0d", k, sid_if(n.sessionID)));
      sid[k] = n.sessionID;
`ifdef NO_RX_BYPASS
      tb_check(n.length == 1500, $sformatf("if %0d: hole filled, notified %0d expected 1500", k, n.length));
`else
      tb_check(n.length == 1000, $sformatf("if %0d: segment A notified %0d expected 1000", k, n.length));
      // B was dropped: send it again, now in order
      peer_seq = base[k] + 1000;
      peer_send_seg(F_ACK, payB);
      wait_notif(n, 100000, ok);
      tb_check(ok && n.length == 500 && n.sessionID == sid[k], $sformatf("if %0d: segment B notified", k));
      // the data of all sessions is in one FIFO: read in the order of
      // arrival, one segment per request
      app_read(sid[k], 1000, rdata);
      tb_check(rdata.size() == 1000, $sformatf("if %0d: app_read A size %0d", k, rdata.size()));
      for (int i = 0; i < rdata.size(); i++)
        if (rdata[i] != payA[i]) begin
          tb_check(0, $sformatf("if %0d: segment A byte %0d mismatch", k, i));
          break;
        end
      app_read(sid[k], 500, rdata);
      tb_check(rdata.size() == 500, $sformatf("if %0d: app_read B size %0d", k, rdata.size()));
      for (int i = 0; i < rdata.size(); i++)
        if (rdata[i] != payB[i]) begin
          tb_check(0, $sformatf("if %0d: segment B byte %0d mismatch", k, i));
          break;
        end
`endif
      wait_ack_from(k, base[k] + 1500, $sformatf("ACK of A+B from if %0d", k));
      if (err_count) return;
      // nothing of the other interfaces is delivered by this
      repeat (2000) @(posedge ap_clk);
      tb_check(notif_q.size() == 0, $sformatf("if %0d: no notification of another interface", k));
    end

`ifdef NO_RX_BYPASS
    // --- read in yet another order: every session has its own A+B ---
    for (int j = 0; j < NUM_IF; j++) begin
      k = rorder[j];
      payA = gen_payload(1000, 8'h20 + k * 8'h11);
      payB = gen_payload(500, 8'h90 + k * 8'h13);
      app_read(sid[k], 1500, rdata);
      tb_check(rdata.size() == 1500, $sformatf("if %0d: app_read size %0d", k, rdata.size()));
      for (int i = 0; i < rdata.size(); i++)
        if (rdata[i] != (i < 1000 ? payA[i] : payB[i-1000])) begin
          tb_check(0, $sformatf("if %0d: payload byte %0d mismatch", k, i));
          break;
        end
    end
`endif
    // (written with begin/end and variables: xsim 2026.1 compared wrong values in the one-line form)
    for (int a = 0; a < NUM_IF; a++) begin
      for (int b = a + 1; b < NUM_IF; b++) begin
        int ia, ib;
        ia = sid_idx(sid[a]);
        ib = sid_idx(sid[b]);
        tb_check(ia != ib, $sformatf("if %0d and if %0d have different sessions", a, b));
      end
    end
    repeat (2000) @(posedge ap_clk);
  endtask


  // SYN to lport of interface k: expects a handshake (open) or a RST
  task automatic check_listen(input int k, input bit [15:0] lport, input bit [15:0] rport, input bit open);
    bytes_t p;
    TOE_IP = IF_IP[k];
    if (open) begin
      do_passive_handshake(lport, rport, 32'h4000_0000 + rport * 32'h0001_0000);
      tb_check(err_count == 0, $sformatf("port %0d is open on if %0d", lport, k));
    end
    else begin
      peer_port = rport; toe_port = lport;
      peer_seq = 32'h4000_0000 + rport * 32'h0001_0000; peer_win = 16'hFFFF;
      net_send(make_tcp(PEER_IP, TOE_IP, peer_port, toe_port,
                        peer_seq, 0, F_SYN, 16'hFFFF, syn_options(1), no_bytes()));
      expect_flags(F_RST, $sformatf("RST: port %0d is closed on if %0d", lport, k), p, 100000, 0);
      if (err_count) return;
      tb_check(f_src_ip(p) == IF_IP[k], $sformatf("if %0d: RST src ip %h", k, f_src_ip(p)));
      tb_check(f_ack(p) == peer_seq + 1, $sformatf("if %0d: RST ack", k));
    end
    flush_net(500);
  endtask

  // Listening is per interface: a port is opened and closed on each
  // interface on its own.
  task automatic test_multi_if_listen();
    bit ok;
    bit [15:0] rport;
    bit open80 [NUM_IF];

    tb_if_strict = 0;
    rport = 16'd43000;
    foreach (open80[k]) open80[k] = 0;

    // nothing is open
    for (int k = 0; k < NUM_IF; k++) begin
      check_listen(k, 16'd80, rport, 0); rport++;
      if (err_count) return;
    end

    // open port 80 on one interface after the other (1, 3, 0, 2); after each
    // step exactly the opened interfaces accept a connection
    begin
      int order[NUM_IF] = '{1, 3, 0, 2};
      for (int j = 0; j < NUM_IF; j++) begin
        app_listen(16'd80, ok, order[j]);
        tb_check(ok, $sformatf("listen(80) on if %0d", order[j]));
        open80[order[j]] = 1;
        for (int k = 0; k < NUM_IF; k++) begin
          check_listen(k, 16'd80, rport, open80[k]); rport++;
          if (err_count) return;
        end
      end
    end

    // another port on interface 2 only
    app_listen(16'd8080, ok, 2);
    tb_check(ok, "listen(8080) on if 2");
    for (int k = 0; k < NUM_IF; k++) begin
      check_listen(k, 16'd8080, rport, k == 2); rport++;
      if (err_count) return;
    end

    // stop listening on the interfaces 0 and 3: 1 and 2 stay open
    app_listen(16'h8000 | 16'd80, ok, 0);
    tb_check(ok, "stop-listening(80) on if 0");
    app_listen(16'h8000 | 16'd80, ok, 3);
    tb_check(ok, "stop-listening(80) on if 3");
    open80[0] = 0; open80[3] = 0;
    repeat (100) @(posedge ap_clk);
    for (int k = 0; k < NUM_IF; k++) begin
      check_listen(k, 16'd80, rport, open80[k]); rport++;
      if (err_count) return;
    end
    // ... and port 8080 of interface 2 is not affected
    check_listen(2, 16'd8080, rport, 1); rport++;
    tb_check(cam.size() == 4 + 3 + 2 + 1 + 1 + 2 + 1, $sformatf("%0d sessions in the CAM", cam.size()));
    repeat (2000) @(posedge ap_clk);
  endtask

  //---------------------------------------------------------------------------
  // Main
  //---------------------------------------------------------------------------
  initial begin
    s_tcp_tvalid <= 0; s_tcp_tdata <= '0; s_tcp_tkeep <= '0; s_tcp_tstrb <= '0; s_tcp_tlast <= 0;
    listen_req_tvalid <= 0; rxreq_tvalid <= 0; open_req_tvalid <= 0; close_req_tvalid <= 0;
    txmeta_tvalid <= 0; txdata_tvalid <= 0; txdata_tlast <= 0;
    txdata_tdata <= '0; txdata_tkeep <= '0; txdata_tstrb <= '0;

    if (!$value$plusargs("TESTNAME=%s", testname))
      testname = "passive_open";
    if ($value$plusargs("IFID=%d", tb_ifid)) begin
      if (tb_ifid < 0 || tb_ifid >= NUM_IF) begin
        $display("TB-ERROR: IFID=%0d out of range", tb_ifid);
        $finish;
      end
    end
    TOE_IP = IF_IP[tb_ifid];

    if ($test$plusargs("DUMP")) begin
      $dumpfile("tb_toe_top.vcd");
      $dumpvars(1, tb_toe_top);
    end

    // reset; the TOE then clears its tables (NetRV patch 0004, the 32K-entry port tables last)
    ap_rst_n = 0;
    repeat (100) @(posedge ap_clk);
    ap_rst_n = 1;
    repeat (TOE_CLEAR_CYCLES) @(posedge ap_clk);

    $display("=====================================================");
    $display("  TOE RTL TB - running test: %s (interface %0d, %0d.%0d.%0d.%0d)", testname, tb_ifid,
             TOE_IP[31:24], TOE_IP[23:16], TOE_IP[15:8], TOE_IP[7:0]);
    $display("=====================================================");

    case (testname)
      "passive_open"   : test_passive_open();
      "active_open"    : test_active_open();
      "rx_out_of_order": test_rx_out_of_order();
      "fast_retransmit": test_fast_retransmit();
      "rst_handling"   : test_rst_handling();
      "zero_window"    : test_zero_window();
      "port_release"   : test_port_release();
      "opt_parser_robust": test_opt_parser_robust();
      "buffer_wrap"    : test_buffer_wrap();
      "window_update"  : test_window_update();
      "pure_fin_close" : test_pure_fin_close();
      "mss_option"     : test_mss_option();
      "tx_segmentation": test_tx_segmentation();
      "tx_seg_wr_latency": begin txwr_lat = 3000; test_tx_segmentation(); end
      "fast_recovery"  : test_fast_recovery();
      "sack_selective_rtx": test_sack_selective_rtx();
      "half_close"     : test_half_close();
      "soft_reset"     : test_soft_reset();
      "tx_space"       : test_tx_space();
      "rx_tcp_options" : test_rx_tcp_options();
      "tx_mem_rate"    : test_tx_mem_rate();
      "rx_notif_stall" : test_rx_notif_stall();
      "rx_serial_app"  : test_rx_serial_app();
      "session_insert_fail" : test_session_insert_fail();
`ifdef NO_RX_BYPASS
      "rx_ooo_overlap" : test_rx_ooo_overlap();
      "big_gap_fill"   : test_big_gap_fill();
      "multi_gap_sack" : test_multi_gap_sack();
      "seq_window_check": test_seq_window_check();
      "sack_rx_gen"    : test_sack_rx_gen();
`endif
      "rto_retransmit" : test_rto_retransmit();
      "fin_retransmit" : test_fin_retransmit();
      "adaptive_rto"   : test_adaptive_rto();
      "keepalive"      : test_keepalive();
      "ts_negotiate"   : test_ts_negotiate();
      "paws_drop"      : test_paws_drop();
      "time_wait_ack"  : test_time_wait_ack();
      "isn_quality"    : test_isn_quality();
      "zero_window_probe" : test_zero_window_probe();
      "sws_avoidance"  : test_sws_avoidance();
      "ca_growth"      : test_ca_growth();
      "sack_multi_rtx" : test_sack_multi_rtx();
      "listen_close"   : test_listen_close();
      "dupack_win_change" : test_dupack_win_change();
      "cwnd_idle_restart" : test_cwnd_idle_restart();
      "rto_single_seg" : test_rto_single_seg();
      "rt_abort"       : test_rt_abort();
      "challenge_ack"  : test_challenge_ack();
      "challenge_ack_limit" : test_challenge_ack_limit();
      "syn_backlog"    : test_syn_backlog();
      "time_wait_reuse": test_time_wait_reuse();
      "synack_giveup"  : test_synack_giveup();
      "simultaneous_open": test_simultaneous_open();
      "simopen_giveup" : test_simopen_giveup();
      "ecn"            : test_ecn();
      "dsack"          : test_dsack();
      "dsack_undo"     : test_dsack_undo();
      "tx_seq_wrap"    : test_tx_seq_wrap();
      "newreno_partial": test_newreno_partial();
      "multi_if"       : test_multi_if();
      "multi_if_ooo"   : test_multi_if_ooo();
      "multi_if_listen": test_multi_if_listen();
      default: tb_error($sformatf("unknown TESTNAME '%s'", testname));
    endcase

    repeat (100) @(posedge ap_clk);
`ifdef TB_IPSTACK
    ipstack_final_check();
`endif
    $display("=====================================================");
    if (err_count == 0) $display("  TEST %s : PASS", testname);
    else                $display("  TEST %s : FAIL (%0d errors)", testname, err_count);
    $display("=====================================================");
    $finish;
  end

  // global watchdog (keepalive needs ~18M cycles of protocol silence)
  initial begin
    #1;
    if (testname == "keepalive" || testname == "rt_abort" || testname == "synack_giveup" || testname == "simopen_giveup") #(CLK_PERIOD * 40_000_000);
    else                                                   #(CLK_PERIOD * 10_000_000);
    $display("[%0t] TB-ERROR: global watchdog expired", $time);
    $display("  TEST %s : FAIL (watchdog)", testname);
    $finish;
  end

endmodule
