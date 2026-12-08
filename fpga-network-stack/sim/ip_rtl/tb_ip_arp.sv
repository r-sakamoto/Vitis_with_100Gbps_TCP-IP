// RTL test of the IP layer cores around ARP (512 bit data path, or 64 bit with define TB_W=64):
//   ip_handler -> arp_server_subnet <-> mac_ip_encode
// wired as in network_krnl. Tests (plusarg TESTNAME, default all):
//   ip_packets    : IP packets of each length in both directions, dropped and short frames
//   learn_request : the sender of an ARP request to us is learned
//   miss_wait     : a packet whose address is not known waits for the ARP reply
//   miss_backlog  : packets behind a waiting one stall the input and leave after the reply
//   miss_timeout  : no reply: dropped after the wait, later ones at once
//   gateway       : address outside the subnet is resolved through the gateway
//   reset_sweep   : reset in the middle of a frame, at each of a range of cycles
// With define TB_STACK (64 bit only) icmp_server, ipv4 and udp are connected as well, as in
// network_krnl (the packets for mac_ip_encode are merged from ICMP, UDP and the test bench):
//   ping          : echo requests of each length are answered
//   udp_rx, udp_tx: datagrams of each length in both directions
//   mixed         : ping, UDP and packets of the test bench at the same time
`timescale 1ns/1ps
module tb_ip_arp;
`ifndef TB_W
  `define TB_W 512
`endif
  localparam int W = `TB_W;       // data path width
  localparam int BPW = W / 8;     // bytes in a word
  localparam CLK_PERIOD = (W == 512) ? 3.2 : 6.4;
  // reset test: the rest of the interrupted frames is sent from this word on, number of reset positions
  localparam int REST_WORD = (W == 512) ? 9 : 72;
  localparam int RESET_POSITIONS = (W == 512) ? 60 : 200;
  typedef byte unsigned bytes_t[$];

  reg ap_clk = 0, ap_rst_n = 0;
  always #(CLK_PERIOD/2) ap_clk = ~ap_clk;

  // addresses: byte 0 is the first byte on the wire
  // The core with several local interfaces (define MULTI_IF) has interface i at 10.0.0.(2+i)
  // with MAC 02:00:00:00:00:(02+i); the tests use interface TB_IFID (default 0).
`ifndef TB_IFID
  `define TB_IFID 0
`endif
  localparam int IFID = `TB_IFID;
  function automatic bit [47:0] if_mac(input int i); return 48'h02_00_00_00_00_02 + i; endfunction
  function automatic bit [31:0] if_ip(input int i);  return {8'd10, 8'd0, 8'd0, 8'd2} + i; endfunction
  localparam bit [47:0] MY_MAC  = 48'h02_00_00_00_00_02 + IFID;
  localparam bit [31:0] MY_IP   = {8'd10, 8'd0, 8'd0, 8'd2} + IFID;
  localparam bit [31:0] GW_IP   = {8'd10, 8'd0, 8'd0, 8'd254};
  localparam bit [31:0] MASK    = 32'hFFFF_FF00;
  function automatic bit [31:0] le32(input bit [31:0] v); return {v[7:0], v[15:8], v[23:16], v[31:24]}; endfunction
  function automatic bit [47:0] le48(input bit [47:0] v);
    return {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]};
  endfunction

  // streams
  reg  [W-1:0] raw_tdata = 0; reg [BPW-1:0] raw_tkeep = 0; reg raw_tlast = 0; reg raw_tvalid = 0; wire raw_tready;
  reg  [W-1:0] tx_tdata = 0;  reg [BPW-1:0] tx_tkeep = 0;  reg tx_tlast = 0;  reg tx_tvalid = 0;  wire tx_tready;
  wire [W-1:0] arp_rx_tdata; wire [BPW-1:0] arp_rx_tkeep; wire arp_rx_tlast, arp_rx_tvalid, arp_rx_tready;
  wire [W-1:0] arp_tx_tdata; wire [BPW-1:0] arp_tx_tkeep; wire arp_tx_tlast, arp_tx_tvalid;
  wire [W-1:0] ip_tx_tdata;  wire [BPW-1:0] ip_tx_tkeep;  wire ip_tx_tlast, ip_tx_tvalid;
  wire [W-1:0] tcp_tdata;    wire [BPW-1:0] tcp_tkeep;    wire tcp_tlast, tcp_tvalid;
`ifdef MULTI_IF
  localparam LUPW = 40;   // {interface, address}
  wire [127:0] my_ips  = {le32(if_ip(3)), le32(if_ip(2)), le32(if_ip(1)), le32(if_ip(0))};
  wire [191:0] my_macs = {le48(if_mac(3)), le48(if_mac(2)), le48(if_mac(1)), le48(if_mac(0))};
`else
  localparam LUPW = 32;
  wire [31:0] my_ips  = le32(MY_IP);
  wire [47:0] my_macs = le48(MY_MAC);
`endif
  wire [LUPW-1:0] lup_req_tdata; wire lup_req_tvalid, lup_req_tready;
  // input of mac_ip_encode
  wire [W-1:0] mie_tdata; wire [BPW-1:0] mie_tkeep; wire mie_tlast, mie_tvalid, mie_tready;
  wire [W-1:0] icmp_rx_tdata; wire [BPW-1:0] icmp_rx_tkeep; wire icmp_rx_tlast, icmp_rx_tvalid, icmp_rx_tready;
  wire [W-1:0] udp_rx_tdata;  wire [BPW-1:0] udp_rx_tkeep;  wire udp_rx_tlast, udp_rx_tvalid, udp_rx_tready;
  wire [55:0] lup_rsp_tdata; wire lup_rsp_tvalid, lup_rsp_tready;

  ip_handler_top ip_handler_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_raw_TDATA(raw_tdata), .s_axis_raw_TKEEP(raw_tkeep), .s_axis_raw_TSTRB(raw_tkeep), .s_axis_raw_TLAST(raw_tlast),
    .s_axis_raw_TVALID(raw_tvalid), .s_axis_raw_TREADY(raw_tready),
    .m_axis_arp_TDATA(arp_rx_tdata), .m_axis_arp_TKEEP(arp_rx_tkeep), .m_axis_arp_TSTRB(), .m_axis_arp_TLAST(arp_rx_tlast),
    .m_axis_arp_TVALID(arp_rx_tvalid), .m_axis_arp_TREADY(arp_rx_tready),
    .m_axis_tcp_TDATA(tcp_tdata), .m_axis_tcp_TKEEP(tcp_tkeep), .m_axis_tcp_TSTRB(), .m_axis_tcp_TLAST(tcp_tlast),
    .m_axis_tcp_TVALID(tcp_tvalid), .m_axis_tcp_TREADY(1'b1),
    .m_axis_icmp_TDATA(icmp_rx_tdata), .m_axis_icmp_TKEEP(icmp_rx_tkeep), .m_axis_icmp_TSTRB(), .m_axis_icmp_TLAST(icmp_rx_tlast),
    .m_axis_icmp_TVALID(icmp_rx_tvalid), .m_axis_icmp_TREADY(icmp_rx_tready),
    .m_axis_icmpv6_TDATA(), .m_axis_icmpv6_TKEEP(), .m_axis_icmpv6_TSTRB(), .m_axis_icmpv6_TLAST(), .m_axis_icmpv6_TVALID(), .m_axis_icmpv6_TREADY(1'b1),
    .m_axis_ipv6udp_TDATA(), .m_axis_ipv6udp_TKEEP(), .m_axis_ipv6udp_TSTRB(), .m_axis_ipv6udp_TLAST(), .m_axis_ipv6udp_TVALID(), .m_axis_ipv6udp_TREADY(1'b1),
    .m_axis_udp_TDATA(udp_rx_tdata), .m_axis_udp_TKEEP(udp_rx_tkeep), .m_axis_udp_TSTRB(), .m_axis_udp_TLAST(udp_rx_tlast),
    .m_axis_udp_TVALID(udp_rx_tvalid), .m_axis_udp_TREADY(udp_rx_tready),
    .m_axis_roce_TDATA(), .m_axis_roce_TKEEP(), .m_axis_roce_TSTRB(), .m_axis_roce_TLAST(), .m_axis_roce_TVALID(), .m_axis_roce_TREADY(1'b1),
    .myIpAddress(my_ips)
  );

  arp_server_subnet_top arp_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_TDATA(arp_rx_tdata), .s_axis_TKEEP(arp_rx_tkeep), .s_axis_TSTRB(arp_rx_tkeep), .s_axis_TLAST(arp_rx_tlast),
    .s_axis_TVALID(arp_rx_tvalid), .s_axis_TREADY(arp_rx_tready),
    .m_axis_TDATA(arp_tx_tdata), .m_axis_TKEEP(arp_tx_tkeep), .m_axis_TSTRB(), .m_axis_TLAST(arp_tx_tlast),
    .m_axis_TVALID(arp_tx_tvalid), .m_axis_TREADY(1'b1),
    .s_axis_arp_lookup_request_TDATA(lup_req_tdata), .s_axis_arp_lookup_request_TVALID(lup_req_tvalid), .s_axis_arp_lookup_request_TREADY(lup_req_tready),
    .m_axis_arp_lookup_reply_TDATA(lup_rsp_tdata), .m_axis_arp_lookup_reply_TVALID(lup_rsp_tvalid), .m_axis_arp_lookup_reply_TREADY(lup_rsp_tready),
    .s_axis_host_arp_lookup_request_TDATA(32'd0), .s_axis_host_arp_lookup_request_TVALID(1'b0), .s_axis_host_arp_lookup_request_TREADY(),
    .m_axis_host_arp_lookup_reply_TDATA(), .m_axis_host_arp_lookup_reply_TVALID(), .m_axis_host_arp_lookup_reply_TREADY(1'b1),
    .myMacAddress(my_macs), .myIpAddress(my_ips),
    .regRequestCount(), .regRequestCount_ap_vld(), .regReplyCount(), .regReplyCount_ap_vld()
  );

  mac_ip_encode_top mie_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_ip_TDATA(mie_tdata), .s_axis_ip_TKEEP(mie_tkeep), .s_axis_ip_TSTRB(mie_tkeep), .s_axis_ip_TLAST(mie_tlast),
    .s_axis_ip_TVALID(mie_tvalid), .s_axis_ip_TREADY(mie_tready),
    .m_axis_ip_TDATA(ip_tx_tdata), .m_axis_ip_TKEEP(ip_tx_tkeep), .m_axis_ip_TSTRB(), .m_axis_ip_TLAST(ip_tx_tlast),
    .m_axis_ip_TVALID(ip_tx_tvalid), .m_axis_ip_TREADY(1'b1),
    .m_axis_arp_lookup_request_TDATA(lup_req_tdata), .m_axis_arp_lookup_request_TVALID(lup_req_tvalid), .m_axis_arp_lookup_request_TREADY(lup_req_tready),
    .s_axis_arp_lookup_reply_TDATA(lup_rsp_tdata), .s_axis_arp_lookup_reply_TVALID(lup_rsp_tvalid), .s_axis_arp_lookup_reply_TREADY(lup_rsp_tready),
`ifdef MULTI_IF
    .myIpAddress(my_ips),
`endif
    .myMacAddress(my_macs), .regSubNetMask(le32(MASK)), .regDefaultGateway(le32(GW_IP))
  );

  //---------------------------------------------------------------------------
  // UDP application side
  localparam bit [15:0] UDP_PORT = 16'd5001;
  reg  [W-1:0] uapp_tdata = 0; reg [BPW-1:0] uapp_tkeep = 0; reg uapp_tlast = 0; reg uapp_tvalid = 0; wire uapp_tready;
  reg  [175:0] uapp_meta = 0; reg uapp_meta_valid = 0; wire uapp_meta_ready;
  wire [W-1:0] urx_tdata; wire [BPW-1:0] urx_tkeep; wire urx_tlast, urx_tvalid;
  wire [175:0] urx_meta; wire urx_meta_valid;
`ifdef TB_STACK
  wire [W-1:0] icmp_tx_tdata; wire [BPW-1:0] icmp_tx_tkeep; wire icmp_tx_tlast, icmp_tx_tvalid, icmp_tx_tready;
  wire [W-1:0] udp_tx_tdata;  wire [BPW-1:0] udp_tx_tkeep;  wire udp_tx_tlast, udp_tx_tvalid, udp_tx_tready;
  wire [W-1:0] i2u_tdata; wire [BPW-1:0] i2u_tkeep; wire i2u_tlast, i2u_tvalid, i2u_tready;
  wire [W-1:0] u2i_tdata; wire [BPW-1:0] u2i_tkeep; wire u2i_tlast, u2i_tvalid, u2i_tready;
  wire [47:0] i2u_meta; wire i2u_meta_valid, i2u_meta_ready;
  wire [47:0] u2i_meta; wire u2i_meta_valid, u2i_meta_ready;

  icmp_server_top icmp_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_TDATA(icmp_rx_tdata), .s_axis_TKEEP(icmp_rx_tkeep), .s_axis_TSTRB(icmp_rx_tkeep), .s_axis_TLAST(icmp_rx_tlast),
    .s_axis_TVALID(icmp_rx_tvalid), .s_axis_TREADY(icmp_rx_tready),
    .udpIn_TDATA(64'd0), .udpIn_TKEEP(8'd0), .udpIn_TSTRB(8'd0), .udpIn_TLAST(1'b0), .udpIn_TVALID(1'b0), .udpIn_TREADY(),
    .ttlIn_TDATA(64'd0), .ttlIn_TKEEP(8'd0), .ttlIn_TSTRB(8'd0), .ttlIn_TLAST(1'b0), .ttlIn_TVALID(1'b0), .ttlIn_TREADY(),
    .m_axis_TDATA(icmp_tx_tdata), .m_axis_TKEEP(icmp_tx_tkeep), .m_axis_TSTRB(), .m_axis_TLAST(icmp_tx_tlast),
    .m_axis_TVALID(icmp_tx_tvalid), .m_axis_TREADY(icmp_tx_tready)
  );

  // UDP and ICMP use the address of interface 0
  ipv4_top ipv4_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .local_ipv4_address(le32(if_ip(0))), .protocol(8'h11),
    .s_axis_rx_data_TDATA(udp_rx_tdata), .s_axis_rx_data_TKEEP(udp_rx_tkeep), .s_axis_rx_data_TSTRB(udp_rx_tkeep), .s_axis_rx_data_TLAST(udp_rx_tlast),
    .s_axis_rx_data_TVALID(udp_rx_tvalid), .s_axis_rx_data_TREADY(udp_rx_tready),
    .m_axis_rx_meta_TDATA(i2u_meta), .m_axis_rx_meta_TVALID(i2u_meta_valid), .m_axis_rx_meta_TREADY(i2u_meta_ready),
    .m_axis_rx_data_TDATA(i2u_tdata), .m_axis_rx_data_TKEEP(i2u_tkeep), .m_axis_rx_data_TSTRB(), .m_axis_rx_data_TLAST(i2u_tlast),
    .m_axis_rx_data_TVALID(i2u_tvalid), .m_axis_rx_data_TREADY(i2u_tready),
    .s_axis_tx_meta_TDATA(u2i_meta), .s_axis_tx_meta_TVALID(u2i_meta_valid), .s_axis_tx_meta_TREADY(u2i_meta_ready),
    .s_axis_tx_data_TDATA(u2i_tdata), .s_axis_tx_data_TKEEP(u2i_tkeep), .s_axis_tx_data_TSTRB(u2i_tkeep), .s_axis_tx_data_TLAST(u2i_tlast),
    .s_axis_tx_data_TVALID(u2i_tvalid), .s_axis_tx_data_TREADY(u2i_tready),
    .m_axis_tx_data_TDATA(udp_tx_tdata), .m_axis_tx_data_TKEEP(udp_tx_tkeep), .m_axis_tx_data_TSTRB(), .m_axis_tx_data_TLAST(udp_tx_tlast),
    .m_axis_tx_data_TVALID(udp_tx_tvalid), .m_axis_tx_data_TREADY(udp_tx_tready)
  );

  udp_top udp_inst (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .reg_ip_address({4{le32(if_ip(0))}}), .reg_listen_port(UDP_PORT),
    .s_axis_rx_meta_TDATA(i2u_meta), .s_axis_rx_meta_TVALID(i2u_meta_valid), .s_axis_rx_meta_TREADY(i2u_meta_ready),
    .s_axis_rx_data_TDATA(i2u_tdata), .s_axis_rx_data_TKEEP(i2u_tkeep), .s_axis_rx_data_TSTRB(i2u_tkeep), .s_axis_rx_data_TLAST(i2u_tlast),
    .s_axis_rx_data_TVALID(i2u_tvalid), .s_axis_rx_data_TREADY(i2u_tready),
    .m_axis_rx_meta_TDATA(urx_meta), .m_axis_rx_meta_TVALID(urx_meta_valid), .m_axis_rx_meta_TREADY(1'b1),
    .m_axis_rx_data_TDATA(urx_tdata), .m_axis_rx_data_TKEEP(urx_tkeep), .m_axis_rx_data_TSTRB(), .m_axis_rx_data_TLAST(urx_tlast),
    .m_axis_rx_data_TVALID(urx_tvalid), .m_axis_rx_data_TREADY(1'b1),
    .s_axis_tx_meta_TDATA(uapp_meta), .s_axis_tx_meta_TVALID(uapp_meta_valid), .s_axis_tx_meta_TREADY(uapp_meta_ready),
    .s_axis_tx_data_TDATA(uapp_tdata), .s_axis_tx_data_TKEEP(uapp_tkeep), .s_axis_tx_data_TSTRB(uapp_tkeep), .s_axis_tx_data_TLAST(uapp_tlast),
    .s_axis_tx_data_TVALID(uapp_tvalid), .s_axis_tx_data_TREADY(uapp_tready),
    .m_axis_tx_meta_TDATA(u2i_meta), .m_axis_tx_meta_TVALID(u2i_meta_valid), .m_axis_tx_meta_TREADY(u2i_meta_ready),
    .m_axis_tx_data_TDATA(u2i_tdata), .m_axis_tx_data_TKEEP(u2i_tkeep), .m_axis_tx_data_TSTRB(), .m_axis_tx_data_TLAST(u2i_tlast),
    .m_axis_tx_data_TVALID(u2i_tvalid), .m_axis_tx_data_TREADY(u2i_tready)
  );

  // merge of the packets for mac_ip_encode (network_krnl: axis_interconnect): one packet at a time
  reg [1:0] mux_sel = 0; reg mux_busy = 0;
  wire [2:0] mux_valid = {tx_tvalid, udp_tx_tvalid, icmp_tx_tvalid};
  wire [2:0] mux_last  = {tx_tlast, udp_tx_tlast, icmp_tx_tlast};
  assign mie_tvalid = mux_busy && mux_valid[mux_sel];
  assign mie_tdata  = (mux_sel == 0) ? icmp_tx_tdata : (mux_sel == 1) ? udp_tx_tdata : tx_tdata;
  assign mie_tkeep  = (mux_sel == 0) ? icmp_tx_tkeep : (mux_sel == 1) ? udp_tx_tkeep : tx_tkeep;
  assign mie_tlast  = mux_last[mux_sel];
  assign icmp_tx_tready = mux_busy && mux_sel == 0 && mie_tready;
  assign udp_tx_tready  = mux_busy && mux_sel == 1 && mie_tready;
  assign tx_tready      = mux_busy && mux_sel == 2 && mie_tready;
  always @(posedge ap_clk) begin
    if (!ap_rst_n) begin mux_busy <= 0; mux_sel <= 0; end
    else if (!mux_busy) begin
      // round robin, starting behind the last one
      for (int i = 3; i >= 1; i--) if (mux_valid[(mux_sel + i) % 3]) begin mux_sel <= (mux_sel + i) % 3; mux_busy <= 1; end
    end
    else if (mie_tvalid && mie_tready && mie_tlast) mux_busy <= 0;
  end
`else
  assign icmp_rx_tready = 1'b1;
  assign udp_rx_tready = 1'b1;
  assign mie_tdata = tx_tdata; assign mie_tkeep = tx_tkeep; assign mie_tlast = tx_tlast; assign mie_tvalid = tx_tvalid;
  assign tx_tready = mie_tready;
  assign uapp_tready = 1'b0; assign uapp_meta_ready = 1'b0;
  assign urx_tvalid = 1'b0; assign urx_meta_valid = 1'b0; assign urx_tdata = 0; assign urx_tkeep = 0; assign urx_tlast = 0; assign urx_meta = 0;
`endif

  //---------------------------------------------------------------------------
  // bookkeeping
  int err_count = 0;
  longint cycle = 0;
  always @(posedge ap_clk) cycle <= cycle + 1;
  function automatic void tb_info(string s); $display("[%0d] TB-INFO : %s", cycle, s); endfunction
  function automatic void tb_error(string s); $display("[%0d] TB-ERROR: %s", cycle, s); err_count++; endfunction
  function automatic void tb_check(bit c, string s);
    if (c) $display("[%0d] TB-CHECK-OK  : %s", cycle, s); else tb_error(s);
  endfunction

  // output monitors: one queue of frames for each output
  typedef struct { bytes_t b; longint t; } frame_t;
  frame_t arp_q[$], ip_q[$], tcp_q[$], urx_q[$];
  bytes_t arp_acc, ip_acc, tcp_acc, urx_acc;
  bit [175:0] urx_meta_q[$];
  task automatic collect(input bit [W-1:0] d, input bit [BPW-1:0] k, input bit last, ref bytes_t acc, ref frame_t q[$]);
    frame_t f;
    for (int i = 0; i < BPW; i++) if (k[i]) acc.push_back(d[i*8 +: 8]);
    if (last) begin
      f.b = acc; f.t = cycle; q.push_back(f); acc.delete();
      if (f.b.size() >= 42 && f.b[12] == 8'h08 && f.b[13] == 8'h06)
        $display("[%0d] TB-INFO : ARP %s sent, sender %0d.%0d.%0d.%0d target %0d.%0d.%0d.%0d", cycle, f.b[21] == 1 ? "request" : "reply",
                 f.b[28], f.b[29], f.b[30], f.b[31], f.b[38], f.b[39], f.b[40], f.b[41]);
    end
  endtask
  always @(posedge ap_clk) begin
    if (!ap_rst_n) begin arp_acc.delete(); ip_acc.delete(); tcp_acc.delete(); urx_acc.delete(); end
    else begin
      if (arp_tx_tvalid) collect(arp_tx_tdata, arp_tx_tkeep, arp_tx_tlast, arp_acc, arp_q);
      if (ip_tx_tvalid)  collect(ip_tx_tdata, ip_tx_tkeep, ip_tx_tlast, ip_acc, ip_q);
      if (tcp_tvalid)    collect(tcp_tdata, tcp_tkeep, tcp_tlast, tcp_acc, tcp_q);
      if (urx_tvalid)    collect(urx_tdata, urx_tkeep, urx_tlast, urx_acc, urx_q);
      if (urx_meta_valid) urx_meta_q.push_back(urx_meta);
    end
  end

  //---------------------------------------------------------------------------
  // frame builders
  function automatic void push_be(ref bytes_t b, input bit [47:0] v, input int n);
    for (int i = n - 1; i >= 0; i--) b.push_back(v[i*8 +: 8]);
  endfunction
  function automatic bit [47:0] peer_mac(input bit [7:0] host); return {40'h02_00_00_00_01, host}; endfunction
  function automatic bit [31:0] peer_ip(input bit [7:0] host); return {8'd10, 8'd0, 8'd0, host}; endfunction

  function automatic bytes_t make_arp(input bit is_reply, input bit [47:0] smac, input bit [31:0] sip, input bit [31:0] tip);
    bytes_t b;
    push_be(b, is_reply ? MY_MAC : 48'hFFFF_FFFF_FFFF, 6); push_be(b, smac, 6); push_be(b, 16'h0806, 2);
    push_be(b, 16'h0001, 2); push_be(b, 16'h0800, 2); b.push_back(6); b.push_back(4);
    push_be(b, is_reply ? 16'h0002 : 16'h0001, 2);
    push_be(b, smac, 6); push_be(b, sip, 4);
    push_be(b, is_reply ? MY_MAC : 48'h0, 6); push_be(b, tip, 4);
    while (b.size() < 60) b.push_back(0);
    return b;
  endfunction

  // IPv4 packet with a TCP protocol number and a payload of len bytes of value seed, seed+1, ...
  // ihl: header length in 32 bit words, more than 5 adds options (NOP)
  function automatic bytes_t make_ip(input bit [31:0] sip, input bit [31:0] dip, input int len, input bit [7:0] seed, input bit with_csum,
                                     input int ihl = 5);
    bytes_t b; bit [31:0] sum = 0; bit [15:0] cs;
    b.push_back(8'h40 + ihl); b.push_back(0); push_be(b, 16'(ihl*4 + len), 2);
    push_be(b, 16'h1234, 2); push_be(b, 16'h4000, 2); b.push_back(64); b.push_back(6); push_be(b, 16'h0, 2);
    push_be(b, sip, 4); push_be(b, dip, 4);
    for (int i = 20; i < ihl*4; i++) b.push_back(8'h01);
    if (with_csum) begin
      for (int i = 0; i < ihl*4; i += 2) sum += {b[i], b[i+1]};
      sum = (sum & 16'hFFFF) + (sum >> 16); sum = (sum & 16'hFFFF) + (sum >> 16);
      cs = ~sum[15:0]; b[10] = cs[15:8]; b[11] = cs[7:0];
    end
    for (int i = 0; i < len; i++) b.push_back(seed + i);
    return b;
  endfunction
  // pad: fill up to the minimum frame size as the sender does
  function automatic bytes_t eth_wrap(input bit [47:0] dmac, input bit [47:0] smac, input bytes_t ip, input bit pad = 0);
    bytes_t b;
    push_be(b, dmac, 6); push_be(b, smac, 6); push_be(b, 16'h0800, 2);
    foreach (ip[i]) b.push_back(ip[i]);
    if (pad) while (b.size() < 60) b.push_back(0);
    return b;
  endfunction
  // the sum of the IP header of a frame with its checksum is ffff
  function automatic bit ip_csum_ok(input bytes_t f);
    bit [31:0] sum = 0; int n;
    if (f.size() < 34) return 0;
    n = f[14][3:0] * 4;
    if (f.size() < 14 + n) return 0;
    for (int i = 0; i < n; i += 2) sum += {f[14 + i], f[15 + i]};
    sum = (sum & 16'hFFFF) + (sum >> 16); sum = (sum & 16'hFFFF) + (sum >> 16);
    return sum[15:0] == 16'hFFFF;
  endfunction

  // drivers. first..last word index of the frame to send (for the split frames of the reset test);
  // a reset aborts the frame
  // is_tx: 0 = frame from the network, 1 = IP packet for mac_ip_encode, 2 = payload of the UDP application
  task automatic drive(input int is_tx, input bytes_t b, input int first = 0, input int lastw = -1);
    int nw = (b.size() + BPW - 1) / BPW;
    bit [W-1:0] d; bit [BPW-1:0] k;
    if (lastw < 0) lastw = nw - 1;
    for (int w = first; w <= lastw; w++) begin
      d = 0; k = 0;
      for (int i = 0; i < BPW; i++) if (w*BPW + i < b.size()) begin d[i*8 +: 8] = b[w*BPW + i]; k[i] = 1; end
      if (is_tx == 2)      begin uapp_tdata <= d; uapp_tkeep <= k; uapp_tlast <= (w == nw - 1); uapp_tvalid <= 1; end
      else if (is_tx == 1) begin tx_tdata <= d; tx_tkeep <= k; tx_tlast <= (w == nw - 1); tx_tvalid <= 1; end
      else                 begin raw_tdata <= d; raw_tkeep <= k; raw_tlast <= (w == nw - 1); raw_tvalid <= 1; end
      do begin
        @(posedge ap_clk);
        if (!ap_rst_n) break;
      end while (!(is_tx == 2 ? uapp_tready : is_tx == 1 ? tx_tready : raw_tready));
      if (!ap_rst_n) break;
    end
    if (is_tx == 2) uapp_tvalid <= 0; else if (is_tx == 1) tx_tvalid <= 0; else raw_tvalid <= 0;
  endtask
  // datagram of the UDP application: meta data, then the payload
  task automatic udp_send(input bit [31:0] dip, input bit [15:0] dport, input bit [15:0] sport, input bytes_t payload);
    // the address of a datagram to send is in the upper 32 bit of the field, of a received one in the lower 32 bit
    uapp_meta <= {16'(payload.size()), sport, dport, le32(dip), 96'd0};
    uapp_meta_valid <= 1;
    do begin
      @(posedge ap_clk);
      if (!ap_rst_n) break;
    end while (!uapp_meta_ready);
    uapp_meta_valid <= 0;
    if (ap_rst_n) drive(2, payload);
  endtask
  task automatic rx(input bytes_t b); drive(0, b); endtask
  task automatic tx(input bytes_t b); drive(1, b); endtask

  task automatic do_reset(input int cycles = 20);
    ap_rst_n = 0;
    repeat (cycles) @(posedge ap_clk);
    ap_rst_n = 1;
    repeat (700) @(posedge ap_clk);   // the ARP table is cleared after a reset (512 cycles)
    arp_q.delete(); ip_q.delete(); tcp_q.delete(); urx_q.delete(); urx_meta_q.delete();
  endtask

  task automatic wait_frame(ref frame_t q[$], input int timeout, output bit ok, output frame_t f);
    ok = 0;
    for (int i = 0; i < timeout && q.size() == 0; i++) @(posedge ap_clk);
    if (q.size() != 0) begin f = q.pop_front(); ok = 1; end
  endtask

  // checks on output frames
  function automatic bit [47:0] get_be(input bytes_t b, input int off, input int n);
    bit [47:0] v = 0;
    for (int i = 0; i < n; i++) v = (v << 8) | b[off + i];
    return v;
  endfunction
  task automatic expect_arp(input bit is_reply, input bit [47:0] dmac, input bit [31:0] tip, input int timeout, input string what);
    bit ok; frame_t f;
    wait_frame(arp_q, timeout, ok, f);
    if (!ok) begin tb_error({what, ": no ARP frame"}); return; end
    tb_check(f.b.size() >= 42 && get_be(f.b, 12, 2) == 16'h0806 && get_be(f.b, 20, 2) == (is_reply ? 2 : 1) &&
             get_be(f.b, 0, 6) == dmac && get_be(f.b, 6, 6) == MY_MAC && get_be(f.b, 22, 6) == MY_MAC &&
             get_be(f.b, 28, 4) == MY_IP && get_be(f.b, 38, 4) == tip,
             $sformatf("%s: ARP %s to %012h for %08h", what, is_reply ? "reply" : "request", dmac, tip));
  endtask
  // the IP packet p, sent with tx(), comes out with this destination MAC
  task automatic expect_ip(input bytes_t p, input bit [47:0] dmac, input int timeout, input string what, output longint t);
    bit ok; frame_t f; bit same = 1;
    t = 0;
    wait_frame(ip_q, timeout, ok, f);
    if (!ok) begin tb_error({what, ": no IP frame"}); return; end
    t = f.t;
    if (f.b.size() != p.size() + 14) same = 0;
    else for (int i = 0; i < p.size(); i++) if (i != 10 && i != 11 && f.b[14 + i] != p[i]) same = 0;
    tb_check(get_be(f.b, 0, 6) == dmac && get_be(f.b, 6, 6) == MY_MAC && get_be(f.b, 12, 2) == 16'h0800 && same && ip_csum_ok(f.b),
             $sformatf("%s: IP frame to %012h, %0d bytes, content %s, checksum %s", what, get_be(f.b, 0, 6), f.b.size(),
                       same ? "ok" : "WRONG", ip_csum_ok(f.b) ? "ok" : "WRONG"));
  endtask
  task automatic expect_tcp(input bytes_t p, input int timeout, input string what);
    bit ok; frame_t f; bit same = 1;
    wait_frame(tcp_q, timeout, ok, f);
    if (!ok) begin tb_error({what, ": no frame at the TCP output"}); return; end
    if (f.b.size() != p.size()) same = 0;
    else foreach (p[i]) if (f.b[i] != p[i]) same = 0;
    tb_check(same, $sformatf("%s: IP packet at the TCP output, %0d bytes", what, f.b.size()));
  endtask
  task automatic expect_none(ref frame_t q[$], input int cycles, input string what);
    for (int i = 0; i < cycles && q.size() == 0; i++) @(posedge ap_clk);
    tb_check(q.size() == 0, what);
    q.delete();
  endtask

  localparam bit [7:0] A = 1, B = 7, C = 9;
  longint t0, t1;
`ifdef TB_STACK
  //---------------------------------------------------------------------------
  // ICMP and UDP
  function automatic bit [15:0] csum16(input bytes_t b, input int from, input int n);
    bit [31:0] sum = 0;
    for (int i = 0; i < n; i += 2) sum += {b[from + i], (i + 1 < n) ? b[from + i + 1] : 8'h00};
    sum = (sum & 16'hFFFF) + (sum >> 16); sum = (sum & 16'hFFFF) + (sum >> 16);
    return ~sum[15:0];
  endfunction
  // IP packet with the given protocol and payload
  function automatic bytes_t make_ip_proto(input bit [31:0] sip, input bit [31:0] dip, input bit [7:0] proto, input bytes_t pl);
    bytes_t b; bit [15:0] cs;
    b = make_ip(sip, dip, 0, 0, 0);
    b[2] = 8'((20 + pl.size()) >> 8); b[3] = 8'(20 + pl.size()); b[9] = proto;
    cs = csum16(b, 0, 20); b[10] = cs[15:8]; b[11] = cs[7:0];
    foreach (pl[i]) b.push_back(pl[i]);
    return b;
  endfunction
  function automatic bytes_t make_echo(input bit [7:0] typ, input bit [15:0] id, input bit [15:0] seq, input int len, input bit [7:0] seed);
    bytes_t b; bit [15:0] cs;
    b.push_back(typ); b.push_back(0); b.push_back(0); b.push_back(0);
    push_be(b, id, 2); push_be(b, seq, 2);
    for (int i = 0; i < len; i++) b.push_back(seed + i);
    cs = csum16(b, 0, b.size()); b[2] = cs[15:8]; b[3] = cs[7:0];
    return b;
  endfunction
  function automatic bytes_t make_udp(input bit [15:0] sport, input bit [15:0] dport, input int len, input bit [7:0] seed);
    bytes_t b;
    push_be(b, sport, 2); push_be(b, dport, 2); push_be(b, 16'(8 + len), 2); push_be(b, 16'h0, 2);
    for (int i = 0; i < len; i++) b.push_back(seed + i);
    return b;
  endfunction
  function automatic bytes_t payload_of(input int len, input bit [7:0] seed);
    bytes_t b;
    for (int i = 0; i < len; i++) b.push_back(seed + i);
    return b;
  endfunction

  // echo request from peer host to address dip; the reply comes from that address
  task automatic ping(input bit [7:0] host, input bit [31:0] dip, input bit [47:0] dmac, input int len, input bit [15:0] seq);
    rx(eth_wrap(dmac, peer_mac(host), make_ip_proto(peer_ip(host), dip, 8'd1, make_echo(8, 16'hBEEF, seq, len, 8'(seq))), 1));
  endtask
  task automatic expect_pong(input bit [7:0] host, input bit [31:0] sip, input bit [47:0] smac, input int len, input bit [15:0] seq,
                             input int timeout, input string what);
    bit ok; frame_t f; bytes_t e; bit same = 1;
    wait_frame(ip_q, timeout, ok, f);
    if (!ok) begin tb_error({what, ": no echo reply"}); return; end
    e = make_echo(0, 16'hBEEF, seq, len, 8'(seq));
    if (f.b.size() != 14 + 20 + e.size()) same = 0;
    else foreach (e[i]) if (f.b[34 + i] != e[i]) same = 0;
    tb_check(same && get_be(f.b, 0, 6) == peer_mac(host) && get_be(f.b, 6, 6) == smac && get_be(f.b, 12, 2) == 16'h0800 &&
             f.b[14] == 8'h45 && get_be(f.b, 16, 2) == 20 + e.size() && f.b[23] == 1 &&
             get_be(f.b, 26, 4) == sip && get_be(f.b, 30, 4) == peer_ip(host) && ip_csum_ok(f.b),
             $sformatf("%s: echo reply, %0d bytes, content and ICMP checksum %s, IP checksum %s", what, f.b.size(),
                       same ? "ok" : "WRONG", ip_csum_ok(f.b) ? "ok" : "WRONG"));
  endtask

  task automatic test_ping();
    rx(make_arp(0, peer_mac(A), peer_ip(A), MY_IP));
    expect_arp(1, peer_mac(A), peer_ip(A), 300, "request from A");
    for (int len = 0; len <= 1472; len += (len < 72 ? 1 : (len < 1400 ? 83 : 9))) begin
      ping(A, MY_IP, MY_MAC, len, 16'(len));
      expect_pong(A, MY_IP, MY_MAC, len, 16'(len), 1000, $sformatf("ping with %0d bytes", len));
    end
    // back to back
    for (int i = 0; i < 6; i++) ping(A, MY_IP, MY_MAC, 20 + 11*i, 16'h100 + i);
    for (int i = 0; i < 6; i++) expect_pong(A, MY_IP, MY_MAC, 20 + 11*i, 16'h100 + i, 1000, $sformatf("ping %0d of 6 back to back", i));
    // not answered: wrong ICMP checksum, echo reply
    begin
      bytes_t f;
      f = eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd1, make_echo(8, 16'hBEEF, 16'h200, 40, 8'h11)));
      f[34 + 12] ^= 8'h04;
      rx(f);
      rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd1, make_echo(0, 16'hBEEF, 16'h201, 40, 8'h22))));
    end
    ping(A, MY_IP, MY_MAC, 40, 16'h202);
    expect_pong(A, MY_IP, MY_MAC, 40, 16'h202, 1000, "ping behind two packets that are not answered");
    expect_none(ip_q, 300, "wrong ICMP checksum and echo reply not answered");
    // from a host that is not known: the reply waits for the ARP reply
    ping(B, MY_IP, MY_MAC, 56, 16'h300);
    expect_arp(0, 48'hFFFF_FFFF_FFFF, peer_ip(B), 300, "ping from unknown B");
    rx(make_arp(1, peer_mac(B), peer_ip(B), MY_IP));
    expect_pong(B, MY_IP, MY_MAC, 56, 16'h300, 1000, "ping from B after its ARP reply");
  endtask

  task automatic expect_udp_rx(input bit [7:0] host, input bit [15:0] sport, input bytes_t pl, input int timeout, input string what);
    bit ok; frame_t f; bit same = 1; bit [175:0] m;
    wait_frame(urx_q, timeout, ok, f);
    if (!ok || urx_meta_q.size() == 0) begin tb_error({what, ": no datagram at the UDP application"}); return; end
    m = urx_meta_q.pop_front();
    if (f.b.size() != pl.size()) same = 0;
    else foreach (pl[i]) if (f.b[i] != pl[i]) same = 0;
    tb_check(same && m[31:0] == le32(peer_ip(host)) && m[143:128] == sport && m[159:144] == UDP_PORT && m[175:160] == pl.size() + 8,
             $sformatf("%s: datagram of %0d bytes, payload %s, meta from %08h port %0d to port %0d length %0d", what, f.b.size(),
                       same ? "ok" : "WRONG", m[31:0], m[143:128], m[159:144], m[175:160]));
  endtask
  task automatic test_udp_rx();
    bytes_t u;
    for (int len = 1; len <= 1472; len += (len < 72 ? 1 : (len < 1400 ? 83 : 9))) begin
      u = make_udp(16'd4000 + len, UDP_PORT, len, 8'(len * 3));
      rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, u), 1));
      expect_udp_rx(A, 16'd4000 + len, payload_of(len, 8'(len * 3)), 1000, $sformatf("rx of %0d bytes", len));
    end
    // another port: dropped
    rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, make_udp(16'd4000, UDP_PORT + 1, 100, 8'h10))));
    u = make_udp(16'd4001, UDP_PORT, 100, 8'h20);
    rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, u)));
    expect_udp_rx(A, 16'd4001, payload_of(100, 8'h20), 1000, "rx behind a datagram to another port");
    for (int i = 0; i < 6; i++)
      rx(eth_wrap(MY_MAC, peer_mac(B), make_ip_proto(peer_ip(B), MY_IP, 8'd17, make_udp(16'd4100 + i, UDP_PORT, 30 + 17*i, 8'h30 + i))));
    for (int i = 0; i < 6; i++) expect_udp_rx(B, 16'd4100 + i, payload_of(30 + 17*i, 8'h30 + i), 1000, $sformatf("rx %0d of 6 back to back", i));
    repeat (100) @(posedge ap_clk);
    tb_check(urx_q.size() == 0 && urx_meta_q.size() == 0, "nothing else at the UDP application");
  endtask

  // datagram sent by the UDP application; UDP sends from the address of interface 0
  task automatic expect_udp_tx(input bit [7:0] host, input bit [15:0] dport, input bit [15:0] sport, input bytes_t pl,
                               input int timeout, input string what);
    bit ok; frame_t f; bit same = 1;
    wait_frame(ip_q, timeout, ok, f);
    if (!ok) begin tb_error({what, ": no UDP frame"}); return; end
    if (f.b.size() != 14 + 20 + 8 + pl.size()) same = 0;
    else foreach (pl[i]) if (f.b[42 + i] != pl[i]) same = 0;
    tb_check(same && get_be(f.b, 0, 6) == peer_mac(host) && get_be(f.b, 6, 6) == if_mac(0) && get_be(f.b, 12, 2) == 16'h0800 &&
             f.b[14] == 8'h45 && get_be(f.b, 16, 2) == 28 + pl.size() && f.b[23] == 17 &&
             get_be(f.b, 26, 4) == if_ip(0) && get_be(f.b, 30, 4) == peer_ip(host) && ip_csum_ok(f.b) &&
             get_be(f.b, 34, 2) == sport && get_be(f.b, 36, 2) == dport && get_be(f.b, 38, 2) == 8 + pl.size(),
             $sformatf("%s: UDP frame of %0d bytes, payload %s, ports %0d to %0d, UDP length %0d, IP checksum %s", what, f.b.size(),
                       same ? "ok" : "WRONG", get_be(f.b, 34, 2), get_be(f.b, 36, 2), get_be(f.b, 38, 2), ip_csum_ok(f.b) ? "ok" : "WRONG"));
  endtask
  task automatic test_udp_tx();
    bytes_t pl;
    rx(make_arp(1, peer_mac(A), peer_ip(A), if_ip(0)));
    repeat (50) @(posedge ap_clk);
    for (int len = 1; len <= 1472; len += (len < 72 ? 1 : (len < 1400 ? 83 : 9))) begin
      pl = payload_of(len, 8'(len * 5));
      udp_send(peer_ip(A), 16'd6000 + len, UDP_PORT, pl);
      expect_udp_tx(A, 16'd6000 + len, UDP_PORT, pl, 1000, $sformatf("tx of %0d bytes", len));
    end
    fork begin for (int i = 0; i < 6; i++) udp_send(peer_ip(A), 16'd6100 + i, UDP_PORT, payload_of(30 + 17*i, 8'h40 + i)); end join_none
    for (int i = 0; i < 6; i++) expect_udp_tx(A, 16'd6100 + i, UDP_PORT, payload_of(30 + 17*i, 8'h40 + i), 1000, $sformatf("tx %0d of 6 back to back", i));
    wait fork;
    // to a host that is not known: waits for the ARP reply (the request comes from interface 0)
    pl = payload_of(900, 8'h55);
    fork udp_send(peer_ip(B), 16'd6200, UDP_PORT, pl); join_none
    begin
      bit ok; frame_t f;
      wait_frame(arp_q, 300, ok, f);
      tb_check(ok && get_be(f.b, 20, 2) == 1 && get_be(f.b, 28, 4) == if_ip(0) && get_be(f.b, 38, 4) == peer_ip(B), "datagram to unknown B: ARP request");
    end
    expect_none(ip_q, 2000, "datagram held while the ARP request is out");
    rx(make_arp(1, peer_mac(B), peer_ip(B), if_ip(0)));
    expect_udp_tx(B, 16'd6200, UDP_PORT, pl, 1000, "held datagram after the reply");
    wait fork;
  endtask

  // the three sources of mac_ip_encode and the three outputs of ip_handler at the same time
  task automatic test_mixed();
    localparam int N = 12;
    bytes_t tp[N]; int n_pong = 0, n_udp = 0, n_tcp = 0; bit bad = 0;
    rx(make_arp(1, peer_mac(A), peer_ip(A), MY_IP));
    rx(make_arp(1, peer_mac(A), peer_ip(A), if_ip(0)));
    repeat (50) @(posedge ap_clk);
    for (int i = 0; i < N; i++) tp[i] = make_ip(MY_IP, peer_ip(A), 50 + 97*i, 8'h60 + i, 0);
    fork
      begin
        for (int i = 0; i < N; i++) begin
          ping(A, MY_IP, MY_MAC, 40 + 61*i, 16'h400 + i);
          rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, make_udp(16'd4200 + i, UDP_PORT, 33 + 71*i, 8'h70 + i)), 1));
          rx(eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), MY_IP, 21 + 89*i, 8'h80 + i, 1), 1));
        end
      end
      begin for (int i = 0; i < N; i++) udp_send(peer_ip(A), 16'd6300 + i, UDP_PORT, payload_of(25 + 101*i, 8'h90 + i)); end
      begin for (int i = 0; i < N; i++) tx(tp[i]); end
    join
    repeat (3000) @(posedge ap_clk);
    // received side: each stream in order
    for (int i = 0; i < N; i++) begin
      expect_udp_rx(A, 16'd4200 + i, payload_of(33 + 71*i, 8'h70 + i), 1, $sformatf("mixed: UDP rx %0d", i));
      expect_tcp(make_ip(peer_ip(A), MY_IP, 21 + 89*i, 8'h80 + i, 1), 1, $sformatf("mixed: packet %0d at the TCP output", i));
    end
    // sent side: the three streams are interleaved, each of them in order
    tb_check(ip_q.size() == 3*N, $sformatf("mixed: %0d frames sent (%0d expected)", ip_q.size(), 3*N));
    while (ip_q.size() != 0) begin
      frame_t f; bytes_t e; bit same = 1;
      f = ip_q[0];
      if (f.b.size() < 34) begin bad = 1; void'(ip_q.pop_front()); continue; end
      case (f.b[23])
        8'd1:  begin expect_pong(A, MY_IP, MY_MAC, 40 + 61*n_pong, 16'h400 + n_pong, 1, $sformatf("mixed: echo reply %0d", n_pong)); n_pong++; end
        8'd17: begin expect_udp_tx(A, 16'd6300 + n_udp, UDP_PORT, payload_of(25 + 101*n_udp, 8'h90 + n_udp), 1, $sformatf("mixed: UDP tx %0d", n_udp)); n_udp++; end
        8'd6:  begin expect_ip(tp[n_tcp], peer_mac(A), 1, $sformatf("mixed: packet %0d of the test bench", n_tcp), t1); n_tcp++; end
        default: begin bad = 1; void'(ip_q.pop_front()); end
      endcase
    end
    tb_check(!bad && n_pong == N && n_udp == N && n_tcp == N, $sformatf("mixed: %0d echo replies, %0d UDP, %0d packets of the test bench", n_pong, n_udp, n_tcp));
  endtask
`endif

  //---------------------------------------------------------------------------
  // tests

  // IP packets in both directions: each length (each position of the end in a word),
  // header with options, what ip_handler has to drop, frames that end inside the headers
  task automatic test_ip_packets();
    bytes_t p, f;
    rx(make_arp(1, peer_mac(A), peer_ip(A), MY_IP));
    repeat (50) @(posedge ap_clk);
    for (int len = 0; len <= 150; len += (len < 72 ? 1 : 13)) begin
      p = make_ip(peer_ip(A), MY_IP, len, 8'hA0 + len, 1);
      rx(eth_wrap(MY_MAC, peer_mac(A), p, 1));
      expect_tcp(p, 300, $sformatf("rx, %0d bytes of payload", len));
      p = make_ip(MY_IP, peer_ip(A), len, 8'h50 + len, 0);
      tx(p);
      expect_ip(p, peer_mac(A), 300, $sformatf("tx, %0d bytes of payload", len), t1);
    end
    for (int ihl = 6; ihl <= 15; ihl += 3) begin
      p = make_ip(peer_ip(A), MY_IP, 40, 8'hC0, 1, ihl);
      rx(eth_wrap(MY_MAC, peer_mac(A), p, 1));
      expect_tcp(p, 300, $sformatf("rx, header of %0d words", ihl));
      p = make_ip(MY_IP, peer_ip(A), 40, 8'hC8, 0, ihl);
      tx(p);
      expect_ip(p, peer_mac(A), 300, $sformatf("tx, header of %0d words", ihl), t1);
    end
    // dropped: wrong checksum, another destination, back to back with good packets
    p = make_ip(peer_ip(A), MY_IP, 100, 8'hD0, 1);
    f = eth_wrap(MY_MAC, peer_mac(A), p); f[14 + 10] ^= 8'h01;
    rx(f);
    rx(eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), peer_ip(B), 100, 8'hD1, 1)));
    f = eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), MY_IP, 100, 8'hD2, 1, 7)); f[14 + 22] ^= 8'h10;   // in the options
    rx(f);
    rx(eth_wrap(MY_MAC, peer_mac(A), p));
    expect_tcp(p, 300, "rx, good packet behind three that are dropped");
    expect_none(tcp_q, 200, "wrong checksum and other destination dropped");
    // frames that end inside the Ethernet or IP header, and a header that is longer than the packet
    for (int n = 1; n <= 33; n++) begin
      f = eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), MY_IP, 0, 0, 1));
      while (f.size() > n) void'(f.pop_back());
      rx(f);
    end
    f = eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), MY_IP, 0, 0, 1)); f[14] = 8'h4F;
    rx(f);
    p = make_ip(peer_ip(A), MY_IP, 64, 8'hE0, 1);
    rx(eth_wrap(MY_MAC, peer_mac(A), p));
    expect_tcp(p, 300, "rx, good packet behind short frames");
    expect_none(tcp_q, 200, "short frames dropped");
    rx(make_arp(0, peer_mac(B), peer_ip(B), MY_IP));
    expect_arp(1, peer_mac(B), peer_ip(B), 300, "ARP request behind short frames");
  endtask

  task automatic test_learn_request();
    bytes_t p;
    rx(make_arp(0, peer_mac(A), peer_ip(A), MY_IP));
    expect_arp(1, peer_mac(A), peer_ip(A), 300, "request from A");
    p = make_ip(MY_IP, peer_ip(A), 100, 8'h10, 0);
    tx(p);
    expect_ip(p, peer_mac(A), 300, "packet to A", t1);
    expect_none(arp_q, 300, "no ARP request for A: learned from its request");
    // a request for another address is neither answered nor learned
    rx(make_arp(0, peer_mac(B), peer_ip(B), peer_ip(C)));
    expect_none(arp_q, 300, "request for another address not answered");
  endtask

  task automatic test_miss_wait();
    bytes_t p, p2;
    p = make_ip(MY_IP, peer_ip(B), 700, 8'h20, 0);
    // a held packet that does not fit into the buffer of the core (32 words) stalls its input
    fork tx(p); join_none
    expect_arp(0, 48'hFFFF_FFFF_FFFF, peer_ip(B), 300, "packet to unknown B");
    expect_none(ip_q, 3000, "packet held while the ARP request is out");
    rx(make_arp(1, peer_mac(B), peer_ip(B), MY_IP));
    wait fork;
    expect_ip(p, peer_mac(B), 300, "held packet after the reply", t1);
    p2 = make_ip(MY_IP, peer_ip(B), 64, 8'h28, 0);
    tx(p2);
    expect_ip(p2, peer_mac(B), 300, "next packet to B", t1);
    expect_none(arp_q, 100, "no further ARP request for B");
  endtask

  // More packets behind the held one than the core can buffer (32 words): its input stalls
  // until the reply comes, then all of them leave.
  task automatic test_miss_backlog();
    bytes_t p[4];
    for (int i = 0; i < 4; i++) p[i] = make_ip(MY_IP, peer_ip(B), 1400, 8'h80 + i, 0);
    fork begin for (int i = 0; i < 4; i++) tx(p[i]); end join_none
    expect_arp(0, 48'hFFFF_FFFF_FFFF, peer_ip(B), 300, "packets to unknown B");
    expect_none(ip_q, 3000, "packets held while the ARP request is out");
    tb_check(tx_tvalid && !tx_tready, "input of mac_ip_encode stalled");
    rx(make_arp(1, peer_mac(B), peer_ip(B), MY_IP));
    // the lookup of the 2nd packet follows the reply at once and has to see the new entry
    for (int i = 0; i < 4; i++) expect_ip(p[i], peer_mac(B), 1000, $sformatf("held packet %0d after the reply", i), t1);
    wait fork;
    expect_none(arp_q, 100, "no further ARP request for B");
    // lookups around the cycle in which an entry is written
    for (int d = 0; d < 24; d++) begin
      bytes_t q;
      q = make_ip(MY_IP, peer_ip(8'd20 + d), 64, 8'h90 + d, 0);
      fork
        rx(make_arp(1, peer_mac(8'd20 + d), peer_ip(8'd20 + d), MY_IP));
        begin repeat (d + 4) @(posedge ap_clk); tx(q); end
      join
      expect_ip(q, peer_mac(8'd20 + d), 300, $sformatf("packet %0d cycles after the reply frame", d + 4), t1);
      arp_q.delete();   // a lookup that is earlier than the reply sends a request
    end
  endtask

  task automatic test_miss_timeout();
    bytes_t pa, pc;
    // A known
    rx(make_arp(1, peer_mac(A), peer_ip(A), MY_IP));
    repeat (50) @(posedge ap_clk);
    pc = make_ip(MY_IP, peer_ip(C), 200, 8'h30, 0);
    pa = make_ip(MY_IP, peer_ip(A), 200, 8'h38, 0);
    t0 = cycle;
    fork begin tx(pc); tx(pa); end join_none
    expect_arp(0, 48'hFFFF_FFFF_FFFF, peer_ip(C), 300, "packet to C, nobody answers");
    expect_ip(pa, peer_mac(A), 400000, "packet to A behind it", t1);
    tb_check(t1 - t0 > 250000 && t1 - t0 < 275000, $sformatf("packet to C dropped after the wait (%0d cycles)", t1 - t0));
    // again: dropped at once, the request is still sent
    t0 = cycle;
    tx(pc); tx(pa);
    expect_arp(0, 48'hFFFF_FFFF_FFFF, peer_ip(C), 300, "second packet to C");
    expect_ip(pa, peer_mac(A), 300, "packet to A behind it", t1);
    tb_check(t1 - t0 < 200, $sformatf("second packet to C dropped at once (%0d cycles)", t1 - t0));
    // C answers late
    rx(make_arp(1, peer_mac(C), peer_ip(C), MY_IP));
    repeat (50) @(posedge ap_clk);
    tx(pc);
    expect_ip(pc, peer_mac(C), 300, "packet to C after its reply", t1);
    expect_none(arp_q, 100, "no further ARP request for C");
  endtask

  task automatic test_gateway();
    bytes_t p;
    p = make_ip(MY_IP, {8'd192, 8'd168, 8'd1, 8'd1}, 100, 8'h40, 0);
    fork tx(p); join_none
    expect_arp(0, 48'hFFFF_FFFF_FFFF, GW_IP, 300, "packet out of the subnet");
    rx(make_arp(1, peer_mac(254), GW_IP, MY_IP));
    wait fork;
    expect_ip(p, peer_mac(254), 300, "packet through the gateway", t1);
  endtask

  // Reset while a frame is coming in and a packet is going out; the rest of both follows after
  // the reset, as it does from the MAC and from the TCP core. Then everything has to work.
  task automatic reset_at(input int off);
    bytes_t rxf, txp, p;
    int e0 = err_count;
    // traffic before the reset
    rx(make_arp(0, peer_mac(A), peer_ip(A), MY_IP));
    rx(make_arp(1, peer_mac(A), peer_ip(A), MY_IP));
    repeat (40) @(posedge ap_clk);
    arp_q.delete();
    rxf = eth_wrap(MY_MAC, peer_mac(A), make_ip(peer_ip(A), MY_IP, 700, 8'h50, 1));
    txp = make_ip(MY_IP, peer_ip(A), 700, 8'h58, 0);
    fork
`ifdef TB_STACK
      // the reset meets a packet for TCP, a ping or a datagram, in the cores or on the way out
      begin
        for (int i = 0; i < 2; i++) begin
          case ((off + i) % 3)
            0: rx(rxf);
            1: ping(A, MY_IP, MY_MAC, 600, 16'h500);
            2: rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, make_udp(16'd4300, UDP_PORT, 600, 8'h33))));
          endcase
        end
        rx(rxf);
      end
      begin
        if (off % 2) udp_send(peer_ip(A), 16'd6400, UDP_PORT, payload_of(700, 8'h44));
        tx(txp); tx(txp); tx(txp);
      end
`else
      begin rx(rxf); rx(rxf); rx(rxf); end
      begin tx(txp); tx(txp); tx(txp); end
`endif
      begin repeat (off) @(posedge ap_clk); ap_rst_n = 0; end
    join
    repeat (20) @(posedge ap_clk);
    ap_rst_n = 1;
    repeat (700) @(posedge ap_clk);
    // The rest of the interrupted packet looks like a packet to some address out of the
    // subnet: with the gateway known it leaves at once instead of waiting for an ARP reply.
    rx(make_arp(1, peer_mac(254), GW_IP, MY_IP));
    repeat (50) @(posedge ap_clk);
    // rest of the interrupted frames
    fork
      drive(0, rxf, REST_WORD);
      drive(1, txp, REST_WORD);
    join
    repeat (300) @(posedge ap_clk);
    arp_q.delete(); ip_q.delete(); tcp_q.delete(); urx_q.delete(); urx_meta_q.delete();
    // now it has to work
    rx(make_arp(0, peer_mac(A), peer_ip(A), MY_IP));
    expect_arp(1, peer_mac(A), peer_ip(A), 300, $sformatf("reset at %0d: ARP request", off));
    rx(make_arp(1, peer_mac(A), peer_ip(A), MY_IP));
    p = make_ip(peer_ip(A), MY_IP, 300, 8'h60, 1);
    rx(eth_wrap(MY_MAC, peer_mac(A), p));
    expect_tcp(p, 300, $sformatf("reset at %0d: 1st rx packet", off));
    rx(make_arp(0, peer_mac(B), peer_ip(B), MY_IP));
    expect_arp(1, peer_mac(B), peer_ip(B), 300, $sformatf("reset at %0d: 2nd ARP request", off));
    p = make_ip(peer_ip(A), MY_IP, 100, 8'h68, 1);
    rx(eth_wrap(MY_MAC, peer_mac(A), p));
    expect_tcp(p, 300, $sformatf("reset at %0d: 2nd rx packet", off));
    p = make_ip(MY_IP, peer_ip(A), 300, 8'h70, 0);
    tx(p);
    expect_ip(p, peer_mac(A), 300, $sformatf("reset at %0d: 1st tx packet", off), t1);
    p = make_ip(MY_IP, peer_ip(A), 100, 8'h78, 0);
    tx(p);
    expect_ip(p, peer_mac(A), 300, $sformatf("reset at %0d: 2nd tx packet", off), t1);
`ifdef TB_STACK
    rx(make_arp(1, peer_mac(A), peer_ip(A), if_ip(0)));
    for (int i = 0; i < 2; i++) begin
      ping(A, MY_IP, MY_MAC, 100 + 50*i, 16'h600 + i);
      expect_pong(A, MY_IP, MY_MAC, 100 + 50*i, 16'h600 + i, 1000, $sformatf("reset at %0d: ping %0d", off, i));
      rx(eth_wrap(MY_MAC, peer_mac(A), make_ip_proto(peer_ip(A), MY_IP, 8'd17, make_udp(16'd4400 + i, UDP_PORT, 90 + 40*i, 8'h66 + i))));
      expect_udp_rx(A, 16'd4400 + i, payload_of(90 + 40*i, 8'h66 + i), 1000, $sformatf("reset at %0d: UDP rx %0d", off, i));
      udp_send(peer_ip(A), 16'd6500 + i, UDP_PORT, payload_of(80 + 30*i, 8'h77 + i));
      expect_udp_tx(A, 16'd6500 + i, UDP_PORT, payload_of(80 + 30*i, 8'h77 + i), 1000, $sformatf("reset at %0d: UDP tx %0d", off, i));
    end
`endif
    if (err_count != e0) $display("[%0d] TB-RESET-FAIL: reset at cycle %0d", cycle, off);
    do_reset();
  endtask

  int sweep_failed = 0;
  task automatic test_reset_sweep();
    int e;
    for (int off = 1; off <= RESET_POSITIONS; off++) begin
      e = err_count;
      reset_at(off);
      if (err_count != e) sweep_failed++;
    end
    $display("TB-RESET-SWEEP: %0d of %0d reset positions failed", sweep_failed, RESET_POSITIONS);
  endtask

  string testname;
  task automatic run(input string name);
    int e = err_count;
    if (testname != "" && testname != name) return;
    $display("=== test %s ===", name);
    do_reset();
    case (name)
      "ip_packets"   : test_ip_packets();
      "learn_request": test_learn_request();
      "miss_wait"    : test_miss_wait();
      "miss_backlog" : test_miss_backlog();
      "miss_timeout" : test_miss_timeout();
      "gateway"      : test_gateway();
`ifdef TB_STACK
      "ping"         : test_ping();
      "udp_rx"       : test_udp_rx();
      "udp_tx"       : test_udp_tx();
      "mixed"        : test_mixed();
`endif
      "reset_sweep"  : test_reset_sweep();
    endcase
    $display("=== %s: %s ===", name, err_count == e ? "PASS" : "FAIL");
  endtask

  // a hang of the cores must not hang the simulation
  always @(posedge ap_clk) if (cycle == 6_000_000) begin
    $display("[%0d] TB-ERROR: watchdog", cycle);
    $display("TB-RESULT: FAIL (watchdog)");
    $finish;
  end

  initial begin
    if (!$value$plusargs("TESTNAME=%s", testname)) testname = "";
    run("ip_packets");
    run("learn_request");
    run("miss_wait");
    run("miss_backlog");
    run("miss_timeout");
    run("gateway");
`ifdef TB_STACK
    run("ping");
    run("udp_rx");
    run("udp_tx");
    run("mixed");
`endif
    run("reset_sweep");
    $display("TB-RESULT: %s (%0d errors)", err_count == 0 ? "PASS" : "FAIL", err_count);
    $finish;
  end
endmodule
