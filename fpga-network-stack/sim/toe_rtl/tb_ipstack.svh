// IP layer cores between the test bench and the TOE (included in tb_toe_top with TB_IPSTACK):
// the 64 bit stack as in network_krnl,
//
//   TB packet -> Ethernet frame -> ip_handler -+-> toe_top
//                                              +-> arp_server_subnet
//                                              +-> icmp_server
//                                              +-> ipv4 -> udp -> (UDP application of this file)
//   toe_top, icmp_server, ipv4 <- udp -> merge -> mac_ip_encode -> Ethernet frame -> TB packet
//
// The tests of tb_toe_top run unchanged: this file adds and removes the Ethernet header, answers
// the ARP requests of the stack as the hosts of the network would, and checks the MAC addresses.
// Besides the packets of the test there is background traffic (unless plusarg NO_BG): pings and
// UDP datagrams in both directions, all of them checked.

localparam bit [31:0] IPS_GW   = 32'h0A0000FE;    // 10.0.0.254
localparam bit [31:0] IPS_MASK = 32'hFFFFFF00;
localparam bit [31:0] IPS_BG_IP = 32'h0A0000C8;   // 10.0.0.200: the host of the background traffic
localparam bit [15:0] IPS_UDP_PORT = 16'd5001;
localparam int        IPS_BG_PERIOD = 2500;       // cycles between two rounds of background traffic

typedef byte unsigned ips_bytes_t[$];
typedef struct { ips_bytes_t b; } ips_frame_t;

function automatic bit [47:0] ips_le48(input bit [47:0] v);
  return {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]};
endfunction
// MAC address of a host of the network
function automatic bit [47:0] ips_peer_mac(input bit [31:0] ip); return {16'h0200, ip}; endfunction
function automatic bit [47:0] ips_if_mac(input int i); return 48'h02_00_00_00_00_02 + i; endfunction
`ifdef TB_IPSTACK_MULTI_IF
localparam int IPS_NIF = NUM_IF;
localparam int IPS_LUPW = 40;
function automatic bit [31:0] ips_if_ip(input int i); return IF_IP[i]; endfunction
wire [127:0] ips_my_ips  = {ip_to_le(IF_IP[3]), ip_to_le(IF_IP[2]), ip_to_le(IF_IP[1]), ip_to_le(IF_IP[0])};
wire [191:0] ips_my_macs = {ips_le48(ips_if_mac(3)), ips_le48(ips_if_mac(2)), ips_le48(ips_if_mac(1)), ips_le48(ips_if_mac(0))};
`else
localparam int IPS_NIF = 1;
localparam int IPS_LUPW = 32;
function automatic bit [31:0] ips_if_ip(input int i); return TOE_IP; endfunction
wire [31:0] ips_my_ips  = ip_to_le(TOE_IP);
wire [47:0] ips_my_macs = ips_le48(ips_if_mac(0));
`endif
// interface of a local address, -1: none
function automatic int ips_if_of(input bit [31:0] ip);
  for (int i = 0; i < IPS_NIF; i++) if (ips_if_ip(i) == ip) return i;
  return -1;
endfunction

//-----------------------------------------------------------------------------
// streams
reg  [63:0] ips_raw_tdata = 0; reg [7:0] ips_raw_tkeep = 0; reg ips_raw_tlast = 0; reg ips_raw_tvalid = 0; wire ips_raw_tready;
wire [63:0] ips_arp_rx_tdata; wire [7:0] ips_arp_rx_tkeep; wire ips_arp_rx_tlast, ips_arp_rx_tvalid, ips_arp_rx_tready;
wire [63:0] ips_arp_tx_tdata; wire [7:0] ips_arp_tx_tkeep; wire ips_arp_tx_tlast, ips_arp_tx_tvalid;
wire [63:0] ips_net_tdata;    wire [7:0] ips_net_tkeep;    wire ips_net_tlast, ips_net_tvalid;
wire [63:0] ips_mie_tdata;    wire [7:0] ips_mie_tkeep;    wire ips_mie_tlast, ips_mie_tvalid, ips_mie_tready;
wire [63:0] ips_icmp_rx_tdata; wire [7:0] ips_icmp_rx_tkeep; wire ips_icmp_rx_tlast, ips_icmp_rx_tvalid, ips_icmp_rx_tready;
wire [63:0] ips_icmp_tx_tdata; wire [7:0] ips_icmp_tx_tkeep; wire ips_icmp_tx_tlast, ips_icmp_tx_tvalid, ips_icmp_tx_tready;
wire [63:0] ips_udp_rx_tdata;  wire [7:0] ips_udp_rx_tkeep;  wire ips_udp_rx_tlast, ips_udp_rx_tvalid, ips_udp_rx_tready;
wire [63:0] ips_udp_tx_tdata;  wire [7:0] ips_udp_tx_tkeep;  wire ips_udp_tx_tlast, ips_udp_tx_tvalid, ips_udp_tx_tready;
wire [63:0] ips_i2u_tdata; wire [7:0] ips_i2u_tkeep; wire ips_i2u_tlast, ips_i2u_tvalid, ips_i2u_tready;
wire [63:0] ips_u2i_tdata; wire [7:0] ips_u2i_tkeep; wire ips_u2i_tlast, ips_u2i_tvalid, ips_u2i_tready;
wire [47:0] ips_i2u_meta; wire ips_i2u_meta_valid, ips_i2u_meta_ready;
wire [47:0] ips_u2i_meta; wire ips_u2i_meta_valid, ips_u2i_meta_ready;
wire [IPS_LUPW-1:0] ips_lup_req_tdata; wire ips_lup_req_tvalid, ips_lup_req_tready;
wire [55:0] ips_lup_rsp_tdata; wire ips_lup_rsp_tvalid, ips_lup_rsp_tready;
// UDP application
reg  [63:0] ips_uapp_tdata = 0; reg [7:0] ips_uapp_tkeep = 0; reg ips_uapp_tlast = 0; reg ips_uapp_tvalid = 0; wire ips_uapp_tready;
reg  [175:0] ips_uapp_meta = 0; reg ips_uapp_meta_valid = 0; wire ips_uapp_meta_ready;
wire [63:0] ips_urx_tdata; wire [7:0] ips_urx_tkeep; wire ips_urx_tlast, ips_urx_tvalid;
wire [175:0] ips_urx_meta; wire ips_urx_meta_valid;
// packets of the TOE for the test bench
reg  [63:0] ips_m_tdata = 0; reg [7:0] ips_m_tkeep = 0; reg ips_m_tlast = 0; reg ips_m_tvalid = 0;
assign m_tcp_tdata = ips_m_tdata; assign m_tcp_tkeep = ips_m_tkeep; assign m_tcp_tlast = ips_m_tlast; assign m_tcp_tvalid = ips_m_tvalid;
assign s_tcp_tready = 1'b1;

ip_handler_top ips_ip_handler (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .s_axis_raw_TDATA(ips_raw_tdata), .s_axis_raw_TKEEP(ips_raw_tkeep), .s_axis_raw_TSTRB(ips_raw_tkeep), .s_axis_raw_TLAST(ips_raw_tlast),
  .s_axis_raw_TVALID(ips_raw_tvalid), .s_axis_raw_TREADY(ips_raw_tready),
  .m_axis_arp_TDATA(ips_arp_rx_tdata), .m_axis_arp_TKEEP(ips_arp_rx_tkeep), .m_axis_arp_TSTRB(), .m_axis_arp_TLAST(ips_arp_rx_tlast),
  .m_axis_arp_TVALID(ips_arp_rx_tvalid), .m_axis_arp_TREADY(ips_arp_rx_tready),
  .m_axis_tcp_TDATA(dut_s_tdata), .m_axis_tcp_TKEEP(dut_s_tkeep), .m_axis_tcp_TSTRB(), .m_axis_tcp_TLAST(dut_s_tlast),
  .m_axis_tcp_TVALID(dut_s_tvalid), .m_axis_tcp_TREADY(dut_s_tready),
  .m_axis_icmp_TDATA(ips_icmp_rx_tdata), .m_axis_icmp_TKEEP(ips_icmp_rx_tkeep), .m_axis_icmp_TSTRB(), .m_axis_icmp_TLAST(ips_icmp_rx_tlast),
  .m_axis_icmp_TVALID(ips_icmp_rx_tvalid), .m_axis_icmp_TREADY(ips_icmp_rx_tready),
  .m_axis_udp_TDATA(ips_udp_rx_tdata), .m_axis_udp_TKEEP(ips_udp_rx_tkeep), .m_axis_udp_TSTRB(), .m_axis_udp_TLAST(ips_udp_rx_tlast),
  .m_axis_udp_TVALID(ips_udp_rx_tvalid), .m_axis_udp_TREADY(ips_udp_rx_tready),
  .m_axis_icmpv6_TDATA(), .m_axis_icmpv6_TKEEP(), .m_axis_icmpv6_TSTRB(), .m_axis_icmpv6_TLAST(), .m_axis_icmpv6_TVALID(), .m_axis_icmpv6_TREADY(1'b1),
  .m_axis_ipv6udp_TDATA(), .m_axis_ipv6udp_TKEEP(), .m_axis_ipv6udp_TSTRB(), .m_axis_ipv6udp_TLAST(), .m_axis_ipv6udp_TVALID(), .m_axis_ipv6udp_TREADY(1'b1),
  .m_axis_roce_TDATA(), .m_axis_roce_TKEEP(), .m_axis_roce_TSTRB(), .m_axis_roce_TLAST(), .m_axis_roce_TVALID(), .m_axis_roce_TREADY(1'b1),
  .myIpAddress(ips_my_ips)
);

arp_server_subnet_top ips_arp (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .s_axis_TDATA(ips_arp_rx_tdata), .s_axis_TKEEP(ips_arp_rx_tkeep), .s_axis_TSTRB(ips_arp_rx_tkeep), .s_axis_TLAST(ips_arp_rx_tlast),
  .s_axis_TVALID(ips_arp_rx_tvalid), .s_axis_TREADY(ips_arp_rx_tready),
  .m_axis_TDATA(ips_arp_tx_tdata), .m_axis_TKEEP(ips_arp_tx_tkeep), .m_axis_TSTRB(), .m_axis_TLAST(ips_arp_tx_tlast),
  .m_axis_TVALID(ips_arp_tx_tvalid), .m_axis_TREADY(1'b1),
  .s_axis_arp_lookup_request_TDATA(ips_lup_req_tdata), .s_axis_arp_lookup_request_TVALID(ips_lup_req_tvalid), .s_axis_arp_lookup_request_TREADY(ips_lup_req_tready),
  .m_axis_arp_lookup_reply_TDATA(ips_lup_rsp_tdata), .m_axis_arp_lookup_reply_TVALID(ips_lup_rsp_tvalid), .m_axis_arp_lookup_reply_TREADY(ips_lup_rsp_tready),
  .s_axis_host_arp_lookup_request_TDATA(32'd0), .s_axis_host_arp_lookup_request_TVALID(1'b0), .s_axis_host_arp_lookup_request_TREADY(),
  .m_axis_host_arp_lookup_reply_TDATA(), .m_axis_host_arp_lookup_reply_TVALID(), .m_axis_host_arp_lookup_reply_TREADY(1'b1),
  .myMacAddress(ips_my_macs), .myIpAddress(ips_my_ips),
  .regRequestCount(), .regRequestCount_ap_vld(), .regReplyCount(), .regReplyCount_ap_vld()
);

mac_ip_encode_top ips_mie (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .s_axis_ip_TDATA(ips_mie_tdata), .s_axis_ip_TKEEP(ips_mie_tkeep), .s_axis_ip_TSTRB(ips_mie_tkeep), .s_axis_ip_TLAST(ips_mie_tlast),
  .s_axis_ip_TVALID(ips_mie_tvalid), .s_axis_ip_TREADY(ips_mie_tready),
  .m_axis_ip_TDATA(ips_net_tdata), .m_axis_ip_TKEEP(ips_net_tkeep), .m_axis_ip_TSTRB(), .m_axis_ip_TLAST(ips_net_tlast),
  .m_axis_ip_TVALID(ips_net_tvalid), .m_axis_ip_TREADY(1'b1),
  .m_axis_arp_lookup_request_TDATA(ips_lup_req_tdata), .m_axis_arp_lookup_request_TVALID(ips_lup_req_tvalid), .m_axis_arp_lookup_request_TREADY(ips_lup_req_tready),
  .s_axis_arp_lookup_reply_TDATA(ips_lup_rsp_tdata), .s_axis_arp_lookup_reply_TVALID(ips_lup_rsp_tvalid), .s_axis_arp_lookup_reply_TREADY(ips_lup_rsp_tready),
`ifdef TB_IPSTACK_MULTI_IF
  .myIpAddress(ips_my_ips),
`endif
  .myMacAddress(ips_my_macs), .regSubNetMask(ip_to_le(IPS_MASK)), .regDefaultGateway(ip_to_le(IPS_GW))
);

icmp_server_top ips_icmp (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .s_axis_TDATA(ips_icmp_rx_tdata), .s_axis_TKEEP(ips_icmp_rx_tkeep), .s_axis_TSTRB(ips_icmp_rx_tkeep), .s_axis_TLAST(ips_icmp_rx_tlast),
  .s_axis_TVALID(ips_icmp_rx_tvalid), .s_axis_TREADY(ips_icmp_rx_tready),
  .udpIn_TDATA(64'd0), .udpIn_TKEEP(8'd0), .udpIn_TSTRB(8'd0), .udpIn_TLAST(1'b0), .udpIn_TVALID(1'b0), .udpIn_TREADY(),
  .ttlIn_TDATA(64'd0), .ttlIn_TKEEP(8'd0), .ttlIn_TSTRB(8'd0), .ttlIn_TLAST(1'b0), .ttlIn_TVALID(1'b0), .ttlIn_TREADY(),
  .m_axis_TDATA(ips_icmp_tx_tdata), .m_axis_TKEEP(ips_icmp_tx_tkeep), .m_axis_TSTRB(), .m_axis_TLAST(ips_icmp_tx_tlast),
  .m_axis_TVALID(ips_icmp_tx_tvalid), .m_axis_TREADY(ips_icmp_tx_tready)
);

// UDP uses the address of interface 0
ipv4_top ips_ipv4 (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .local_ipv4_address(ip_to_le(ips_if_ip(0))), .protocol(8'h11),
  .s_axis_rx_data_TDATA(ips_udp_rx_tdata), .s_axis_rx_data_TKEEP(ips_udp_rx_tkeep), .s_axis_rx_data_TSTRB(ips_udp_rx_tkeep), .s_axis_rx_data_TLAST(ips_udp_rx_tlast),
  .s_axis_rx_data_TVALID(ips_udp_rx_tvalid), .s_axis_rx_data_TREADY(ips_udp_rx_tready),
  .m_axis_rx_meta_TDATA(ips_i2u_meta), .m_axis_rx_meta_TVALID(ips_i2u_meta_valid), .m_axis_rx_meta_TREADY(ips_i2u_meta_ready),
  .m_axis_rx_data_TDATA(ips_i2u_tdata), .m_axis_rx_data_TKEEP(ips_i2u_tkeep), .m_axis_rx_data_TSTRB(), .m_axis_rx_data_TLAST(ips_i2u_tlast),
  .m_axis_rx_data_TVALID(ips_i2u_tvalid), .m_axis_rx_data_TREADY(ips_i2u_tready),
  .s_axis_tx_meta_TDATA(ips_u2i_meta), .s_axis_tx_meta_TVALID(ips_u2i_meta_valid), .s_axis_tx_meta_TREADY(ips_u2i_meta_ready),
  .s_axis_tx_data_TDATA(ips_u2i_tdata), .s_axis_tx_data_TKEEP(ips_u2i_tkeep), .s_axis_tx_data_TSTRB(ips_u2i_tkeep), .s_axis_tx_data_TLAST(ips_u2i_tlast),
  .s_axis_tx_data_TVALID(ips_u2i_tvalid), .s_axis_tx_data_TREADY(ips_u2i_tready),
  .m_axis_tx_data_TDATA(ips_udp_tx_tdata), .m_axis_tx_data_TKEEP(ips_udp_tx_tkeep), .m_axis_tx_data_TSTRB(), .m_axis_tx_data_TLAST(ips_udp_tx_tlast),
  .m_axis_tx_data_TVALID(ips_udp_tx_tvalid), .m_axis_tx_data_TREADY(ips_udp_tx_tready)
);

udp_top ips_udp (
  .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
  .reg_ip_address({4{ip_to_le(ips_if_ip(0))}}), .reg_listen_port(IPS_UDP_PORT),
  .s_axis_rx_meta_TDATA(ips_i2u_meta), .s_axis_rx_meta_TVALID(ips_i2u_meta_valid), .s_axis_rx_meta_TREADY(ips_i2u_meta_ready),
  .s_axis_rx_data_TDATA(ips_i2u_tdata), .s_axis_rx_data_TKEEP(ips_i2u_tkeep), .s_axis_rx_data_TSTRB(ips_i2u_tkeep), .s_axis_rx_data_TLAST(ips_i2u_tlast),
  .s_axis_rx_data_TVALID(ips_i2u_tvalid), .s_axis_rx_data_TREADY(ips_i2u_tready),
  .m_axis_rx_meta_TDATA(ips_urx_meta), .m_axis_rx_meta_TVALID(ips_urx_meta_valid), .m_axis_rx_meta_TREADY(1'b1),
  .m_axis_rx_data_TDATA(ips_urx_tdata), .m_axis_rx_data_TKEEP(ips_urx_tkeep), .m_axis_rx_data_TSTRB(), .m_axis_rx_data_TLAST(ips_urx_tlast),
  .m_axis_rx_data_TVALID(ips_urx_tvalid), .m_axis_rx_data_TREADY(1'b1),
  .s_axis_tx_meta_TDATA(ips_uapp_meta), .s_axis_tx_meta_TVALID(ips_uapp_meta_valid), .s_axis_tx_meta_TREADY(ips_uapp_meta_ready),
  .s_axis_tx_data_TDATA(ips_uapp_tdata), .s_axis_tx_data_TKEEP(ips_uapp_tkeep), .s_axis_tx_data_TSTRB(ips_uapp_tkeep), .s_axis_tx_data_TLAST(ips_uapp_tlast),
  .s_axis_tx_data_TVALID(ips_uapp_tvalid), .s_axis_tx_data_TREADY(ips_uapp_tready),
  .m_axis_tx_meta_TDATA(ips_u2i_meta), .m_axis_tx_meta_TVALID(ips_u2i_meta_valid), .m_axis_tx_meta_TREADY(ips_u2i_meta_ready),
  .m_axis_tx_data_TDATA(ips_u2i_tdata), .m_axis_tx_data_TKEEP(ips_u2i_tkeep), .m_axis_tx_data_TSTRB(), .m_axis_tx_data_TLAST(ips_u2i_tlast),
  .m_axis_tx_data_TVALID(ips_u2i_tvalid), .m_axis_tx_data_TREADY(ips_u2i_tready)
);

// merge of the packets for mac_ip_encode (network_krnl: axis_interconnect): one packet at a time
// 0 = ICMP, 1 = UDP, 2 = TOE
reg [1:0] ips_mux_sel = 0; reg ips_mux_busy = 0;
wire [2:0] ips_mux_valid = {dut_m_tvalid, ips_udp_tx_tvalid, ips_icmp_tx_tvalid};
wire [2:0] ips_mux_last  = {dut_m_tlast, ips_udp_tx_tlast, ips_icmp_tx_tlast};
assign ips_mie_tvalid = ips_mux_busy && ips_mux_valid[ips_mux_sel];
assign ips_mie_tdata  = (ips_mux_sel == 0) ? ips_icmp_tx_tdata : (ips_mux_sel == 1) ? ips_udp_tx_tdata : dut_m_tdata;
assign ips_mie_tkeep  = (ips_mux_sel == 0) ? ips_icmp_tx_tkeep : (ips_mux_sel == 1) ? ips_udp_tx_tkeep : dut_m_tkeep;
assign ips_mie_tlast  = ips_mux_last[ips_mux_sel];
assign ips_icmp_tx_tready = ips_mux_busy && ips_mux_sel == 0 && ips_mie_tready;
assign ips_udp_tx_tready  = ips_mux_busy && ips_mux_sel == 1 && ips_mie_tready;
assign dut_m_tready       = ips_mux_busy && ips_mux_sel == 2 && ips_mie_tready;
always @(posedge ap_clk) begin
  if (!ap_rst_n) begin ips_mux_busy <= 0; ips_mux_sel <= 0; end
  else if (!ips_mux_busy) begin
    for (int i = 3; i >= 1; i--) if (ips_mux_valid[(ips_mux_sel + i) % 3]) begin ips_mux_sel <= (ips_mux_sel + i) % 3; ips_mux_busy <= 1; end
  end
  else if (ips_mie_tvalid && ips_mie_tready && ips_mie_tlast) ips_mux_busy <= 0;
end

//-----------------------------------------------------------------------------
// helpers
function automatic void ips_push_be(ref ips_bytes_t b, input bit [47:0] v, input int n);
  for (int i = n - 1; i >= 0; i--) b.push_back(v[i*8 +: 8]);
endfunction
function automatic bit [47:0] ips_get_be(input ips_bytes_t b, input int off, input int n);
  bit [47:0] v = 0;
  for (int i = 0; i < n; i++) v = (v << 8) | b[off + i];
  return v;
endfunction
function automatic bit [15:0] ips_csum(input ips_bytes_t b, input int from, input int n);
  bit [31:0] sum = 0;
  for (int i = 0; i < n; i += 2) sum += {b[from + i], (i + 1 < n) ? b[from + i + 1] : 8'h00};
  sum = (sum & 16'hFFFF) + (sum >> 16); sum = (sum & 16'hFFFF) + (sum >> 16);
  return ~sum[15:0];
endfunction
// Ethernet frame with an IP packet, padded to the minimum frame size
function automatic ips_bytes_t ips_eth(input bit [47:0] dmac, input bit [47:0] smac, input ips_bytes_t ip);
  ips_bytes_t b;
  ips_push_be(b, dmac, 6); ips_push_be(b, smac, 6); ips_push_be(b, 16'h0800, 2);
  foreach (ip[i]) b.push_back(ip[i]);
  while (b.size() < 60) b.push_back(0);
  return b;
endfunction
function automatic ips_bytes_t ips_ip(input bit [31:0] sip, input bit [31:0] dip, input bit [7:0] proto, input ips_bytes_t pl);
  ips_bytes_t b; bit [15:0] cs;
  b.push_back(8'h45); b.push_back(0); ips_push_be(b, 16'(20 + pl.size()), 2);
  ips_push_be(b, 16'h4321, 2); ips_push_be(b, 16'h4000, 2); b.push_back(64); b.push_back(proto); ips_push_be(b, 16'h0, 2);
  ips_push_be(b, sip, 4); ips_push_be(b, dip, 4);
  cs = ips_csum(b, 0, 20); b[10] = cs[15:8]; b[11] = cs[7:0];
  foreach (pl[i]) b.push_back(pl[i]);
  return b;
endfunction
function automatic ips_bytes_t ips_echo(input bit [7:0] typ, input bit [15:0] seq, input int len);
  ips_bytes_t b; bit [15:0] cs;
  b.push_back(typ); b.push_back(0); b.push_back(0); b.push_back(0);
  ips_push_be(b, 16'hBEEF, 2); ips_push_be(b, seq, 2);
  for (int i = 0; i < len; i++) b.push_back(8'(seq + i));
  cs = ips_csum(b, 0, b.size()); b[2] = cs[15:8]; b[3] = cs[7:0];
  return b;
endfunction
function automatic ips_bytes_t ips_payload(input int len, input bit [7:0] seed);
  ips_bytes_t b;
  for (int i = 0; i < len; i++) b.push_back(8'(seed + i));
  return b;
endfunction

//-----------------------------------------------------------------------------
// to the stack: frames from the network
ips_frame_t ips_rxq[$];
ips_bytes_t ips_s_acc, ips_rx_cur;
int ips_rx_pos = 0; bit ips_rx_active = 0;

function automatic void ips_rx_frame(input ips_bytes_t f);
  ips_frame_t fr; fr.b = f; ips_rxq.push_back(fr);
endfunction

// packet of the test bench: Ethernet header to the interface of its destination address
// (not a local address: to interface 0, ip_handler drops it)
always @(posedge ap_clk) begin
  if (!ap_rst_n) ips_s_acc.delete();
  else if (s_tcp_tvalid) begin
    for (int i = 0; i < 8; i++) if (s_tcp_tkeep[i]) ips_s_acc.push_back(s_tcp_tdata[8*i +: 8]);
    if (s_tcp_tlast) begin
      int ifid; bit [31:0] sip, dip;
      sip = (ips_s_acc.size() >= 20) ? ips_get_be(ips_s_acc, 12, 4) : 0;
      dip = (ips_s_acc.size() >= 20) ? ips_get_be(ips_s_acc, 16, 4) : 0;
      ifid = ips_if_of(dip); if (ifid < 0) ifid = 0;
      ips_rx_frame(ips_eth(ips_if_mac(ifid), ips_peer_mac(sip), ips_s_acc));
      ips_s_acc.delete();
    end
  end
end

always @(posedge ap_clk) begin
  if (!ap_rst_n) begin
    ips_raw_tvalid <= 0; ips_rx_active = 0; ips_rxq.delete();
  end
  else if (!ips_raw_tvalid || ips_raw_tready) begin
    if (!ips_rx_active && ips_rxq.size() != 0) begin
      ips_frame_t fr; fr = ips_rxq.pop_front(); ips_rx_cur = fr.b; ips_rx_pos = 0; ips_rx_active = 1;
    end
    if (ips_rx_active) begin
      bit [63:0] d; bit [7:0] k;
      d = 0; k = 0;
      for (int i = 0; i < 8; i++) if (ips_rx_pos + i < ips_rx_cur.size()) begin d[8*i +: 8] = ips_rx_cur[ips_rx_pos + i]; k[i] = 1; end
      ips_raw_tdata <= d; ips_raw_tkeep <= k; ips_raw_tlast <= (ips_rx_pos + 8 >= ips_rx_cur.size()); ips_raw_tvalid <= 1;
      ips_rx_pos += 8;
      if (ips_rx_pos >= ips_rx_cur.size()) ips_rx_active = 0;
    end
    else ips_raw_tvalid <= 0;
  end
end

//-----------------------------------------------------------------------------
// from the stack
int ips_n_arp_req = 0, ips_n_tcp = 0;
int ips_n_ping = 0, ips_n_pong = 0, ips_n_urx_sent = 0, ips_n_urx = 0, ips_n_utx_sent = 0, ips_n_utx = 0;
typedef struct { bit [15:0] seq; int len; bit [31:0] ip; } ips_exp_t;   // ip: the local address a ping went to
ips_exp_t ips_pong_exp[$], ips_urx_exp[$], ips_utx_exp[$];
ips_frame_t ips_txq[$];        // packets of the TOE for the test bench
ips_bytes_t ips_net_acc, ips_arp_acc, ips_urx_acc, ips_tx_cur;
bit [175:0] ips_urx_meta_q[$];
int ips_tx_pos = 0; bit ips_tx_active = 0;

// ARP request of the stack: the host with that address answers
task automatic ips_handle_arp(input ips_bytes_t f);
  ips_bytes_t r; bit [31:0] tip; bit [47:0] smac; int ifid;
  if (f.size() < 42 || ips_get_be(f, 12, 2) != 16'h0806) begin tb_error("IPSTACK: bad frame at the ARP output"); return; end
  ifid = ips_if_of(ips_get_be(f, 28, 4));
  smac = ips_get_be(f, 6, 6);
  if (ifid < 0 || smac != ips_if_mac(ifid) || ips_get_be(f, 22, 6) != smac)
    tb_error($sformatf("IPSTACK: ARP frame from %012h / %08h: not the address of one interface", smac, ips_get_be(f, 28, 4)));
  if (ips_get_be(f, 20, 2) != 1) return;
  ips_n_arp_req++;
  tip = ips_get_be(f, 38, 4);
  $display("[%0t] TB-INFO : IPSTACK: ARP request from %08h for %08h", $time, ips_get_be(f, 28, 4), tip);
  ips_push_be(r, smac, 6); ips_push_be(r, ips_peer_mac(tip), 6); ips_push_be(r, 16'h0806, 2);
  ips_push_be(r, 16'h0001, 2); ips_push_be(r, 16'h0800, 2); r.push_back(6); r.push_back(4); ips_push_be(r, 16'h0002, 2);
  ips_push_be(r, ips_peer_mac(tip), 6); ips_push_be(r, tip, 4);
  ips_push_be(r, smac, 6); ips_push_be(r, ips_get_be(f, 28, 4), 4);
  while (r.size() < 60) r.push_back(0);
  ips_rx_frame(r);
endtask

task automatic ips_handle_ip(input ips_bytes_t f);
  bit [31:0] sip, dip; bit [47:0] dmac; int ifid; ips_bytes_t e; bit same = 1; ips_exp_t x;
  if (f.size() < 34 || ips_get_be(f, 12, 2) != 16'h0800) begin tb_error("IPSTACK: bad frame from mac_ip_encode"); return; end
  sip = ips_get_be(f, 26, 4); dip = ips_get_be(f, 30, 4);
  ifid = ips_if_of(sip);
  // next hop: the destination in the subnet, else the gateway
  dmac = ((dip & IPS_MASK) == (IPS_GW & IPS_MASK)) ? ips_peer_mac(dip) : ips_peer_mac(IPS_GW);
  if (ifid < 0 || ips_get_be(f, 6, 6) != ips_if_mac(ifid) || ips_get_be(f, 0, 6) != dmac)
    tb_error($sformatf("IPSTACK: frame %012h -> %012h for packet %08h -> %08h, expected %012h -> %012h",
                       ips_get_be(f, 6, 6), ips_get_be(f, 0, 6), sip, dip, ifid < 0 ? 48'h0 : ips_if_mac(ifid), dmac));
  if (ips_csum(f, 14, f[14][3:0] * 4) != 0) tb_error($sformatf("IPSTACK: wrong IP header checksum, packet %08h -> %08h", sip, dip));
  case (f[23])
    8'd6: begin
      ips_frame_t fr;
      for (int i = 14; i < f.size(); i++) fr.b.push_back(f[i]);
      ips_txq.push_back(fr); ips_n_tcp++;
    end
    8'd1: begin
      if (ips_pong_exp.size() == 0) begin tb_error("IPSTACK: ICMP packet that was not expected"); return; end
      x = ips_pong_exp.pop_front();
      e = ips_echo(0, x.seq, x.len);
      if (f.size() != 34 + e.size()) same = 0; else foreach (e[i]) if (f[34 + i] != e[i]) same = 0;
      if (!same || sip != x.ip || dip != IPS_BG_IP)
        tb_error($sformatf("IPSTACK: echo reply %0d wrong (%0d bytes, %08h -> %08h)", x.seq, f.size(), sip, dip));
      ips_n_pong++;
    end
    8'd17: begin
      if (ips_utx_exp.size() == 0) begin tb_error("IPSTACK: UDP packet that was not expected"); return; end
      x = ips_utx_exp.pop_front();
      e = ips_payload(x.len, 8'(x.seq));
      if (f.size() != 42 + e.size()) same = 0; else foreach (e[i]) if (f[42 + i] != e[i]) same = 0;
      if (!same || sip != ips_if_ip(0) || dip != IPS_BG_IP || ips_get_be(f, 34, 2) != IPS_UDP_PORT ||
          ips_get_be(f, 36, 2) != x.seq || ips_get_be(f, 38, 2) != 8 + x.len)
        tb_error($sformatf("IPSTACK: UDP datagram %0d sent wrong (%0d bytes, %08h -> %08h)", x.seq, f.size(), sip, dip));
      ips_n_utx++;
    end
    default: tb_error($sformatf("IPSTACK: packet with protocol %0d", f[23]));
  endcase
endtask

always @(posedge ap_clk) begin
  if (!ap_rst_n) begin
    ips_net_acc.delete(); ips_arp_acc.delete(); ips_urx_acc.delete(); ips_urx_meta_q.delete();
  end
  else begin
    if (ips_net_tvalid) begin
      for (int i = 0; i < 8; i++) if (ips_net_tkeep[i]) ips_net_acc.push_back(ips_net_tdata[8*i +: 8]);
      if (ips_net_tlast) begin ips_handle_ip(ips_net_acc); ips_net_acc.delete(); end
    end
    if (ips_arp_tx_tvalid) begin
      for (int i = 0; i < 8; i++) if (ips_arp_tx_tkeep[i]) ips_arp_acc.push_back(ips_arp_tx_tdata[8*i +: 8]);
      if (ips_arp_tx_tlast) begin ips_handle_arp(ips_arp_acc); ips_arp_acc.delete(); end
    end
    if (ips_urx_meta_valid) ips_urx_meta_q.push_back(ips_urx_meta);
    if (ips_urx_tvalid) begin
      for (int i = 0; i < 8; i++) if (ips_urx_tkeep[i]) ips_urx_acc.push_back(ips_urx_tdata[8*i +: 8]);
      if (ips_urx_tlast) begin
        ips_exp_t x; bit same; bit [175:0] m; ips_bytes_t e;
        same = 1;
        if (ips_urx_exp.size() == 0 || ips_urx_meta_q.size() == 0) tb_error("IPSTACK: UDP datagram received that was not expected");
        else begin
          x = ips_urx_exp.pop_front(); m = ips_urx_meta_q.pop_front();
          e = ips_payload(x.len, 8'(x.seq));
          if (ips_urx_acc.size() != e.size()) same = 0; else foreach (e[i]) if (ips_urx_acc[i] != e[i]) same = 0;
          if (!same || m[31:0] != ip_to_le(IPS_BG_IP) || m[143:128] != x.seq || m[159:144] != IPS_UDP_PORT || m[175:160] != x.len + 8)
            tb_error($sformatf("IPSTACK: UDP datagram %0d received wrong (%0d bytes)", x.seq, ips_urx_acc.size()));
          ips_n_urx++;
        end
        ips_urx_acc.delete();
      end
    end
  end
end

// packets of the TOE to the monitor of the test bench
always @(posedge ap_clk) begin
  if (!ap_rst_n) begin
    ips_m_tvalid <= 0; ips_tx_active = 0; ips_txq.delete();
  end
  else if (!ips_m_tvalid || m_tcp_tready) begin
    if (!ips_tx_active && ips_txq.size() != 0) begin
      ips_frame_t fr; fr = ips_txq.pop_front(); ips_tx_cur = fr.b; ips_tx_pos = 0; ips_tx_active = 1;
    end
    if (ips_tx_active) begin
      bit [63:0] d; bit [7:0] k;
      d = 0; k = 0;
      for (int i = 0; i < 8; i++) if (ips_tx_pos + i < ips_tx_cur.size()) begin d[8*i +: 8] = ips_tx_cur[ips_tx_pos + i]; k[i] = 1; end
      ips_m_tdata <= d; ips_m_tkeep <= k; ips_m_tlast <= (ips_tx_pos + 8 >= ips_tx_cur.size()); ips_m_tvalid <= 1;
      ips_tx_pos += 8;
      if (ips_tx_pos >= ips_tx_cur.size()) ips_tx_active = 0;
    end
    else ips_m_tvalid <= 0;
  end
end

//-----------------------------------------------------------------------------
// background traffic: a ping, a datagram for the UDP application and a datagram from it
bit ips_bg_on = 1;
int ips_bg_count = 0, ips_bg_n = 0;
ips_frame_t ips_uappq[$];      // datagrams of the UDP application: {port (2 bytes), payload}
ips_bytes_t ips_ua_cur; int ips_ua_pos = 0; int ips_ua_state = 0;   // 0 idle, 1 meta, 2 data
initial if ($test$plusargs("NO_BG")) ips_bg_on = 0;

always @(posedge ap_clk) begin
  if (!ap_rst_n) begin
    // what was on its way is lost with the reset
    ips_bg_count = 0; ips_pong_exp.delete(); ips_urx_exp.delete(); ips_utx_exp.delete(); ips_uappq.delete();
  end
  else if (ips_bg_on) begin
    ips_bg_count++;
    if (ips_bg_count >= IPS_BG_PERIOD) begin
      ips_exp_t x; ips_bytes_t u; ips_frame_t fr;
      ips_bg_count = 0; ips_bg_n++;
      u.delete(); fr.b.delete();   // the variables of this block are static
      // ping
      x.seq = 16'(ips_bg_n); x.len = (ips_bg_n * 37) % 400; x.ip = TOE_IP;
      ips_rx_frame(ips_eth(ips_if_mac(ips_if_of(TOE_IP)), ips_peer_mac(IPS_BG_IP), ips_ip(IPS_BG_IP, TOE_IP, 8'd1, ips_echo(8, x.seq, x.len))));
      ips_pong_exp.push_back(x); ips_n_ping++;
      // datagram for the UDP application
      x.seq = 16'd20000 + 16'(ips_bg_n); x.len = (ips_bg_n * 53) % 500 + 1;
      ips_push_be(u, x.seq, 2); ips_push_be(u, IPS_UDP_PORT, 2); ips_push_be(u, 16'(8 + x.len), 2); ips_push_be(u, 16'h0, 2);
      for (int i = 0; i < x.len; i++) u.push_back(8'(x.seq + i));
      ips_rx_frame(ips_eth(ips_if_mac(ips_if_of(TOE_IP)), ips_peer_mac(IPS_BG_IP), ips_ip(IPS_BG_IP, TOE_IP, 8'd17, u)));
      ips_urx_exp.push_back(x); ips_n_urx_sent++;
      // datagram from the UDP application
      x.seq = 16'd30000 + 16'(ips_bg_n); x.len = (ips_bg_n * 29) % 500 + 1;
      ips_push_be(fr.b, x.seq, 2);
      for (int i = 0; i < x.len; i++) fr.b.push_back(8'(x.seq + i));
      ips_uappq.push_back(fr); ips_utx_exp.push_back(x); ips_n_utx_sent++;
    end
  end
end

// UDP application: meta data, then the payload
always @(posedge ap_clk) begin
  if (!ap_rst_n) begin
    ips_uapp_meta_valid <= 0; ips_uapp_tvalid <= 0; ips_ua_state = 0;
  end
  else begin
    case (ips_ua_state)
      0: if (ips_uappq.size() != 0) begin
        ips_frame_t fr; bit [175:0] m; bit [15:0] port, len;
        fr = ips_uappq.pop_front(); ips_ua_cur = fr.b;
        port = (16'(ips_ua_cur[0]) << 8) | 16'(ips_ua_cur[1]);
        len = ips_ua_cur.size() - 2;
        // the address of a datagram to send is in the upper 32 bit of the address field
        m = 0; m[127:96] = ip_to_le(IPS_BG_IP); m[143:128] = port; m[159:144] = IPS_UDP_PORT; m[175:160] = len;
        ips_uapp_meta <= m;
        ips_uapp_meta_valid <= 1; ips_ua_pos = 2; ips_ua_state = 1;
      end
      1: if (ips_uapp_meta_ready) begin ips_uapp_meta_valid <= 0; ips_ua_state = 2; end
      2: if (!ips_uapp_tvalid || ips_uapp_tready) begin
        if (ips_ua_pos >= ips_ua_cur.size()) begin ips_uapp_tvalid <= 0; ips_ua_state = 0; end
        else begin
          bit [63:0] d; bit [7:0] k;
          d = 0; k = 0;
          for (int i = 0; i < 8; i++) if (ips_ua_pos + i < ips_ua_cur.size()) begin d[8*i +: 8] = ips_ua_cur[ips_ua_pos + i]; k[i] = 1; end
          ips_uapp_tdata <= d; ips_uapp_tkeep <= k; ips_uapp_tlast <= (ips_ua_pos + 8 >= ips_ua_cur.size()); ips_uapp_tvalid <= 1;
          ips_ua_pos += 8;
        end
      end
    endcase
  end
end

// end of a test: the background traffic has to be complete
task automatic ipstack_final_check();
  ips_bg_on = 0;
  for (int i = 0; i < 20000 && (ips_pong_exp.size() != 0 || ips_urx_exp.size() != 0 || ips_utx_exp.size() != 0); i++) @(posedge ap_clk);
  $display("[%0t] TB-INFO : IPSTACK: %0d TOE packets out, %0d ARP requests, ping %0d/%0d, UDP rx %0d/%0d, UDP tx %0d/%0d", $time,
           ips_n_tcp, ips_n_arp_req, ips_n_pong, ips_n_ping, ips_n_urx, ips_n_urx_sent, ips_n_utx, ips_n_utx_sent);
  if (ips_pong_exp.size() != 0 || ips_urx_exp.size() != 0 || ips_utx_exp.size() != 0)
    tb_error($sformatf("IPSTACK: background traffic not complete: %0d echo replies, %0d UDP rx, %0d UDP tx missing",
                       ips_pong_exp.size(), ips_urx_exp.size(), ips_utx_exp.size()));
endtask
