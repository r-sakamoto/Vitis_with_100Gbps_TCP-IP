// RTL test of ethernet_frame_padding (64 bit): frames shorter than 60 bytes are padded with
// zeros to 60 bytes, all other frames pass unchanged. Lengths around 256 words are included:
// the word counter of the core must not wrap (frames of 2041 to 2112 bytes were padded).
`timescale 1ns/1ps
module tb_eth_padding;
  reg ap_clk = 0, ap_rst_n = 0;
  always #3.2 ap_clk = ~ap_clk;
  reg  [127:0] s_tdata = '0; reg s_tvalid = 0; wire s_tready;
  wire [127:0] m_tdata; wire m_tvalid; reg m_tready = 1;

  ethernet_frame_padding dut (.ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_TDATA(s_tdata), .s_axis_TVALID(s_tvalid), .s_axis_TREADY(s_tready),
    .m_axis_TDATA(m_tdata), .m_axis_TVALID(m_tvalid), .m_axis_TREADY(m_tready));

  typedef byte unsigned bytes_t[$];
  bytes_t out_q[$];
  bytes_t cur;
  int errors = 0, frames = 0;

  always @(posedge ap_clk) begin
    m_tready <= ($urandom_range(0, 7) != 0);
    if (ap_rst_n && m_tvalid && m_tready) begin
      for (int i = 0; i < 8; i++) if (m_tdata[64+i]) cur.push_back(m_tdata[8*i +: 8]);
      if (m_tdata[72]) begin out_q.push_back(cur); cur = {}; end
    end
  end

  task automatic send(input int len, input bit gaps);
    bytes_t f, exp, got; int n, nb;
    for (int i = 0; i < len; i++) f.push_back($urandom());
    nb = (len + 7) / 8;
    for (int b = 0; b < nb; b++) begin
      s_tdata <= '0;
      for (int i = 0; i < 8; i++) if (b*8+i < len) begin
        s_tdata[8*i +: 8] <= f[b*8+i];
        s_tdata[64+i] <= 1'b1;
      end
      s_tdata[72] <= (b == nb-1);
      s_tvalid <= 1;
      do @(posedge ap_clk); while (!s_tready);
      if (gaps && $urandom_range(0, 3) == 0) begin s_tvalid <= 0; repeat ($urandom_range(1, 3)) @(posedge ap_clk); end
    end
    s_tvalid <= 0;
    n = 0;
    while (out_q.size() == 0 && n < 5000) begin @(posedge ap_clk); n++; end
    frames++;
    if (out_q.size() == 0) begin $display("ERROR: no frame out for %0d bytes", len); errors++; return; end
    got = out_q.pop_front();
    exp = f;
    while (exp.size() < 60) exp.push_back(8'h00);
    if (got.size() != exp.size()) begin
      $display("ERROR: %0d bytes in, %0d bytes out, expected %0d", len, got.size(), exp.size()); errors++;
    end else begin
      for (int i = 0; i < exp.size(); i++) if (got[i] != exp[i]) begin
        $display("ERROR: %0d bytes in: byte %0d differs", len, i); errors++; break;
      end
    end
  endtask

  initial begin
    repeat (10) @(posedge ap_clk);
    ap_rst_n <= 1;
    repeat (10) @(posedge ap_clk);
    for (int len = 1; len <= 130; len++) send(len, len[0]);
    for (int len = 1500; len <= 1518; len++) send(len, 0);
    for (int len = 2030; len <= 2125; len++) send(len, len[1]);   // 254 to 266 words
    for (int len = 4080; len <= 4180; len += 3) send(len, 0);    // 510 to 523 words
    send(9000, 1); send(42, 0); send(60, 0); send(9018, 0); send(1, 0);
    repeat (50) @(posedge ap_clk);
    if (out_q.size() != 0 || cur.size() != 0) begin $display("ERROR: extra output"); errors++; end
    $display("info: %0d frames", frames);
    if (errors == 0) $display("RESULT: PASS"); else $display("RESULT: FAIL (%0d errors)", errors);
    $finish;
  end
  initial begin #1s; $display("RESULT: FAIL (timeout)"); $finish; end
endmodule
