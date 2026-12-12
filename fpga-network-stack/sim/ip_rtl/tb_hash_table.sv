// RTL test of hash_table_top (the session table of the TOE, outside the TOE).
// Fills the table past its number of places and checks, with a model in the test bench, that
//  - MAX_ENTRIES entries always fit (the table is sized for them),
//  - a refused insert changes nothing: every entry inserted before is still found,
//  - delete and insert keep working after refused inserts,
//  - regInsertFailureCount counts the refused inserts.
// KEY_W: 64 (one interface) or 66 (four interfaces, key with the interface number).
`timescale 1ns/1ps
module tb_hash_table;
  parameter int KEY_W = 64;
  parameter int MAX_ENTRIES = 1000;
  localparam int LQ_W = ((KEY_W + 32 + 7) / 8) * 8;
  localparam int UQ_W = ((32 + KEY_W + 16 + 32 + 7) / 8) * 8;
  localparam int LR_W = ((KEY_W + 16 + 1 + 32 + 7) / 8) * 8;
  localparam int UR_W = ((32 + KEY_W + 16 + 1 + 32 + 7) / 8) * 8;

  reg ap_clk = 0, ap_rst_n = 0;
  always #3.2 ap_clk = ~ap_clk;

  reg  [LQ_W-1:0] lq_tdata = '0; reg lq_tvalid = 0; wire lq_tready;
  reg  [UQ_W-1:0] uq_tdata = '0; reg uq_tvalid = 0; wire uq_tready;
  wire [LR_W-1:0] lr_tdata; wire lr_tvalid; reg lr_tready = 1;
  wire [UR_W-1:0] ur_tdata; wire ur_tvalid; reg ur_tready = 1;
  wire [15:0] fail_count;

  hash_table_top dut (
    .ap_clk(ap_clk), .ap_rst_n(ap_rst_n),
    .s_axis_lup_req_TDATA(lq_tdata), .s_axis_lup_req_TVALID(lq_tvalid), .s_axis_lup_req_TREADY(lq_tready),
    .s_axis_upd_req_TDATA(uq_tdata), .s_axis_upd_req_TVALID(uq_tvalid), .s_axis_upd_req_TREADY(uq_tready),
    .m_axis_lup_rsp_TDATA(lr_tdata), .m_axis_lup_rsp_TVALID(lr_tvalid), .m_axis_lup_rsp_TREADY(lr_tready),
    .m_axis_upd_rsp_TDATA(ur_tdata), .m_axis_upd_rsp_TVALID(ur_tvalid), .m_axis_upd_rsp_TREADY(ur_tready),
    .regInsertFailureCount(fail_count));

  typedef bit [KEY_W-1:0] key_t;
  bit [15:0] model [key_t];
  int errors = 0, refused = 0, inserted = 0;

  function automatic key_t rand_key();
    key_t k;
    k = {$urandom(), $urandom(), $urandom()};
    return k;
  endfunction

  task automatic update(input bit del, input key_t k, input bit [15:0] v, output bit ok);
    int n;
    uq_tdata <= '0;
    uq_tdata[31:0] <= del;
    uq_tdata[32 +: KEY_W] <= k;
    uq_tdata[32+KEY_W +: 16] <= v;
    uq_tvalid <= 1;
    do @(posedge ap_clk); while (!uq_tready);
    uq_tvalid <= 0;
    n = 0;
    do begin @(posedge ap_clk); n++; end while (!ur_tvalid && n < 2000);
    if (!ur_tvalid) begin $display("ERROR: no update response"); errors++; ok = 0; return; end
    ok = ur_tdata[32+KEY_W+16];
    if (ur_tdata[32 +: KEY_W] != k) begin $display("ERROR: update response for another key"); errors++; end
  endtask

  task automatic lookup(input key_t k, output bit hit, output bit [15:0] v);
    int n;
    lq_tdata <= '0;
    lq_tdata[KEY_W-1:0] <= k;
    lq_tvalid <= 1;
    do @(posedge ap_clk); while (!lq_tready);
    lq_tvalid <= 0;
    n = 0;
    do begin @(posedge ap_clk); n++; end while (!lr_tvalid && n < 2000);
    if (!lr_tvalid) begin $display("ERROR: no lookup response"); errors++; hit = 0; return; end
    hit = lr_tdata[KEY_W+16];
    v   = lr_tdata[KEY_W +: 16];
  endtask

  task automatic check_all(input string what);
    key_t k; bit hit; bit [15:0] v; int bad;
    bad = 0;
    if (model.first(k)) do begin
      lookup(k, hit, v);
      if (!hit || v != model[k]) bad++;
    end while (model.next(k));
    if (bad) begin $display("ERROR: %s: %0d of %0d entries not found or wrong", what, bad, model.num()); errors++; end
    else $display("ok: %s: all %0d entries found", what, model.num());
  endtask

  task automatic insert_many(input int n, input bit must_fit);
    key_t k; bit ok, hit; bit [15:0] v;
    for (int i = 0; i < n; i++) begin
      k = rand_key();
      if (model.exists(k)) continue;
      v = $urandom();
      update(0, k, v, ok);
      if (ok) begin model[k] = v; inserted++; end
      else begin
        refused++;
        if (must_fit) begin $display("ERROR: insert refused with %0d entries (table is for %0d)", model.num(), MAX_ENTRIES); errors++; end
        lookup(k, hit, v);
        if (hit) begin $display("ERROR: refused key is found"); errors++; end
      end
    end
  endtask

  initial begin
    key_t k; bit ok, hit; bit [15:0] v; int n, r0;
    repeat (10) @(posedge ap_clk);
    ap_rst_n <= 1;
    repeat (20) @(posedge ap_clk);
    // 1. MAX_ENTRIES entries fit
    n = 0;
    while (model.num() < MAX_ENTRIES && n < 2 * MAX_ENTRIES) begin insert_many(1, 1); n++; end
    check_all("filled to the configured number of entries");
    // 2. past the number of places: refused inserts change nothing
    insert_many(MAX_ENTRIES, 0);
    $display("info: %0d entries stored, %0d inserts refused", model.num(), refused);
    if (refused == 0) begin $display("ERROR: no insert was refused, the test does not reach a full table"); errors++; end
    check_all("after refused inserts");
    // 3. delete every second entry, insert again, three rounds
    for (int round = 0; round < 3; round++) begin
      n = 0;
      if (model.first(k)) do begin
        key_t d; d = k; ok = model.next(k);
        if (n[0]) begin
          bit dok;
          update(1, d, 0, dok);
          if (!dok) begin $display("ERROR: delete failed"); errors++; end
          lookup(d, hit, v);
          if (hit) begin $display("ERROR: deleted key is found"); errors++; end
          model.delete(d);
        end
        n++;
        if (!ok) break;
      end while (1);
      insert_many(MAX_ENTRIES, 0);
      check_all($sformatf("round %0d of delete and insert", round));
    end
    if (fail_count != refused[15:0]) begin $display("ERROR: regInsertFailureCount=%0d, refused=%0d", fail_count, refused); errors++; end
    $display("info: %0d inserts, %0d refused", inserted, refused);
    if (errors == 0) $display("RESULT: PASS"); else $display("RESULT: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin #2s; $display("RESULT: FAIL (timeout)"); $finish; end
endmodule
