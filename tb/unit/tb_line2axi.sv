//==============================================================================
// tb_line2axi.sv - o6_line2axi / o6_axi_arb2 单元 TB：AXI4 从机按各种次序接收写地址和写数据
//
// 两个环境：u1 = 一个 o6_line2axi 直连从机 (多个写在途)；u2 = 两个 o6_line2axi 经 o6_axi_arb2 接从机。
// 从机每个写随机选一种次序 (+order=N 固定一种)，AXI4 都允许：
//   0 先地址  1 有 WVALID 才收地址  2 收完数据才收地址  3 地址与第一拍数据同拍  4 随机
// 写到 B 握手时才生效，读在 AR 握手时取数：越过在途写的同一行读会读到旧数据。
// 各主口的上游随机复位 (系统复位，1~31 拍)，从机和仲裁不复位：已接收的写要做完，复位前的读不再回响应。
// 检查 (与实现无关)：
//   C1 读回的行 == 读请求被接受时该行最后一次写的数据
//   C2 AW / W 握手之前 VALID 不撤、内容不变；WLAST 在第 8 拍
//   C3 1000 拍内有进展 (不卡死)
//   C4 AR 握手之前 VALID 不撤、地址不变
//   +cycles=N (默认 200000)  +order=N  +ntb_random_seed=S
//==============================================================================
`default_nettype none
module l2a_env
  import o6_pkg::*;
#(parameter int NM = 2) (input wire clk, input wire rst_n, input int order, output int errs, output int n_wr, output int n_rd, output int n_cut);
  localparam int IDW = 4, NL = 8, NBT = CL_B / 16;     // 每个主口 NL 行，互不重叠

  logic               req_v [NM], req_rdy [NM], req_we [NM], rsp_v [NM], rsp_rdy [NM];
  logic [PA_W-1:CL_O] req_a [NM];
  logic [CL_W-1:0]    req_d [NM], rsp_d [NM];
  logic [3:0]         req_id [NM], rsp_id [NM];
  // 主口
  logic [IDW-1:0]  awid [NM], bid [NM], arid [NM], rid [NM];
  logic [PA_W-1:0] awaddr [NM], araddr [NM];
  logic [7:0]      awlen [NM], arlen [NM];
  logic [2:0]      awsize [NM], arsize [NM];
  logic [1:0]      awburst [NM], arburst [NM], bresp [NM], rresp [NM];
  logic [127:0]    wdata [NM], rdata [NM];
  logic [15:0]     wstrb [NM];
  logic            awvalid [NM], awready [NM], wlast [NM], wvalid [NM], wready [NM], bvalid [NM], bready [NM];
  logic            arvalid [NM], arready [NM], rlast [NM], rvalid [NM], rready [NM];
  // 从口
  logic [IDW-1:0]  d_awid, d_arid, d_rid;
  logic [PA_W-1:0] d_awaddr, d_araddr;
  logic [7:0]      d_awlen, d_arlen;
  logic [2:0]      d_awsize, d_arsize;
  logic [1:0]      d_awburst, d_arburst;
  logic [127:0]    d_wdata, d_rdata;
  logic [15:0]     d_wstrb;
  logic            d_awvalid, d_awready = 0, d_wlast, d_wvalid, d_wready = 0, d_bvalid = 0, d_bready;
  logic            d_arvalid, d_arready = 0, d_rlast, d_rvalid = 0, d_rready;

  int cyc = 0, last = 0;
  function automatic logic [CL_W-1:0] init(input int l); return {(CL_W/32){32'h9E37_79B9 * 32'(l + 1)}}; endfunction
  function automatic bit rnd(); return $urandom_range(3) != 0; endfunction
  function automatic void bad(input string s);
    if (errs < 5) $display("错误 (NM=%0d) @%0d：%s", NM, cyc, s);
    errs++;
  endfunction
  initial begin errs = 0; n_wr = 0; n_rd = 0; n_cut = 0; end

  //---------------- 上游：随机读写请求 + 参考模型
  for (genvar m = 0; m < NM; m++) begin : g_m
    int  fl = 0;                     // 复位剩余拍数
    wire flush = fl > 0;
    o6_line2axi #(.IDW(IDW)) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush),
      .req_valid_i(req_v[m]), .req_ready_o(req_rdy[m]), .req_we_i(req_we[m]), .req_addr_i(req_a[m]), .req_data_i(req_d[m]),
      .req_id_i(req_id[m]), .resp_valid_o(rsp_v[m]), .resp_ready_i(rsp_rdy[m]), .resp_id_o(rsp_id[m]), .resp_data_o(rsp_d[m]),
      .m_awid(awid[m]), .m_awaddr(awaddr[m]), .m_awlen(awlen[m]), .m_awsize(awsize[m]), .m_awburst(awburst[m]),
      .m_awvalid(awvalid[m]), .m_awready(awready[m]),
      .m_wdata(wdata[m]), .m_wstrb(wstrb[m]), .m_wlast(wlast[m]), .m_wvalid(wvalid[m]), .m_wready(wready[m]),
      .m_bid(bid[m]), .m_bresp(bresp[m]), .m_bvalid(bvalid[m]), .m_bready(bready[m]),
      .m_arid(arid[m]), .m_araddr(araddr[m]), .m_arlen(arlen[m]), .m_arsize(arsize[m]), .m_arburst(arburst[m]),
      .m_arvalid(arvalid[m]), .m_arready(arready[m]),
      .m_rid(rid[m]), .m_rdata(rdata[m]), .m_rresp(rresp[m]), .m_rlast(rlast[m]), .m_rvalid(rvalid[m]), .m_rready(rready[m]));

    logic [CL_W-1:0] ref_l [NL];
    logic [CL_W-1:0] exp_d [16];
    logic [15:0]     busy = '0;
    initial begin
      req_v[m] = 0; req_we[m] = 0; req_a[m] = '0; req_d[m] = '0; req_id[m] = 0; rsp_rdy[m] = 0;
      for (int l = 0; l < NL; l++) ref_l[l] = init(m * NL + l);
    end
    always @(negedge clk) if (rst_n) begin
      if (fl > 0) fl--;
      else if ($urandom_range(199) == 0) begin
        fl = 1 + $urandom_range(30);
        if (awvalid[m] || wvalid[m]) n_cut++;          // 写还没发完
      end
      if (fl > 0) begin req_v[m] = 0; busy = '0; end
      else if (!req_v[m] && rnd()) begin
        req_id[m] = 4'($urandom); req_we[m] = 1'($urandom);
        req_v[m]  = req_we[m] || !busy[req_id[m]];
        req_a[m]  = (PA_W-CL_O)'(m * NL + $urandom_range(NL - 1));
        for (int i = 0; i < CL_W / 32; i++) req_d[m][32*i +: 32] = $urandom;
      end
      rsp_rdy[m] = !(req_v[m] && req_we[m]) && rnd();   // 有写待发时拒收响应 (与 D$ / L2 相同)
    end
    always @(posedge clk) if (rst_n && !flush) begin
      if (rsp_v[m] && rsp_rdy[m]) begin
        if (!busy[rsp_id[m]]) bad("多余的响应");
        else if (rsp_d[m] !== exp_d[rsp_id[m]]) bad("读到旧数据");
        busy[rsp_id[m]] = 1'b0; n_rd++; last = cyc;
      end
      if (req_v[m] && req_rdy[m]) begin
        if (req_we[m]) begin ref_l[req_a[m][CL_O +: 3]] = req_d[m]; n_wr++; end
        else begin exp_d[req_id[m]] = ref_l[req_a[m][CL_O +: 3]]; busy[req_id[m]] = 1'b1; end
        req_v[m] <= 1'b0; last = cyc;
      end
    end
  end

  if (NM == 2) begin : g_arb
    o6_axi_arb2 #(.AW(PA_W), .IDW(IDW)) dut (
      .clk_i(clk), .rst_ni(rst_n),
      .s_awid(awid), .s_awaddr(awaddr), .s_awlen(awlen), .s_awsize(awsize), .s_awburst(awburst), .s_awvalid(awvalid), .s_awready(awready),
      .s_wdata(wdata), .s_wstrb(wstrb), .s_wlast(wlast), .s_wvalid(wvalid), .s_wready(wready),
      .s_bid(bid), .s_bresp(bresp), .s_bvalid(bvalid), .s_bready(bready),
      .s_arid(arid), .s_araddr(araddr), .s_arlen(arlen), .s_arsize(arsize), .s_arburst(arburst), .s_arvalid(arvalid), .s_arready(arready),
      .s_rid(rid), .s_rdata(rdata), .s_rresp(rresp), .s_rlast(rlast), .s_rvalid(rvalid), .s_rready(rready),
      .m_awid(d_awid), .m_awaddr(d_awaddr), .m_awlen(d_awlen), .m_awsize(d_awsize), .m_awburst(d_awburst), .m_awvalid(d_awvalid), .m_awready(d_awready),
      .m_wdata(d_wdata), .m_wstrb(d_wstrb), .m_wlast(d_wlast), .m_wvalid(d_wvalid), .m_wready(d_wready),
      .m_bid('0), .m_bresp('0), .m_bvalid(d_bvalid), .m_bready(d_bready),
      .m_arid(d_arid), .m_araddr(d_araddr), .m_arlen(d_arlen), .m_arsize(d_arsize), .m_arburst(d_arburst), .m_arvalid(d_arvalid), .m_arready(d_arready),
      .m_rid(d_rid), .m_rdata(d_rdata), .m_rresp('0), .m_rlast(d_rlast), .m_rvalid(d_rvalid), .m_rready(d_rready));
  end else begin : g_dir
    assign d_awid = awid[0]; assign d_awaddr = awaddr[0]; assign d_awlen = awlen[0]; assign d_awsize = awsize[0];
    assign d_awburst = awburst[0]; assign d_awvalid = awvalid[0]; assign awready[0] = d_awready;
    assign d_wdata = wdata[0]; assign d_wstrb = wstrb[0]; assign d_wlast = wlast[0]; assign d_wvalid = wvalid[0]; assign wready[0] = d_wready;
    assign bid[0] = '0; assign bresp[0] = '0; assign bvalid[0] = d_bvalid; assign d_bready = bready[0];
    assign d_arid = arid[0]; assign d_araddr = araddr[0]; assign d_arlen = arlen[0]; assign d_arsize = arsize[0];
    assign d_arburst = arburst[0]; assign d_arvalid = arvalid[0]; assign arready[0] = d_arready;
    assign rid[0] = d_rid; assign rdata[0] = d_rdata; assign rresp[0] = '0; assign rlast[0] = d_rlast; assign rvalid[0] = d_rvalid;
    assign d_rready = rready[0];
  end

  //---------------- 从机
  typedef struct { int l; logic [CL_W-1:0] d; int due; } wr_t;
  typedef struct { logic [IDW-1:0] id; logic [CL_W-1:0] d; int due; } rd_t;
  logic [CL_W-1:0] mem [NM*NL];
  int              aw_q [$];                // 已收地址、数据没收完的写
  logic [CL_W-1:0] w_q [$];                 // 已收完数据、地址还没收的写
  wr_t             b_q [$];                 // 等 B 的写
  rd_t             r_q [$], r_cur;
  logic [CL_W-1:0] w_buf;
  int              w_beat = 0, r_beat = 0, owe = 0, ord = 0;   // owe = 已收地址的写 - 已收完数据的写
  logic            aw_w = 0, w_w = 0, ar_w = 0;   // 上一拍 VALID && !READY
  logic [PA_W-1:0] aw_p, ar_p;
  logic [128:0]    w_p;
  initial for (int l = 0; l < NM * NL; l++) mem[l] = init(l);
  assign d_rid   = r_cur.id;
  assign d_rdata = r_cur.d[128*r_beat +: 128];
  assign d_rlast = (r_beat == NBT - 1);

  always @(negedge clk) if (rst_n) begin
    d_arready = rnd() && r_q.size() < 8;
    d_awready = rnd(); d_wready = rnd();
    case (ord)
      0: begin d_awready &= owe == 0; d_wready &= owe > 0; end
      1: begin d_awready &= owe == 0 && d_wvalid; d_wready &= owe > 0; end
      2: begin d_awready &= owe < 0; d_wready &= owe == 0; end
      3: begin d_awready &= owe == 0 && d_awvalid && d_wvalid; if (owe == 0) d_wready = d_awready; end
      default: begin d_awready &= owe <= 0; d_wready &= owe >= 0; end
    endcase
  end
  always @(posedge clk) if (rst_n) begin
    logic awf, wf;
    int   k;
    cyc++;
    awf = d_awvalid && d_awready; wf = d_wvalid && d_wready;
    if (aw_w && !(d_awvalid && d_awaddr == aw_p)) bad("AW 在握手之前变了");
    if (w_w && !(d_wvalid && {d_wlast, d_wdata} == w_p)) bad("W 在握手之前变了");
    if (ar_w && !(d_arvalid && d_araddr == ar_p)) bad("AR 在握手之前变了");
    aw_w = d_awvalid && !awf; aw_p = d_awaddr;
    ar_w = d_arvalid && !d_arready; ar_p = d_araddr;
    w_w  = d_wvalid && !wf;   w_p = {d_wlast, d_wdata};
    if (awf) begin
      if (d_awlen != 8'(NBT - 1) || d_awsize != 3'd4 || d_awburst != 2'b01) bad("AW 属性不对");
      aw_q.push_back(int'(d_awaddr[PA_W-1:CL_O])); owe++;
    end
    if (wf) begin
      if (d_wlast != (w_beat == NBT - 1) || d_wstrb != '1) bad("WLAST / WSTRB 不对");
      w_buf[128*w_beat +: 128] = d_wdata;
      w_beat = d_wlast ? 0 : w_beat + 1;
      if (d_wlast) begin w_q.push_back(w_buf); owe--; end
    end
    if ((awf || wf) && owe == 0 && w_beat == 0) ord = (order >= 0) ? order : $urandom_range(4);   // 下一个写的次序
    // 写响应：按地址次序；B 握手时写才生效
    if (d_bvalid && d_bready) begin
      mem[b_q[0].l] = b_q[0].d; void'(b_q.pop_front()); d_bvalid <= 1'b0;
    end else if (!d_bvalid && b_q.size() > 0 && b_q[0].due <= cyc) d_bvalid <= 1'b1;
    if (aw_q.size() > 0 && w_q.size() > 0)
      b_q.push_back('{l: aw_q.pop_front(), d: w_q.pop_front(), due: cyc + $urandom_range(20)});
    // 读：到期的突发随机挑一个先回，突发不交织
    if (d_arvalid && d_arready)
      r_q.push_back('{id: d_arid, d: mem[int'(d_araddr[PA_W-1:CL_O])], due: cyc + $urandom_range(30)});
    if (d_rvalid && d_rready && !d_rlast) r_beat <= r_beat + 1;
    else if (!d_rvalid || d_rready) begin
      k = -1;
      foreach (r_q[i]) if (r_q[i].due <= cyc && (k < 0 || $urandom_range(1) == 0)) k = i;
      d_rvalid <= (k >= 0); r_beat <= 0;
      if (k >= 0) begin r_cur <= r_q[k]; r_q.delete(k); end
    end
    if (cyc - last > 1000) begin bad("1000 拍没有进展 (卡死)"); last = cyc; end
  end
endmodule

module tb_line2axi;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  int cycles = 200000, order = -1, e1, e2, w1, w2, r1, r2, c1, c2;
  l2a_env #(.NM(1)) u1 (.clk, .rst_n, .order, .errs(e1), .n_wr(w1), .n_rd(r1), .n_cut(c1));
  l2a_env #(.NM(2)) u2 (.clk, .rst_n, .order, .errs(e2), .n_wr(w2), .n_rd(r2), .n_cut(c2));
  initial begin
    void'($value$plusargs("cycles=%d", cycles)); void'($value$plusargs("order=%d", order));
    repeat (5) @(posedge clk);
    rst_n = 1;
    for (int i = 0; i < cycles && (e1 == 0 || e2 == 0); i++) @(posedge clk);
    if (e1 + e2 == 0 && w1 > 0 && w2 > 0 && r1 > 0 && r2 > 0 && c1 > 0 && c2 > 0)
      $display("=== UNIT PASS ===  直连：写 %0d 读 %0d 写中复位 %0d  经仲裁：写 %0d 读 %0d 写中复位 %0d", w1, r1, c1, w2, r2, c2);
    else
      $display("=== UNIT FAIL ===  错误 %0d (直连) %0d (经仲裁)", e1, e2);
    $finish;
  end
endmodule
