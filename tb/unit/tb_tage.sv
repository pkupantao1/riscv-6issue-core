//==============================================================================
// tb_tage.sv - o6_tage / o6_ittage 单元 TB：表项被训练以后仍能查到，内容正确
//
// 每一轮随机取一个取指块 (PC + 折叠历史)，让一个表项走一遍 分配 -> 训练 -> 衰减，每步写完后重新预测并比较。
// 用训练口的 {有效, 有用位} 指定分配到哪张表、哪一路，8 张 TAGE 表 x 2 路和 4 张 ITTAGE 表都会用到。
// 检查 (与存储器实现无关)：
//   C1 TAGE 分配后：同一块、同一槽命中这一项，计数器 3 / 4，有用位 0
//   C2 TAGE 训练后：仍命中同表同路，计数器和有用位各走一步
//   C3 TAGE 有用位衰减后：仍命中，只有有用位减 1
//   C4 ITTAGE 分配 / 训练 / 清有用位后：仍命中同一表，目标、置信、有用位正确
// 存储器 o6_sram_sp 的 FPGA 实现只有字节写使能，要另跑一遍：VDEFS="+define+O6_FPGA"
//   +blocks=N (默认 4000)  +ntb_random_seed=S
//==============================================================================
`default_nettype none
module tb_tage;
  import o6_pkg::*;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  // ---- 预测口 (两个预测器共用)
  logic        f0 = 0, f1 = 0;
  logic [63:0] pc = '0;
  bp_fold_t    fold = '0;
  // ---- TAGE
  bp_slot_t [15:0]            p_slot;
  logic [BP_NT-1:0][1:0][2:0] p_uv;
  logic                       t_v = 0, t_tk = 0;
  logic [3:0]                 t_sl [2] = '{default: '0};
  bp_slot_t                   t_i  [2] = '{default: '0};
  logic [BP_NT-1:0][1:0][2:0] t_uv = '0;
  o6_tage u_tage (
    .clk_i(clk), .rst_ni(rst_n),
    .f0_rd_i(f0), .f0_sent_i(f0), .f0_pc_i(pc), .f0_fold_i(fold), .f1_move_i(f1), .f2_base_i('0),
    .f2_slot_o(p_slot), .f2_uv_o(p_uv),
    .tr_v_i(t_v), .tr_pc_i(pc), .tr_fold_i(fold), .tr_cv_i(2'b01), .tr_cslot_i(t_sl), .tr_cinfo_i(t_i),
    .tr_ctk_i({1'b0, t_tk}), .tr_uv_i(t_uv),
    .bist_start_i(1'b0), .bist_done_o(), .bist_fail_o());
  // ---- ITTAGE
  logic        p_v;
  logic [38:1] p_tgt;
  it_info_t    p_i;
  logic        i_v = 0, i_mis = 0;
  it_info_t    i_i = '0;
  logic [38:1] i_act = '0;
  o6_ittage u_ittage (
    .clk_i(clk), .rst_ni(rst_n),
    .f0_rd_i(f0), .f0_sent_i(f0), .f0_pc_i(pc), .f0_fold_i(fold), .f1_move_i(f1),
    .f2_v_o(p_v), .f2_tgt_o(p_tgt), .f2_info_o(p_i),
    .tr_v_i(i_v), .tr_pc_i(pc), .tr_fold_i(fold), .tr_info_i(i_i), .tr_act_i(i_act), .tr_mis_i(i_mis),
    .bist_start_i(1'b0), .bist_done_o(), .bist_fail_o());

  int errs = 0;
  function automatic void err(string s);
    errs++;
    if (errs <= 20) $display("[%0t] 错误：%s", $time, s);
  endfunction

  // 预测当前块：F0 读表，F2 结果留在 p_* 上
  task automatic predict();
    @(negedge clk); f0 = 1;
    @(negedge clk); f0 = 0; f1 = 1;
    @(negedge clk); f1 = 0;
  endtask
  // 训练一拍，等写队列排空。lfsr[0] = 0 时从提供者的下一张表开始分配 / 衰减，不跳表
  task automatic train(input bit tage, input bit ittage);
    @(negedge clk);
    while (u_tage.lfsr[0]) @(negedge clk);
    t_v = tage; i_v = ittage;
    @(negedge clk);
    t_v = 0; i_v = 0;
    repeat (6) @(negedge clk);
  endtask

  int n_alloc = 0, n_first = 0, n_train = 0, n_decay = 0;      // n_first：第一次训练后仍命中的项数
  task automatic tage_entry();
    int k, w, sl;
    logic tk;
    logic [2:0] ctr;
    logic [1:0] u;
    k = $urandom_range(BP_NT - 1); w = $urandom_range(1); sl = $urandom_range(15); tk = 1'($urandom);
    predict();
    if (p_slot[sl].phit) return;                             // 碰巧命中旧项 (标签相同)
    // 分配：槽 sl 没有提供者且误预测，只有表 k 的路 w (及更高的路) 可用
    t_sl[0] = 4'(sl); t_tk = tk;
    t_i[0] = '0; t_i[0].tdir = !tk;
    t_uv = {(2*BP_NT){3'b101}};
    for (int x = w; x < 2; x++) t_uv[k][x] = '0;
    train(1, 0); n_alloc++;
    ctr = tk ? 3'd4 : 3'd3; u = '0;
    for (int n = 0; n <= 6; n++) begin
      bp_slot_t r;
      predict();
      r = p_slot[sl];
      if (!r.phit || r.pt != 3'(k) || r.pw != 1'(w) || r.pctr != ctr || r.pu != u) begin
        err($sformatf("TAGE 表 %0d 路 %0d 槽 %0d 第 %0d 步：命中 %0d (表 %0d 路 %0d) 计数器 %0d 有用位 %0d，期望 %0d / %0d",
                      k, w, sl, n, r.phit, r.pt, r.pw, r.pctr, r.pu, ctr, u));
        return;
      end
      if (n == 1) n_first++;
      if (n == 6) return;
      t_i[0] = '0; t_uv = {(2*BP_NT){3'b101}};
      if (n >= 3 && u != 0) begin
        // 衰减：另一个槽误预测，各表都没有可用的项
        t_sl[0] = 4'(sl + 1); t_i[0].tdir = !t_tk; t_uv[k][w] = {1'b1, u};
        u = u - 2'd1; n_decay++;
      end else begin
        // 训练提供者 (预测正确，不分配)；替补方向随机
        t_tk = $urandom_range(3) != 0 ? tk : !tk;
        t_i[0] = r; t_i[0].tdir = t_tk; t_i[0].adir = 1'($urandom); t_sl[0] = 4'(sl);
        if (ctr[2] != t_i[0].adir) begin
          if (ctr[2] == t_tk) begin if (u != 2'd3) u = u + 2'd1; end
          else if (u != 2'd0) u = u - 2'd1;
        end
        if (t_tk) begin if (ctr != 3'd7) ctr = ctr + 3'd1; end
        else if (ctr != 3'd0) ctr = ctr - 3'd1;
        n_train++;
      end
      train(1, 0);
    end
  endtask

  int j_alloc = 0, j_first = 0, j_train = 0;
  task automatic ittage_entry();
    int k;
    logic [38:1] tgt;
    logic [1:0]  ctr;
    logic        u;
    k = $urandom_range(IT_NT - 1);
    tgt = 38'({$urandom, $urandom});
    predict();
    if (p_i.phit) return;
    i_i = '0; i_i.uv = '1; i_i.uv[k] = '0; i_act = tgt; i_mis = 1;
    train(0, 1); j_alloc++;
    ctr = '0; u = 1'b0;
    for (int n = 0; n <= 6; n++) begin
      predict();
      if (!p_i.phit || p_i.pt != 2'(k) || p_i.ptgt != tgt || p_i.pctr != ctr || p_i.pu != u) begin
        err($sformatf("ITTAGE 表 %0d 第 %0d 步：命中 %0d (表 %0d) 目标 %h 置信 %0d 有用位 %0d，期望 %h / %0d / %0d",
                      k, n, p_i.phit, p_i.pt, p_i.ptgt, p_i.pctr, p_i.pu, tgt, ctr, u));
        return;
      end
      if (n == 1) j_first++;
      if (n == 6) return;
      i_i = p_i; i_i.uv = '1; i_act = tgt; i_mis = 0;
      if (n >= 1 && $urandom_range(3) == 0) begin              // 清有用位：没有提供者，各表都没有可用的项
        i_i.phit = 1'b0; i_mis = 1; u = 1'b0;
      end else if (n >= 1 && $urandom_range(2) == 0) begin     // 目标错
        i_act = tgt ^ 38'd1; i_mis = 1;
        if (ctr != 0) ctr = ctr - 2'd1; else begin ctr = 2'd1; tgt = i_act; end
      end else begin                                           // 目标对
        if (ctr != 2'd3) ctr = ctr + 2'd1;
        u = 1'b1;
      end
      train(0, 1); j_train++;
    end
  endtask

  initial begin
    int nb;
    if (!$value$plusargs("blocks=%d", nb)) nb = 4000;
    repeat (5) @(negedge clk);
    rst_n = 1;
    repeat ((1 << BP_LG) + 10) @(negedge clk);                 // 上电清零
    for (int b = 0; b < nb; b++) begin
      pc = {25'd0, 34'({$urandom, $urandom}), 5'd0};
      for (int t = 0; t < BP_NT; t++) begin
        fold.fi[t] = BP_LG'($urandom); fold.g1[t] = BP_TW'($urandom); fold.g2[t] = (BP_TW-1)'($urandom);
      end
      tage_entry();
      ittage_entry();
    end
    $display("TAGE：分配 %0d 项，第一次训练后仍正确 %0d 项；训练 %0d 次，衰减 %0d 次", n_alloc, n_first, n_train, n_decay);
    $display("ITTAGE：分配 %0d 项，第一次训练后仍正确 %0d 项；训练 %0d 次", j_alloc, j_first, j_train);
    if (errs == 0) $display("=== UNIT PASS ===");
    else           $display("=== UNIT FAIL === %0d 处错误", errs);
    $finish;
  end
endmodule
`default_nettype wire
