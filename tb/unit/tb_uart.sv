//==============================================================================
// tb_uart.sv - o6_uart 单元 TB：从引脚一侧核对收发的字符
//
// 仿真里 o6_uart 用 $write 直接打印总线上写的字符，看不出引脚上发的是什么，所以这里按波特率采样 tx。
//   T1 发送：随机选择写 THR 的时机 (LSR.TEMT 后 / LSR.THRE 后 / 连续写多个)，写之间随机停顿；
//      tx 上的字符必须与写入的相同，不多不少
//   T2 接收：rx 上连续发带序号的字符，随机停顿；读出的必须按序，不丢不重
//   T3 清接收 FIFO (FCR[1])：写 FCR 的时刻逐拍扫过一个字符，之后收到的字符仍要读对
//   每项用分频 1、2、3、27 各跑一遍 (T3 只用 1)
//   +chars=N (T1、T2 每个分频 N 个字符，分频 27 为 N/10；默认 300)  +ntb_random_seed=S
//==============================================================================
`default_nettype none
module tb_uart;
  logic clk = 0, rst_n = 0;
  always #1 clk = ~clk;

  logic        req = 0, we = 0, ack, irq, rx = 1, tx;
  logic [11:0] addr = '0;
  logic [63:0] wdata = '0, rdata;
  logic [7:0]  wmask = '0;

  o6_uart dut (.clk_i(clk), .rst_ni(rst_n), .req_i(req), .we_i(we), .addr_i(addr), .wdata_i(wdata), .wmask_i(wmask),
               .ack_o(ack), .rdata_o(rdata), .irq_o(irq), .rx_i(rx), .tx_o(tx));

  localparam logic [2:0] RBR = 0, THR = 0, DLL = 0, DLM = 1, FCR = 2, LCR = 3, LSR = 5;
  int div = 1, nchars = 300, errs = 0;
  int divs [4] = '{1, 2, 3, 27};

  // ---- 寄存器口 (下降沿驱动，ack 后撤销请求)
  task automatic wr(input logic [2:0] a, input logic [7:0] d);
    @(negedge clk); req = 1; we = 1; addr = 12'(a); wdata = {8{d}}; wmask = 8'd1 << a;
    do @(negedge clk); while (!ack);
    req = 0; we = 0;
  endtask
  task automatic rd(input logic [2:0] a, output logic [7:0] d);
    @(negedge clk); req = 1; we = 0; addr = 12'(a); wmask = '0;
    do @(negedge clk); while (!ack);
    d = rdata[8*a +: 8]; req = 0;
  endtask
  task automatic setup(input int d);
    rst_n = 0; repeat (3) @(negedge clk); rst_n = 1; div = d;
    wr(LCR, 8'h83); wr(DLL, 8'(d)); wr(DLM, 8'(d >> 8)); wr(LCR, 8'h03);
  endtask

  // ---- 引脚：每位 16 * div 拍；tx 在位中点采样，rx 整位驱动
  logic [7:0] txq [$];                      // 写进 THR、还没在 tx 上看到的字符
  int ntx = 0;
  initial forever begin
    logic [7:0] c;
    @(negedge clk);
    if (rst_n && !tx) begin
      repeat (8 * div) @(negedge clk);
      for (int i = 0; i < 8; i++) begin repeat (16 * div) @(negedge clk); c[i] = tx; end
      repeat (16 * div) @(negedge clk);     // 停止位
      ntx++;
      if (txq.size() == 0) begin errs++; $display("错误：tx 上多出字符 %h", c); end
      else begin
        if (c != txq[0] || !tx) begin
          errs++; if (errs < 10) $display("错误：tx 上第 %0d 个字符是 %h，写入的是 %h", ntx, c, txq[0]);
        end
        void'(txq.pop_front());
      end
    end
  end
  task automatic send(input logic [7:0] c);
    rx = 0; repeat (16 * div) @(negedge clk);
    for (int i = 0; i < 8; i++) begin rx = c[i]; repeat (16 * div) @(negedge clk); end
    rx = 1; repeat (16 * div) @(negedge clk);
  endtask

  // ---- 软件一侧
  task automatic wait_lsr(input logic [7:0] m);
    logic [7:0] s;
    do rd(LSR, s); while ((s & m) != m);
  endtask
  task automatic put(input logic [7:0] c); txq.push_back(c); wr(THR, c); endtask
  task automatic get(output logic [7:0] c); wait_lsr(8'h01); rd(RBR, c); endtask

  function automatic int nch(input int d); return d > 3 ? nchars / 10 : nchars; endfunction

  initial begin
    logic [7:0] c, s;
    int n, e0, nrx;
    void'($value$plusargs("chars=%d", nchars));

    // T1
    foreach (divs[j]) begin
      setup(divs[j]); n = 0;
      while (n < nch(divs[j])) begin
        case ($urandom_range(0, 2))
          0: begin wait_lsr(8'h60); put(8'($urandom)); n++; end
          1: begin wait_lsr(8'h20); put(8'($urandom)); n++; end
          default: begin wait_lsr(8'h20); for (int i = $urandom_range(1, 16); i > 0; i--) begin put(8'($urandom)); n++; end end
        endcase
        if ($urandom_range(0, 3) == 0) repeat ($urandom_range(0, 400 * div)) @(negedge clk);
      end
      wait_lsr(8'h60); repeat (32 * div) @(negedge clk);
      if (txq.size() != 0) begin errs++; $display("错误：%0d 个字符没有出现在 tx 上", txq.size()); txq.delete(); end
    end
    $display("T1：发送 %0d 个字符，错误 %0d", ntx, errs);

    // T2
    e0 = errs; nrx = 0;
    foreach (divs[j]) begin
      setup(divs[j]);
      fork
        for (int i = 0; i < nch(divs[j]); i++) begin
          send(8'(i));
          if ($urandom_range(0, 3) == 0) repeat ($urandom_range(0, 400 * div)) @(negedge clk);
        end
        for (int i = 0; i < nch(divs[j]); i++) begin
          get(c); nrx++;
          if (c != 8'(i)) begin errs++; if (errs < 10) $display("错误：收到的第 %0d 个字符读出 %h，应为 %h", i, c, 8'(i)); end
        end
      join
    end
    $display("T2：接收 %0d 个字符，错误 %0d", nrx, errs - e0);

    // T3：第 k 拍清接收 FIFO。正在收的字符可留可丢，之后的 3 个必须读对
    e0 = errs;
    for (int k = 0; k < 170; k++) begin
      setup(1);
      for (int i = 0; i < 3; i++) begin send(8'h61 + 8'(i)); get(c); end
      fork
        send(8'h7A);
        begin repeat (k) @(negedge clk); wr(FCR, 8'h03); end
      join
      repeat (20) @(negedge clk);
      rd(LSR, s);
      while (s[0]) begin rd(RBR, c); rd(LSR, s); end
      for (int i = 0; i < 3; i++) begin
        send(8'h41 + 8'(i)); get(c);
        if (c != 8'h41 + 8'(i)) begin
          errs++; if (errs - e0 < 10) $display("错误：第 %0d 拍清接收 FIFO 后，发 %h 读出 %h", k, 8'h41 + 8'(i), c);
        end
      end
    end
    $display("T3：清接收 FIFO 170 次，错误 %0d", errs - e0);

    if (errs == 0) $display("=== UNIT PASS ===");
    else           $display("=== UNIT FAIL ===  错误 %0d", errs);
    $finish;
  end
endmodule
