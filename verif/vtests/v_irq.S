# v_irq.S - 中断不能被一串异步向量 load (vel) 一直挡住：有中断待响应时停止提交，访存队列里的 load 做完就进中断
#   U 态循环执行 N 条 vlseg2e64 (提交比访存引擎快，队列一直不空)，定时器 (Sstc) 在循环里到期
#   处理程序检查循环还没做完 (s1 != 0)。通过：tohost = 1；中断等到循环做完才进：tohost = 3
    .equ  N, 100
    .option norvc
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, 3 << 11               # mstatus.MPP = U
    csrc  mstatus, t0
    li    t0, (1 << 9) | (1 << 13)  # mstatus.VS / FS = Initial
    csrs  mstatus, t0
    li    t0, -1                    # PMP 项 0：全地址 RWX
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    li    t0, 1
    slli  t0, t0, 63
    csrs  0x30a, t0                 # menvcfg.STCE
    li    t0, 1 << 5
    csrs  mie, t0                   # STIE
    la    t0, user
    csrw  mepc, t0
    vsetvli t0, x0, e64, m1, ta, ma
    la    a0, src
    li    s1, N
    csrr  t0, time
    addi  t0, t0, 20                # 160 拍后到期
    csrw  0x14d, t0                 # stimecmp
    mret

    .align 6
user:
1:  vlseg2e64.v v8, (a0)
    addi  s1, s1, -1
    bnez  s1, 1b
2:  j     2b                        # 循环做完了：等中断

    .align 2
trap:
    csrr  t0, mcause
    li    t1, (1 << 63) | 5         # 定时器中断
    bne   t0, t1, fail
    beqz  s1, fail
    li    t0, 1
    j     1f
fail:
    li    t0, 3
1:  la    t1, tohost
    sd    t0, 0(t1)
2:  j     2b

    .data
    .align 12
src:   .zero 256

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
