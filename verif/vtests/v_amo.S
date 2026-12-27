# v_amo.S - 向量 load 后面紧跟更年轻的 AMO / SC / cbo.zero (P2.4b)：走 ROB 头同步路径的向量 load 在剩下的行都进 A 级时就提前应答、提交，
#   这时第一行 (128 B) 命中、第二行缺失；后面的 AMO 到 ROB 头执行，不能先改掉向量 load 还没读的第一行
#   1) M 态：vle8ff.v (总走同步路径)，后面 amoadd.d / sc.d / cbo.zero
#   2) S 态 Sv39：vle8.v 的预查 [基址, 基址 + 1 KiB) 跨到 DTLB 里没有的下一页，replay 后走同步路径，后面 amoadd.d (存储延迟要长一些才撞上：+memlat=100；
#      -Wa,--defsym,S_ONLY=1 只编这一段)
#   每次用新的页，第二行一定缺失；load 与 AMO 之间隔 0 / 4 / 8 / 12 条 nop。向量寄存器里要是 AMO 之前的值 (对拍也查)。通过：tohost = 1
    .section .text.init
    .globl _start
_start:
    li    t0, (1 << 9) | (1 << 13)  # mstatus.VS / FS = Initial
    csrs  mstatus, t0
    la    s0, pages
    li    s1, 4096
    li    s2, 0                       # 读到新值的次数
    li    s3, 41
    li    a2, 1

    .macro LOAD vl, op:vararg
    .set  n, 0
    .rept 4
    sd    s3, 0(s0)                   # 第一行进 D$，本页进 DTLB
    fence
    li    a1, 256
    vsetvli t0, a1, e8, m2, ta, ma
    vmv.v.i v8, 7
    csrr  t0, vxsat                   # 等 VECU 空
    lr.d  t0, (s0)
    \vl   v8, (s0)                    # 256 B：命中的一行和缺失的一行
    .rept n
    nop
    .endr
    \op
    vsetivli x0, 1, e64, m1, ta, ma
    vmv.x.s t1, v8
    beq   t1, s3, 1f
    addi  s2, s2, 1
1:  fence
    add   s0, s0, s1
    .set  n, n + 4
    .endr
    .endm

    .ifndef S_ONLY
    LOAD  vle8ff.v, amoadd.d t2, a2, (s0)
    LOAD  vle8ff.v, sc.d t2, a2, (s0)
    LOAD  vle8ff.v, cbo.zero 0(s0)
    .endif

    li    t0, -1                      # 2) S 态，4 KiB 页，虚地址 = 物理地址
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    la    t0, pt0
    li    t1, 0x200000cf
    li    t2, 32
2:  sd    t1, 0(t0)
    addi  t0, t0, 8
    addi  t1, t1, 0x400
    addi  t2, t2, -1
    bnez  t2, 2b
    la    t0, pt0
    srli  t0, t0, 2
    ori   t0, t0, 1
    la    t1, pt1
    sd    t0, 0(t1)
    la    t0, pt1
    srli  t0, t0, 2
    ori   t0, t0, 1
    la    t1, pt2
    sd    t0, 16(t1)
    la    t0, pt2
    srli  t0, t0, 12
    li    t1, 8 << 60
    or    t0, t0, t1
    csrw  satp, t0
    sfence.vma
    li    t0, 3 << 11
    csrc  mstatus, t0
    li    t0, 1 << 11
    csrs  mstatus, t0
    la    t0, 3f
    csrw  mepc, t0
    mret
3:  li    t0, 0xd00                   # 基址 + 1 KiB 在下一页
    add   s0, s0, t0
    li    s1, 8192
    LOAD  vle8.v, amoadd.d t2, a2, (s0)

    li    t0, 1
    beqz  s2, 4f
    li    t0, 3
4:  la    t1, tohost
    sd    t0, 0(t1)
5:  j     5b

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0

    .data
    .align 12
pt0:   .zero 4096
pt1:   .zero 4096
pt2:   .zero 4096
pages: .zero 4096 * 20
