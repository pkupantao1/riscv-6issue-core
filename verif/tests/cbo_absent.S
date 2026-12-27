# cbo_absent.S - cbo.flush / cbo.clean / cbo.inval 的行不在 D$ 里：无事可做，不分配 MSHR，不向下游读 (见 o6_dcache 的 S_LOOK)
#   M 态。自检：mhpmcounter3 数事件 5 (D$ 缺失，向下游发读)。D$ 一行 128 B，cbo 的块是 64 B，每行两条 cbo
#   1) - 3) 16 行从没访问过的，逐块 cbo.flush / cbo.clean / cbo.inval：读 0 次
#   4) 写脏一行再 cbo.clean：行还在，读 0 次，数据对   5) 再 cbo.flush：行不在了，load 正好读 1 次，数据对
    .option arch, +zicbom
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, 5
    csrw  0x323, t0                # mhpmevent3
    .macro CNT r                   # 等前面的访问都做完，读 mhpmcounter3；t6 = 0，但依赖读出的值
    li    t6, 200
9:  addi  t6, t6, -1
    bnez  t6, 9b
    fence
    csrr  \r, 0xb03
    srli  t6, \r, 63
    .endm
    .macro ABSENT n, op, a
    li    gp, \n
    li    a0, \a
    li    a1, 32
    CNT   s0
1:  \op   (a0)
    addi  a0, a0, 64
    addi  a1, a1, -1
    bnez  a1, 1b
    CNT   s1
    bne   s0, s1, fail
    .endm
    ABSENT 1, cbo.flush, 0x80100000
    ABSENT 2, cbo.clean, 0x80101000
    ABSENT 3, cbo.inval, 0x80102000
    li    gp, 4
    li    a0, 0x80103000
    add   a0, a0, t6               # 地址依赖计数器的值：访存不会在读计数器之前就发出
    li    a2, 0x5a5a
    sd    a2, 0(a0)
    CNT   s0
    cbo.clean (a0)
    CNT   s1
    bne   s0, s1, fail
    ld    a3, 0(a0)
    CNT   s1
    bne   s0, s1, fail
    bne   a3, a2, fail
    li    gp, 5
    cbo.flush (a0)
    CNT   s1
    bne   s0, s1, fail
    add   a0, a0, t6
    ld    a3, 0(a0)
    CNT   s1
    addi  s0, s0, 1
    bne   s0, s1, fail
    bne   a3, a2, fail
    li    t6, 1
    j     2f
    .align 2
trap:
    li    gp, 15
fail:                              # tohost = 步骤号 << 1 | 1
    slli  t6, gp, 1
    ori   t6, t6, 1
2:  la    t5, tohost
    sd    t6, 0(t5)
3:  j     3b

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
