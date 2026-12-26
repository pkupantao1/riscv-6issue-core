# mmio_ld_ptw.S - PTW 读页表项期间不能开始 MMIO load：开始后 D$ store 口的字段取自 SQ 头，PTW 的读会变成那一项的 AMO，改写页表项
#   SQ 空时头项还留着上一次用它的 AMO 的操作码、数据、掩码 (出队只清有效位)：先用 64 条 amoadd.d 把 SQ 每一项都用一遍
#   S 态 Sv39，每轮：隔 i 条相关的 addi 读一次 UART，再访问一个不在 DTLB 里的 4 KiB 页，然后核对这次遍历的三个页表项
#   通过：tohost = 1；页表项被改写：tohost = 3
    .equ  UART, 0x10000000
    .equ  VA,   0x40000000         # 根[1] -> L1[0] -> L0：512 个数据页，都映射到 page
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, -1                   # PMP 项 0：全地址 RWX
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    la    s6, pt_root
    li    t1, 0xC7                 # 根[0]：设备，1 GB 恒等 (RW)
    sd    t1, 0(s6)
    li    t1, (0x80000000 >> 2) | 0xCF
    sd    t1, 16(s6)               # 根[2]：主存，1 GB 恒等 (RWX)
    la    s7, pt_l1
    srli  s9, s7, 2
    ori   s9, s9, 1
    sd    s9, 8(s6)
    la    s8, pt_l0
    srli  s10, s8, 2
    ori   s10, s10, 1
    sd    s10, 0(s7)
    la    s11, page
    srli  s11, s11, 2
    ori   s11, s11, 0xC7
    mv    t2, s8
    li    t5, 512
1:  sd    s11, 0(t2)
    addi  t2, t2, 8
    addi  t5, t5, -1
    bnez  t5, 1b
    srli  t0, s6, 12
    li    t1, 8 << 60
    or    t0, t0, t1
    csrw  satp, t0
    sfence.vma
    la    t0, s_entry
    csrw  mepc, t0
    li    t1, 3 << 11
    csrc  mstatus, t1
    li    t1, 1 << 11
    csrs  mstatus, t1
    mret

    .macro GAP n
    li    t6, \n
9:  addi  t6, t6, -1
    bnez  t6, 9b
    .endm
s_entry:
    li    s0, UART
    li    s1, VA
    li    s3, 4096
    la    s4, cell
    li    s5, 0x5000000000
    lbu   t0, 5(s0)                # UART 页先进 DTLB
    fence
    .rept 64                       # 直线代码：循环出口猜错时，错误路径上的 AMO 也会重新分配 SQ 项
    amoadd.d zero, s5, (s4)
    .endr
    fence
    .set  i, 0
    .rept 40
    GAP   40
    li    t3, 0
    .rept i
    addi  t3, t3, 1
    .endr
    lbu   t0, 5(s0)                # MMIO load
    ld    a1, 0(s1)                # DTLB 缺失
    GAP   100
    ld    t1, 8(s6)
    bne   t1, s9, fail
    ld    t1, 0(s7)
    bne   t1, s10, fail
    ld    t1, 0(s8)
    bne   t1, s11, fail
    add   s1, s1, s3
    addi  s8, s8, 8
    .set  i, i + 1
    .endr
    ecall                          # -> M 态：原因 9 = 通过
1:  j     1b                       # 错误路径停在这里，走不到 trap 里的 store (它会重新分配 SQ 头项)
fail:
    ebreak
1:  j     1b

    .align 2
trap:
    csrr  t0, mcause
    li    t1, 9
    li    t6, 1
    beq   t0, t1, 1f
    li    t6, 3
1:  la    t5, tohost
    sd    t6, 0(t5)
2:  j     2b

    .data
    .align 12
pt_root: .zero 4096
pt_l1:   .zero 4096
pt_l0:   .zero 4096
page:    .zero 4096
cell:    .dword 0
    .align 12

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
