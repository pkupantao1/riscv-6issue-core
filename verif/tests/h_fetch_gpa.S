# h_fetch_gpa.S - 取指 guest page fault 的 mtval2 (htval) 必须是出错那条指令的 GPA，不能是后面更年轻取指块的
#   VA 0x4000_0000 这一页 -> GPA 0x1_0000_0000，没有 G 级映射；下一页 0x4000_1000 在 VS 级没有映射
#   VU 态：跳到页内偏移 0x10；跳到下一页 (instruction page fault 12，这页的故障项进 ITLB)；跳到页尾 0xff0
#   hypervisor 按 htval 补映射：地址错就补错页；报 0 时 (页尾) 会当作那里没有内存，把访问错误交给 guest
#   所有陷入进 M 态 (不委托)。寄存器：s0 期望 mcause，s1 期望 mtval2，s2 处理后继续的地址
    .equ  VA,  0x40000000
    .equ  GPA, 0x100000000
    .macro CHK cause, x2, off
    li    s0, \cause
    li    s1, \x2
    la    s2, 1f
    li    a0, VA + \off
    jr    a0
1:
    .endm
    .macro PTE tab, idx, addr, bits
    li    t0, (\addr >> 2) | \bits
    la    t1, \tab
    sd    t0, \idx*8(t1)
    .endm
    .macro PTR tab, idx, to
    la    t0, \to
    srli  t0, t0, 2
    ori   t0, t0, 1
    la    t1, \tab
    sd    t0, \idx*8(t1)
    .endm

    .section .text.init
    .globl _start
_start:
    la    t0, m_trap
    csrw  mtvec, t0
    li    t0, -1                   # PMP 项 0：全地址 RWX
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    PTE   g_root, 2, 0x80000000, 0xdf     # 代码 / 数据：两级都恒等 (1 GB)
    PTE   vs_root, 2, 0x80000000, 0xdf
    PTR   vs_root, 1, vs_l1
    PTR   vs_l1, 0, vs_l0
    PTE   vs_l0, 0, GPA, 0xdf             # 只有这一页，下一页无效
    li    t0, 8
    slli  t0, t0, 60
    la    t1, vs_root
    srli  t1, t1, 12
    or    t1, t1, t0
    csrw  0x280, t1                # vsatp = Sv39
    la    t2, g_root
    srli  t2, t2, 12
    or    t2, t2, t0
    csrw  0x680, t2                # hgatp = Sv39x4
    .word 0x62000073               # hfence.gvma
    la    t0, vu
    csrw  mepc, t0
    li    t0, 3 << 11
    csrc  mstatus, t0              # MPP = U
    li    t0, 1
    slli  t0, t0, 39
    csrs  mstatus, t0              # MPV
    mret

vu:
    CHK   20, (GPA + 0x10) >> 2, 0x10
    CHK   12, 0, 0x1000
    CHK   20, (GPA + 0xff0) >> 2, 0xff0
    la    a0, tohost
    li    a1, 1
    sd    a1, 0(a0)
6:  j     6b

    .align 2
m_trap:
    csrr  t5, mcause
    bne   t5, s0, fail
    csrr  t5, 0x34b                # mtval2
    bne   t5, s1, fail
    csrw  mepc, s2
    mret                           # MPP / MPV 没动过：回 VU

fail:
    la    t5, tohost
    li    t6, 3
    sd    t6, 0(t5)
7:  j     7b

    .data
    .align 14
g_root:  .zero 16384
vs_root: .zero 4096
vs_l1:   .zero 4096
vs_l0:   .zero 4096

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
