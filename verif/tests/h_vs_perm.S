# h_vs_perm.S - 两级翻译：VS 级叶子的权限检查先于最终 GPA 的 G 级翻译 (先遇到的错先报)
#   GPA 0x1_0000_0000 起 1 GB 没有 G 级映射，VS 根表有两个 1 GB 叶子指向它：VA 0x4000_0000 为 U = 0，VA 0xC000_0000 为 U = 1
#   VU 态 load / store / 取指，有 V 时再加向量 load / store (走向量访存口)：
#     U = 0 -> page fault 13 / 15 / 12，mtval2 = 0；对照 U = 1 -> guest page fault 21 / 23，mtval2 = GPA >> 2
#   U = 0 却报 21 / 23 的后果：hypervisor 会把它当作设备访问来模拟，guest 用户态就能读写只映射给 guest 内核的设备
#   所有陷入进 M 态 (不委托)。寄存器：s0 期望 mcause，s1 期望 mtval2，s2 处理后继续的地址，s3 = misa.V
    .equ  VA_K, 0x40000000
    .equ  VA_U, 0xC0000000
    .equ  GPA,  0x100000000
    .macro CHK cause, x2, insn:vararg
    li    s0, \cause
    li    s1, \x2
    la    s2, 1f
    \insn
    j     fail                     # 没有陷入
1:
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
    la    t1, vs_root
    li    t0, (GPA >> 2) | 0xcf    # V R W X A D，U = 0
    sd    t0, 1*8(t1)
    li    t0, (GPA >> 2) | 0xdf    # 同一 GPA，U = 1
    sd    t0, 3*8(t1)
    li    t0, (0x80000000 >> 2) | 0xdf    # 代码 / 数据：两级都恒等
    sd    t0, 2*8(t1)
    la    t2, g_root
    sd    t0, 2*8(t2)
    li    t0, 8
    slli  t0, t0, 60
    srli  t1, t1, 12
    or    t1, t1, t0
    csrw  0x280, t1                # vsatp = Sv39
    srli  t2, t2, 12
    or    t2, t2, t0
    csrw  0x680, t2                # hgatp = Sv39x4
    .word 0x62000073               # hfence.gvma
    csrr  s3, misa
    srli  s3, s3, 21
    andi  s3, s3, 1
    beqz  s3, 1f
    li    t0, 1 << 9               # mstatus.VS / vsstatus.VS = Initial
    csrs  mstatus, t0
    csrs  0x200, t0
1:  la    t0, vu
    csrw  mepc, t0
    li    t0, 3 << 11
    csrc  mstatus, t0              # MPP = U
    li    t0, 1
    slli  t0, t0, 39
    csrs  mstatus, t0              # MPV
    mret

vu:
    li    a0, VA_K
    li    a1, VA_U
    CHK   13, 0, ld t0, 0(a0)
    CHK   15, 0, sd t0, 0(a0)
    CHK   12, 0, jr a0
    CHK   21, GPA >> 2, ld t0, 0(a1)
    CHK   23, GPA >> 2, sd t0, 0(a1)
    beqz  s3, pass
    .word 0xcd80f057               # vsetivli x0, 1, e64, m1, ta, ma
    CHK   13, 0, .word 0x02057007  # vle64.v v0, (a0)
    CHK   15, 0, .word 0x02057027  # vse64.v v0, (a0)
    CHK   21, GPA >> 2, .word 0x0205f007    # vle64.v v0, (a1)
    CHK   23, GPA >> 2, .word 0x0205f027    # vse64.v v0, (a1)
pass:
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

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
