# v_gei16.S - vrgatherei16 后面紧跟写下标组高半部分的更年轻的指令：SEW = 8 时下标组 (EEW = 16) 是数据组的两倍，
#   这一半也要等 vrgatherei16 读完才能改 (load、快路径的运算；LMUL = 1 / 2)
#   新下标指向元素 0，读到新下标时目的元素为 1。通过：tohost = 1
    .section .text.init
    .globl _start
_start:
    li    t0, (1 << 9) | (1 << 13)  # mstatus.VS / FS = Initial
    csrs  mstatus, t0
    la    s0, zeros
    li    s2, 0                       # 错的次数

    .macro CASE lmul, old, young:vararg
    vsetvli t0, x0, e16, m4, ta, ma
    vid.v v16                         # 下标 i (e8, m1：v16-v17；m2：v16-v19)
    vsetvli t0, x0, e8, \lmul, ta, ma
    vid.v v2
    vadd.vi v2, v2, 1                 # 源元素 i = i + 1
    vle8.v v24, (s0)                  # 该行进 D$
    fence
    csrr  t1, vxsat                   # 等 VECU 空
    vrgatherei16.vv v8, v2, v16
    \young
    addi  t0, t0, -1                  # 最后一个元素
    vslidedown.vx v10, v8, t0
    vmv.x.s t1, v10
    li    t2, \old
    beq   t1, t2, 1f
    addi  s2, s2, 1
1:  fence
    .endm

    CASE  m1, -128, vle8.v v17, (s0)
    CASE  m1, -128, vmv.v.i v17, 0
    CASE  m2, 0, vle8.v v18, (s0)
    CASE  m2, 0, vmv.v.i v18, 0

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
zeros: .zero 512
