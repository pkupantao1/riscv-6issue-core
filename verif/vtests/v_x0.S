# v_x0.S - 乱序向量运算 (.vx) 的标量是 x0：数据半边照样要派到 IQ_D (送 0)，否则 VIQ 里的项一直等标量，ROB 头不再提交
#   每条运算前写 vstart 冲刷流水线：重命名时没有在途的向量写，运算走 VIQ；结果与标量在 t0 (= 0) 里的同一运算比较
#   通过：tohost = 1；结果不对：tohost = 3；数据半边没派出去：死锁
    .option norvc
    .section .text.init
    .globl _start
_start:
    li    t0, (1 << 9) | (1 << 13)  # mstatus.VS / FS = Initial
    csrs  mstatus, t0
    vsetvli t1, x0, e32, m1, ta, ma
    vid.v v12
    vadd.vi v12, v12, -7            # 有正有负
    vmv.v.i v0, 5
    li    t0, 0

    .macro CHECK
    vmsne.vv v10, v8, v9
    vcpop.m a0, v10
    bnez  a0, fail
    .endm
    .macro T op
    csrwi vstart, 0
    \op\().vx v8, v12, x0
    \op\().vx v9, v12, t0
    CHECK
    .endm

    T vadd
    T vsub
    T vrsub                         # vneg.v
    T vminu
    T vmin
    T vmaxu
    T vmax                          # max(x, 0)
    T vand
    T vor
    T vxor
    T vsll
    T vsrl
    T vsra
    csrwi vstart, 0
    vmerge.vxm v8, v12, x0, v0
    vmerge.vxm v9, v12, t0, v0
    CHECK
    csrwi vstart, 0
    vmv.v.x v8, x0
    vmv.v.x v9, t0
    CHECK

    # 一组里 4 条：IQ_D 的入队口按条数分配
    csrwi vstart, 0
    vmax.vx v8, v12, x0
    vadd.vx v9, v12, x0
    vsub.vx v10, v12, x0
    vrsub.vx v11, v12, x0
    vadd.vv v10, v10, v11           # 0
    vmsne.vx v10, v10, x0
    vcpop.m a0, v10
    bnez  a0, fail

    # 编译器给 d[i] = max(s[i], 0) 生成的循环
    la    a1, src
    la    a2, dst
    vse32.v v12, (a1)
    li    a3, 4
1:  vle32.v v8, (a1)
    vmax.vx v8, v8, x0
    vse32.v v8, (a2)
    addi  a3, a3, -1
    bnez  a3, 1b
    vle32.v v9, (a2)
    vmax.vx v8, v12, t0
    CHECK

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
dst:   .zero 256

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
