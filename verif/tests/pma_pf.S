# pma_pf.S - 预取与页表遍历不能读 PMA 不可访问的地址 (0x4000_0000 起没有设备)：读会一直送到 AXI，互连不应答时 MSHR 就占住不放
#   M 态：1) 陷入的 store；2) 只在错误路径上的 store；3) 循环里的 load，每次 +128 B，全部陷入 (训练步长预取)；
#         4) satp 根页表在 0x4000_3000，MPRV load (S 权限)：遍历报访问错误；
#         5) 写 satp (冲刷 PTW) 与 LSU 接受 PTW 的读在同一拍：读还没回来，下一次遍历不能开始 (地址会变)
#   软件看不到这些读，由 o6_lsu 的断言判 FAIL；软件只核对陷入次数 (1 + 8 + 1)
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    s0, 0
    li    s1, 0x40000000
    li    s2, 0x40001000
    li    s3, 0x40002000
    .macro GAP                     # 等前面的访问都做完
    li    t6, 200
9:  addi  t6, t6, -1
    bnez  t6, 9b
    fence
    .endm
    GAP
    sd    zero, 0(s1)              # 1) 原因 7
    GAP
    li    t1, 1000                 # 2) 分支等除法，跳；后面的 store 不执行
    li    t2, 7
    .rept 6
    div   t1, t1, t2
    addi  t1, t1, 1000
    .endr
    bnez  t1, 1f
    sd    zero, 0(s2)
    nop
    nop
1:  GAP
    li    t3, 8                    # 3) 原因 5，8 次
2:  ld    a0, 0(s3)
    addi  s3, s3, 128
    addi  t3, t3, -1
    bnez  t3, 2b
    GAP
    li    t0, -1                   # 4) 原因 5
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    li    t0, (8 << 60) | 0x40003
    csrw  satp, t0
    sfence.vma
    li    t1, 3 << 11
    csrc  mstatus, t1
    li    t1, (1 << 17) | (1 << 11)
    csrs  mstatus, t1
    ld    a0, 0(zero)
    csrs  mstatus, t1              # 5) (4 的陷入把 MPP 清成 U) 写 satp 之后的 load 提前执行，用旧根页表；n 条 addi 把它逐拍后移
    li    s4, (8 << 60) | 0x80100  #    旧根页表每轮一张没读过的 (读缺失)
    la    s5, root
    srli  s5, s5, 12
    li    t0, 8 << 60
    or    s5, s5, t0
    .set  n, 0
    .rept 16
    csrw  satp, s4
    addi  s4, s4, 1
    la    a1, root - 8 * n
    div   t2, s5, s5               # 1；写 satp 等它提交
    addi  t2, t2, -1
    add   a1, a1, t2
    csrw  satp, s5
    .rept n
    addi  a1, a1, 8
    .endr
    ld    t3, 0(a1)
    .set  n, n + 1
    .endr
    csrc  mstatus, t1
    csrw  satp, zero
    GAP
    li    t6, 1
    li    t0, 10
    beq   s0, t0, 3f
    li    t6, 3
3:  la    t5, tohost
    sd    t6, 0(t5)
4:  j     4b

    .align 2
trap:
    csrr  t6, mepc
    addi  t6, t6, 4
    csrw  mepc, t6
    addi  s0, s0, 1
    mret

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0

    .data
    .align 12
root:                              # VA 0x8000_0000 起 1 GB，恒等映射
    .dword 0, 0, (0x80000000 >> 2) | 0xcf
