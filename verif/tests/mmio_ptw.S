# mmio_ptw.S - MMIO store 等 ack 时页表遍历不能抢走 LSU 的口：抢了 ack 就丢失，遍历后同一条 store 再发一次，设备被写多次
#   S 态 Sv39，每轮：向 UART 写一个字符，隔 3 * i 条 nop，再访问一个不在 TLB 里的 4 KiB 页
#   第 1 行 A..Z：load；第 2 行 a..z：跳转 (取指侧的遍历)。每个字符只能打印一次
#   软件读不出 UART 被写了几次，由 o6_lsu 的断言 "MMIO store 没有保持到 ack" 判 FAIL
    .equ  UART,  0x10000000
    .equ  VA_LD, 0x40000000        # 根[1] -> L1[0] -> L0：512 个数据页，都映射到 dpage
    .equ  VA_IF, 0x40200000        # 根[1] -> L1[1] -> L0：512 个代码页，都映射到 cpage (ret)
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, -1                   # PMP 项 0：全地址 RWX
    csrw  pmpaddr0, t0
    li    t0, 0x1f
    csrw  pmpcfg0, t0
    la    t0, pt_root
    li    t1, 0xC7                 # 根[0]：设备，1 GB 恒等 (RW)
    sd    t1, 0(t0)
    li    t1, (0x80000000 >> 2) | 0xCF
    sd    t1, 16(t0)               # 根[2]：主存，1 GB 恒等 (RWX)
    la    t2, pt_l1
    srli  t1, t2, 2
    ori   t1, t1, 1
    sd    t1, 8(t0)
    la    t3, pt_l0d
    srli  t1, t3, 2
    ori   t1, t1, 1
    sd    t1, 0(t2)
    la    t4, pt_l0c
    srli  t1, t4, 2
    ori   t1, t1, 1
    sd    t1, 8(t2)
    la    t1, dpage
    srli  t1, t1, 2
    ori   t1, t1, 0xC7
    la    t2, cpage
    srli  t2, t2, 2
    ori   t2, t2, 0xCF
    li    t5, 512
1:  sd    t1, 0(t3)
    sd    t2, 0(t4)
    addi  t3, t3, 8
    addi  t4, t4, 8
    addi  t5, t5, -1
    bnez  t5, 1b
    srli  t0, t0, 12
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

    .macro GAP                     # 等上一轮的 store 和遍历都做完
    li    t6, 60
9:  addi  t6, t6, -1
    bnez  t6, 9b
    .endm
s_entry:
    li    s0, UART
    li    s1, VA_LD
    li    s2, VA_IF
    li    s3, 4096
    lbu   t0, 5(s0)                # UART 页先进 DTLB
    .set  i, 0
    .rept 26
    li    a0, 'A' + i
    GAP
    sb    a0, 0(s0)
    .rept 3 * i
    nop
    .endr
    ld    a1, 0(s1)
    add   s1, s1, s3
    .set  i, i + 1
    .endr
    li    a0, 10
    sb    a0, 0(s0)
    .set  i, 0
    .rept 26
    li    a0, 'a' + i
    GAP
    sb    a0, 0(s0)
    .rept 3 * i
    nop
    .endr
    jalr  ra, 0(s2)
    add   s2, s2, s3
    .set  i, i + 1
    .endr
    li    a0, 10
    sb    a0, 0(s0)
    GAP
    ecall                          # -> M 态：原因 9 = 通过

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
pt_l0d:  .zero 4096
pt_l0c:  .zero 4096
dpage:   .zero 4096
cpage:   ret
    .align 12

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
