# v_velpt.S - 提交后异步访存的向量 load (vel)：预查之后、访存之前，它的 DTLB 项被换出，而内存里的页表项 A 位已清、还没 sfence.vma
#   软件清 A 位后可以不立刻 sfence.vma (Linux 的页面老化就是这样)，load 仍可用旧的 DTLB 项；提交后不能再报页错误，也不能丢数据
#   S 态、Sv39：窗口 VW 有 64 个 4 KB 页，P (第 40 页) 映射到 buf，其余映射到 oth；代码与页表走 1 GB 页
#   1) sfence.vma 后依次访问 P、1 GB 页、窗口的另外 30 页：DTLB (32 项，轮转替换) 满，下一次缺失换出 P
#   2) 清 P 的页表项的 A 位，不做 sfence.vma
#   3) 一串 divu 占住 ROB 头，P 的向量 load 通过预查；它后面的标量 load 访问第 31 页，缺失，换出 P
#   两种提交后异步访存的 load：分段 (vlseg2e8)；目的寄存器在向量单元里还有未完成的写的单位步长 load (vredsum 之后的 vle8)
#   每种做两遍 (第一遍把代码装进 I$)。向量寄存器与 Spike 整体比对，也自检。通过：tohost = 1；失败：tohost = 步骤 << 1 | 1
    .equ  VW, 0x40000000

    .macro fill                      # 上面的 1) 2)，再占住 ROB 头；a1 = 第 31 页
    ld    t0, 0(s0)
    ori   t0, t0, 0x40
    sd    t0, 0(s0)                  # A = 1
    fence
    sfence.vma
    ld    t1, 0(a0)
    fence
    ld    t1, 0(s0)
    fence
    .irp  k, 11, 22, 2, 13, 24, 4, 15, 26, 6, 17, 28, 8, 19, 30, 10, 21, 1, 12, 23, 3, 14, 25, 5, 16, 27, 7, 18, 29, 9, 20
    li    a1, VW + \k * 4096
    ld    t1, 0(a1)
    fence
    .endr
    li    a1, VW + 31 * 4096
    ld    t0, 0(s0)
    andi  t0, t0, ~0x40
    sd    t0, 0(s0)                  # A = 0
    fence
    li    t2, 97
    li    t3, 3
    .rept 16
    divu  t2, t2, t3
    addi  t2, t2, 97
    .endr
    .endm

    .macro evict                     # 晚一点 (预查之后) 访问第 31 页
    li    t4, 0
    .rept 40
    addi  t4, t4, 1
    .endr
    and   t4, t4, zero
    add   a1, a1, t4
    ld    t1, 0(a1)
    .endm

    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, -1
    csrw  pmpaddr0, t0
    li    t0, 0x1F
    csrw  pmpcfg0, t0
    li    t0, 3 << 11
    csrc  mstatus, t0
    li    t0, (1 << 11) | (1 << 9)   # MPP = S，VS = Initial
    csrs  mstatus, t0
    la    t0, root
    la    t1, l1
    srli  t2, t1, 2
    ori   t2, t2, 0x01
    sd    t2, 8(t0)                  # VW
    li    t2, 0x80000000 >> 2 | 0xCF
    sd    t2, 16(t0)                 # 1 GB 页
    la    t2, l0
    srli  t3, t2, 2
    ori   t3, t3, 0x01
    sd    t3, 0(t1)
    addi  s0, t2, 40 * 8             # P 的页表项
    la    t1, oth
    srli  t1, t1, 2
    ori   t1, t1, 0xC7
    li    t3, 64
1:  sd    t1, 0(t2)
    addi  t2, t2, 8
    addi  t3, t3, -1
    bnez  t3, 1b
    la    t1, buf
    srli  t1, t1, 2
    ori   t1, t1, 0xC7
    sd    t1, 0(s0)
    srli  t0, t0, 12
    li    t1, 8 << 60
    or    t0, t0, t1
    csrw  satp, t0
    sfence.vma
    la    t0, smode
    csrw  mepc, t0
    mret

smode:
    li    a0, VW + 40 * 4096         # P
    li    t0, 32
    vsetvli zero, t0, e8, m1, ta, ma
    vid.v v10                        # 0, 1, 2, ...
    vadd.vv v11, v10, v10            # 0, 2, 4, ...
    vadd.vi v12, v11, 1              # 1, 3, 5, ...

    li    gp, 1
    li    s1, 2
2:  vmv.v.i v8, 0
    vmv.v.i v9, 0
    vmv.x.s t1, v9
    fill
    vlseg2e8.v v8, (a0)
    evict
    vmsne.vv v0, v8, v11
    vmsne.vv v1, v9, v12
    vmor.mm v0, v0, v1
    vcpop.m t0, v0
    bnez  t0, fail
    addi  s1, s1, -1
    bnez  s1, 2b

    li    gp, 2
    li    s1, 2
3:  vmv.v.i v8, 0
    vmv.x.s t1, v8
    fill
    vredsum.vs v8, v10, v11          # 提交后才算
    .rept 60
    nop
    .endr
    vle8.v v8, (a0)
    evict
    vmsne.vv v0, v8, v10
    vcpop.m t0, v0
    bnez  t0, fail
    addi  s1, s1, -1
    bnez  s1, 3b
    li    t0, 1
    j     done

    .align 2
trap:                                # load 处报页错误也对：置 A，sfence.vma，重做
    csrr  t5, mcause
    li    t6, 13
    bne   t5, t6, fail
    ld    t5, 0(s0)
    ori   t5, t5, 0x40
    sd    t5, 0(s0)
    sfence.vma
    mret

fail:
    slli  t0, gp, 1
    ori   t0, t0, 1
done:
    la    t1, tohost
    sd    t0, 0(t1)
4:  j     4b

    .data
    .align 12
buf:
    .set  i, 0
    .rept 64
    .byte i
    .set  i, i + 1
    .endr
    .align 12
oth:  .fill 512, 8, 0
root: .fill 512, 8, 0
l1:   .fill 512, 8, 0
l0:   .fill 512, 8, 0

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
