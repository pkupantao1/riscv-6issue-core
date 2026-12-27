# v_vmpmp.S - 向量访存的一次请求 (同一页里最多 4 行，每行 64 B) 中，后面的行被 PMP 拒绝 (禁区小于一页)
#   buf 的 512 B = 8 行 = 两次请求 (行 0 - 3、4 - 7)。PMP 项 0 = 其中一行，无权限；U 态、S 态各一遍，禁区依次取行 0 .. 7
#   1) vl4re32.v：报 load 访问错误，mtval = 禁区的首地址 (禁区在最后一次请求里时也不能提前应答)
#   2) vle32ff.v：禁区是行 0 时报错；否则不报错，vl 截到禁区之前
#   3) vs4r.v：报 store 访问错误
#   向量寄存器与 Spike 整体比对。失败：tohost = (S 态 << 8 | 行 << 4 | 步骤) << 1 | 1
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    li    t0, 1 << 9                 # mstatus.VS = Initial
    csrs  mstatus, t0
    csrw  satp, zero
    li    t0, -1
    csrw  pmpaddr1, t0
    li    t0, 0x1F18                 # 项 0 = NAPOT | ---；项 1 = NAPOT | RWX
    csrw  pmpcfg0, t0
    la    a0, buf
    li    s0, 0                      # 0 = U 态，1 = S 态
1:  li    s1, 0                      # 禁区是第几行
2:  slli  t0, s1, 6
    add   s2, a0, t0                 # 禁区的首地址
    srli  t0, s2, 2
    ori   t0, t0, 7                  # 64 B
    csrw  pmpaddr0, t0
    sfence.vma

    li    gp, 1
    li    s3, 5
    la    t0, acc1
    jal   enter

    li    gp, 2
    li    t1, 128                    # 512 B
    vsetvli zero, t1, e32, m4, tu, mu
    seqz  s3, s1                     # 行 0：访问错误 (5)；其余：只有 ecall (0)
    slli  t0, s3, 2
    add   s3, s3, t0
    la    t0, acc2
    jal   enter
    csrr  t0, vl
    slli  t1, s1, 4                  # 禁区之前的元素数 (每行 16 个)
    bnez  s1, 3f
    li    t1, 128
3:  bne   t0, t1, fail

    li    gp, 3
    li    s3, 7
    la    t0, acc3
    jal   enter

    addi  s1, s1, 1
    li    t0, 8
    blt   s1, t0, 2b
    addi  s0, s0, 1
    li    t0, 2
    blt   s0, t0, 1b
    li    t6, 1
    j     done

acc1:
    vl4re32.v v24, (a0)
    ecall
acc2:
    vle32ff.v v24, (a0)
    ecall
acc3:
    vs4r.v v24, (a0)
    ecall

enter:                               # 到 U / S 态执行 t0 处的访问；陷入后在 M 态查 mcause / mtval，返回 ra
    csrw  mepc, t0
    li    t1, 3 << 11
    csrc  mstatus, t1
    slli  t1, s0, 11
    csrs  mstatus, t1
    mret
    .align 2
trap:
    csrw  vstart, zero
    csrr  t0, mcause
    bnez  s3, 4f
    addi  t1, s0, 8                  # ecall
    bne   t0, t1, fail
    ret
4:  bne   t0, s3, fail
    csrr  t0, mtval
    bne   t0, s2, fail
    ret

fail:
    slli  t6, s0, 8
    slli  t0, s1, 4
    or    t6, t6, t0
    or    t6, t6, gp
    slli  t6, t6, 1
    ori   t6, t6, 1
done:
    la    t5, tohost
    sd    t6, 0(t5)
5:  j     5b

    .data
    .align 12
buf:
    .set  i, 1
    .rept 64
    .dword 0x0123456789ABCDEF * i
    .set  i, i + 1
    .endr

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
