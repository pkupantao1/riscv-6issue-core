# fencei_fetch.S - fence.i 作废 I$ 时还在途的取指缺失不能再把行置有效 (下游可能在 D$ 写回之前就读了这行，回来的是旧指令)
#   每轮：把一个小函数 (li a0, 轮号; ret) 写到 8 个位置中的下一个 (它在 I$ 里的旧行已被前几轮的 fence.i 作废，再取必缺失)
#         -> amoor 等前面的指令都完成 -> fence.i -> 一个缺失的 load (响应在写回期间到达，D$ 写回完才收，排在它后面的 I$ 响应也要等)
#         -> 64 条相关的加法让调用晚于这个响应 -> 调用该函数，返回值必须 = 轮号。错的那轮执行的是这个位置上一次的函数
#   只有 SoC 模式 (SOC=1) 能测出来：默认模式的存储模型在响应那拍才读存储，总是新内容
#   tohost = 错的轮数 * 2 + 1
    .equ  N, 16
    .equ  STEP, 4096 + 512         # 8 个位置在 D$ 的组 3, 7, 11, ..., 31
    .option norvc
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    la    s0, code + 3 * 128
    la    s1, zero
    la    s2, cold
    li    s3, STEP
    li    s4, 4096 + 128
    li    s5, 0x8067               # ret
    li    s7, 0                    # 轮号
    li    s8, 0                    # 错的轮数
    li    s9, N
    mv    t1, s0                   # 各位置最初的函数：li a0, 2047; ret
    li    t2, 8
    li    t0, 0x7ff00513
1:  sw    t0, 0(t1)
    sw    s5, 4(t1)
    add   t1, t1, s3
    addi  t2, t2, -1
    bnez  t2, 1b
    fence.i
    j     round

    .align 6                       # 循环里的行每轮都执行到，写回期间 I$ 不会先去取别的行
round:
    andi  t0, s7, 7                # 本轮的位置 s10 = s0 + (轮号 % 8) * STEP
    slli  t1, t0, 12
    slli  t0, t0, 9
    add   s10, s0, t1
    add   s10, s10, t0
    slli  t0, s7, 20
    addi  t0, t0, 0x513            # li a0, 轮号
    sw    t0, 0(s10)
    sw    s5, 4(s10)
    amoor.d t0, zero, (s1)         # t0 = 0
    add   s2, s2, t0
    add   s10, s10, t0
    fence.i
    ld    t0, 0(s2)
    .rept 32
    addi  s10, s10, 4
    addi  s10, s10, -4
    .endr
    jalr  s10
back:
    beq   a0, s7, 2f
    addi  s8, s8, 1
2:  add   s2, s2, s4
    addi  s7, s7, 1
    bne   s7, s9, round
    slli  t0, s8, 1
    ori   t0, t0, 1
    la    t1, tohost
end:
    sd    t0, 0(t1)
    j     end

    .align 2
trap:
    la    t0, back
    csrw  mepc, t0
    li    a0, -1
    mret

    .data
    .align 12
code: .zero 9 * 4096
zero: .zero 128

    .bss
    .align 12
cold: .zero (4096 + 128) * N

    .section .tohost, "aw", @progbits
    .align 12
    .zero 128
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
