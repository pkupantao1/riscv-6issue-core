# fencei_refill.S - fence.i 的全量写回不能与回填同拍开始 (F_WR 占着 bank，写回第一行时读不到，写进内存的是别的行的数据)
#   每轮：把一个小函数 (li a0, 轮号; ret) 写到一页开头 (数据缓存组 0 第 0 路，fence.i 最先写回的行)
#         -> 一个缺失的 load，后接 "轮号" 条相关指令，让 fence.i 的提交逐轮晚一拍 -> fence.i -> 14 个缺失的 load (先于 fence.i 提交就发出，回填陆续到达)
#         -> 调用该函数，返回值必须 = 轮号。错的那轮取到的是旧函数或别的数据 (非法指令也算错)
#   tohost = 错的轮数 * 2 + 1
    .equ  N, 16
    .option norvc
    .section .text.init
    .globl _start
_start:
    la    t0, trap
    csrw  mtvec, t0
    la    s0, code
    la    s1, cold + 2048
    li    s2, 0                    # 轮号
    li    s3, 0                    # 错的轮数
    li    s4, N
    li    s5, 0x8067               # ret
    li    s6, 4096
round:
    slli  t0, s2, 20
    addi  t0, t0, 0x513            # li a0, 轮号
    sw    t0, 0(s0)
    sw    s5, 4(s0)
    .irp  o, 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120
    ld    t0, 512 + \o(s0)         # 组 4 (与组 0 同一组 bank)：SRAM 输出换成别的行
    .endr
    la    t1, 1f
    slli  t2, s2, 2
    sub   t1, t1, t2
    ld    t0, 19 * 128 - 2048(s1)
    jr    t1
    .rept N
    addi  t0, t0, 1
    .endr
1:  add   s7, s7, t0
    fence.i
    .irp  s, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18
    ld    t0, \s * 128 - 2048(s1)
    .endr
    jalr  s0
back:
    beq   a0, s2, 2f
    addi  s3, s3, 1
2:  add   s1, s1, s6
    addi  s2, s2, 1
    bne   s2, s4, round
    slli  t0, s3, 1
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
code: .zero 4096

    .bss
    .align 12
cold: .zero 4096 * N

    .section .tohost, "aw", @progbits
    .align 12
    .zero 128
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
