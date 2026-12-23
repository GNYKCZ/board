/* GNU ARM GAS translation of p25519_m3.s, Cortex-M3 Thumb-2, little-endian 8 x 32-bit words.
 * The inputs to add/sub and each multiply are canonical P25519 elements.
 * Live52 uses 5/8/2 products. The public API allows up to 10 plus a base.
 * Each accumulation is exact: N <= 10*(p-1)^2 + (p-1) < 3*2^512.
 */
        .syntax unified
        .cpu cortex-m3
        .thumb
        .section .text.m3, "ax", %progbits
        .align 2

/* Accumulate the next column in the register window. The product plus one
 * window word and one carry never exceeds (2^32 - 1)^2 + 2*(2^32 - 1).
 */
        .macro NEXTWORD dst, src, cin, cout, offset
        ldr     r2, [r1, #\offset]
        mov     \cout, #0
        umlal   \src, \cout, r3, r2
        adds    \dst, \src, \cin
        adc     \cout, \cout, #0
        .endm

/* r0 = 17-word accumulator, r1 = a, r2 = b. Start with its low 8
 * words in registers. Add the existing high 9 words only once at exit.
 */
        .global p255_acc_add
        .type   p255_acc_add, %function
        .thumb_func
p255_acc_add:
        push    {r1-r11, lr}
        add     r3, r1, #32
        str     r3, [sp, #4]
        mov     r1, r2
        ldmia   r0, {r4-r11}
.Lm3_row:
        ldr     r2, [sp]
        ldr     r3, [r2], #4
        str     r2, [sp]
        ldr     r2, [r1]
        mov     r12, #0
        umlal   r4, r12, r3, r2
        str     r4, [r0], #4
        NEXTWORD r4, r5, r12, lr, 4
        NEXTWORD r5, r6, lr, r12, 8
        NEXTWORD r6, r7, r12, lr, 12
        NEXTWORD r7, r8, lr, r12, 16
        NEXTWORD r8, r9, r12, lr, 20
        NEXTWORD r9, r10, lr, r12, 24
        NEXTWORD r10, r11, r12, lr, 28
        mov     r11, lr
        ldr     r2, [sp]
        ldr     r3, [sp, #4]
        cmp     r2, r3
        bne     .Lm3_row
        ldmia   r0, {r1-r3, r12}
        adds    r4, r4, r1
        adcs    r5, r5, r2
        adcs    r6, r6, r3
        adcs    r7, r7, r12
        stmia   r0!, {r4-r7}
        ldmia   r0, {r1-r3, r12}
        adcs    r8, r8, r1
        adcs    r9, r9, r2
        adcs    r10, r10, r3
        adcs    r11, r11, r12
        stmia   r0!, {r8-r11}
        ldr     r1, [r0]
        adc     r1, r1, #0
        str     r1, [r0]
        pop     {r1-r11, pc}
        .size   p255_acc_add, . - p255_acc_add

/* Fold one high word into the low half, carrying between words. */
        .macro FOLD w, cin, cout, offset
        ldr     r2, [r1, #\offset]
        mov     \cout, #0
        umlal   \w, \cout, r3, r2
        adds    \w, \w, \cin
        adc     \cout, \cout, #0
        .endm

/* Input register window x, plus r2 which already includes a bias of 19.
 * If x + r2 reaches 2^255, clear bit 255, else subtract the bias.
 */
        .macro CANONICAL
        adds    r4, r4, r2
        adcs    r5, r5, #0
        adcs    r6, r6, #0
        adcs    r7, r7, #0
        adcs    r8, r8, #0
        adcs    r9, r9, #0
        adcs    r10, r10, #0
        adc     r11, r11, #0
        mvn     r3, r11, asr #31
        and     r3, r3, #19
        bic     r11, r11, #0x80000000
        subs    r4, r4, r3
        sbcs    r5, r5, #0
        sbcs    r6, r6, #0
        sbcs    r7, r7, #0
        sbcs    r8, r8, #0
        sbcs    r9, r9, #0
        sbcs    r10, r10, #0
        sbc     r11, r11, #0
        stmia   r0, {r4-r11}
        .endm

/* r0 = out, r1 = N. Fold at word boundary 2^256 = 38 mod p.
 * N < 3*2^512, so the resulting x < 115*2^256. Its bits above 254
 * fit in a single word. One further fold at bit 255 suffices.
 */
        .global p255_acc_finish
        .type   p255_acc_finish, %function
        .thumb_func
p255_acc_finish:
        push    {r4-r11, lr}
        ldmia   r1, {r4-r11}
        mov     r3, #38
        ldr     r2, [r1, #32]
        mov     r12, #0
        umlal   r4, r12, r3, r2
        FOLD    r5, r12, lr, 36
        FOLD    r6, lr, r12, 40
        FOLD    r7, r12, lr, 44
        FOLD    r8, lr, r12, 48
        FOLD    r9, r12, lr, 52
        FOLD    r10, lr, r12, 56
        FOLD    r11, r12, lr, 60
        ldr     r2, [r1, #64]
        mla     r2, r2, r3, lr
        lsl     r2, r2, #1
        add     r2, r2, r11, lsr #31
        bic     r11, r11, #0x80000000
        mov     r3, #19
        mla     r2, r2, r3, r3
        CANONICAL
        pop     {r4-r11, pc}
        .size   p255_acc_finish, . - p255_acc_finish

        .global p255_add
        .type   p255_add, %function
        .thumb_func
p255_add:
        push    {r4-r11, lr}
        ldmia   r1, {r4-r11}
        ldmia   r2!, {r1, r3, r12, lr}
        adds    r4, r4, r1
        adcs    r5, r5, r3
        adcs    r6, r6, r12
        adcs    r7, r7, lr
        ldmia   r2, {r1, r3, r12, lr}
        adcs    r8, r8, r1
        adcs    r9, r9, r3
        adcs    r10, r10, r12
        adc     r11, r11, lr
        mov     r2, #19
        CANONICAL
        pop     {r4-r11, pc}
        .size   p255_add, . - p255_add

        .global p255_sub
        .type   p255_sub, %function
        .thumb_func
p255_sub:
        push    {r4-r11, lr}
        ldmia   r1, {r4-r11}
        ldmia   r2!, {r1, r3, r12, lr}
        subs    r4, r4, r1
        sbcs    r5, r5, r3
        sbcs    r6, r6, r12
        sbcs    r7, r7, lr
        ldmia   r2, {r1, r3, r12, lr}
        sbcs    r8, r8, r1
        sbcs    r9, r9, r3
        sbcs    r10, r10, r12
        sbcs    r11, r11, lr
        sbc     r3, r3, r3
        bic     r2, r3, #18
        adds    r4, r4, r2
        adcs    r5, r5, r3
        adcs    r6, r6, r3
        adcs    r7, r7, r3
        adcs    r8, r8, r3
        adcs    r9, r9, r3
        adcs    r10, r10, r3
        adc     r11, r11, r3, lsr #1
        stmia   r0, {r4-r11}
        pop     {r4-r11, pc}
        .size   p255_sub, . - p255_sub
