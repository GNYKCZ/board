; ARMCC 5 / ARMASM, Cortex-M3 Thumb-2, little-endian 8 x 32-bit words.
; The inputs to add/sub and each multiply are canonical P25519 elements.
; Live52 uses 5/8/2 products. The public API allows up to 10 plus a base.
; Each accumulation is exact: N <= 10*(p-1)^2 + (p-1) < 3*2^512.
        AREA    |.text.m3|, CODE, READONLY, ALIGN=2
        THUMB
        PRESERVE8

; Accumulate the next column in the register window. The product plus one
; window word and one carry never exceeds (2^32 - 1)^2 + 2*(2^32 - 1).
        MACRO
        NEXTWORD $dst,$src,$cin,$cout,$offset
        LDR     r2,[r1,#$offset]
        MOV     $cout,#0
        UMLAL   $src,$cout,r3,r2
        ADDS    $dst,$src,$cin
        ADC     $cout,$cout,#0
        MEND

; r0 = 17-word accumulator, r1 = a, r2 = b. Start with its low 8
; words in registers. Add the existing high 9 words only once at exit.
        EXPORT  p255_acc_add
p255_acc_add  PROC
        PUSH    {r1-r3,r4-r11,lr}
        FRAME   PUSH {r4-r11,lr}
        FRAME   ADDRESS sp,48
        ADD     r3,r1,#32
        STR     r3,[sp,#4]
        MOV     r1,r2
        LDMIA   r0,{r4-r11}
m3_row
        LDR     r2,[sp]
        LDR     r3,[r2],#4
        STR     r2,[sp]
        LDR     r2,[r1]
        MOV     r12,#0
        UMLAL   r4,r12,r3,r2
        STR     r4,[r0],#4
        NEXTWORD r4,r5,r12,lr,4
        NEXTWORD r5,r6,lr,r12,8
        NEXTWORD r6,r7,r12,lr,12
        NEXTWORD r7,r8,lr,r12,16
        NEXTWORD r8,r9,r12,lr,20
        NEXTWORD r9,r10,lr,r12,24
        NEXTWORD r10,r11,r12,lr,28
        MOV     r11,lr
        LDR     r2,[sp]
        LDR     r3,[sp,#4]
        CMP     r2,r3
        BNE     m3_row
        LDMIA   r0,{r1-r3,r12}
        ADDS    r4,r4,r1
        ADCS    r5,r5,r2
        ADCS    r6,r6,r3
        ADCS    r7,r7,r12
        STMIA   r0!,{r4-r7}
        LDMIA   r0,{r1-r3,r12}
        ADCS    r8,r8,r1
        ADCS    r9,r9,r2
        ADCS    r10,r10,r3
        ADCS    r11,r11,r12
        STMIA   r0!,{r8-r11}
        LDR     r1,[r0]
        ADC     r1,r1,#0
        STR     r1,[r0]
        POP     {r1-r3,r4-r11,pc}
        ENDP

; Fold one high word into the low half, carrying between words.
        MACRO
        FOLD $w,$cin,$cout,$offset
        LDR     r2,[r1,#$offset]
        MOV     $cout,#0
        UMLAL   $w,$cout,r3,r2
        ADDS    $w,$w,$cin
        ADC     $cout,$cout,#0
        MEND

; Input register window x, plus r2 which already includes a bias of 19.
; If x + r2 reaches 2^255, clear bit 255, else subtract the bias.
        MACRO
        CANONICAL
        ADDS    r4,r4,r2
        ADCS    r5,r5,#0
        ADCS    r6,r6,#0
        ADCS    r7,r7,#0
        ADCS    r8,r8,#0
        ADCS    r9,r9,#0
        ADCS    r10,r10,#0
        ADC     r11,r11,#0
        MVN     r3,r11,ASR #31
        AND     r3,r3,#19
        BIC     r11,r11,#0x80000000
        SUBS    r4,r4,r3
        SBCS    r5,r5,#0
        SBCS    r6,r6,#0
        SBCS    r7,r7,#0
        SBCS    r8,r8,#0
        SBCS    r9,r9,#0
        SBCS    r10,r10,#0
        SBC     r11,r11,#0
        STMIA   r0,{r4-r11}
        MEND

; r0 = out, r1 = N. Fold at word boundary 2^256 = 38 mod p.
; N < 3*2^512, so the resulting x < 115*2^256. Its bits above 254
; fit in a single word. One further fold at bit 255 suffices.
        EXPORT  p255_acc_finish
p255_acc_finish PROC
        PUSH    {r4-r11,lr}
        FRAME   PUSH {r4-r11,lr}
        LDMIA   r1,{r4-r11}
        MOV     r3,#38
        LDR     r2,[r1,#32]
        MOV     r12,#0
        UMLAL   r4,r12,r3,r2
        FOLD    r5,r12,lr,36
        FOLD    r6,lr,r12,40
        FOLD    r7,r12,lr,44
        FOLD    r8,lr,r12,48
        FOLD    r9,r12,lr,52
        FOLD    r10,lr,r12,56
        FOLD    r11,r12,lr,60
        LDR     r2,[r1,#64]
        MLA     r2,r2,r3,lr
        LSL     r2,r2,#1
        ADD     r2,r2,r11,LSR #31
        BIC     r11,r11,#0x80000000
        MOV     r3,#19
        MLA     r2,r2,r3,r3
        CANONICAL
        POP     {r4-r11,pc}
        ENDP

        EXPORT  p255_add
p255_add  PROC
        PUSH    {r4-r11,lr}
        FRAME   PUSH {r4-r11,lr}
        LDMIA   r1,{r4-r11}
        LDMIA   r2!,{r1,r3,r12,lr}
        ADDS    r4,r4,r1
        ADCS    r5,r5,r3
        ADCS    r6,r6,r12
        ADCS    r7,r7,lr
        LDMIA   r2,{r1,r3,r12,lr}
        ADCS    r8,r8,r1
        ADCS    r9,r9,r3
        ADCS    r10,r10,r12
        ADC     r11,r11,lr
        MOV     r2,#19
        CANONICAL
        POP     {r4-r11,pc}
        ENDP

        EXPORT  p255_sub
p255_sub  PROC
        PUSH    {r4-r11,lr}
        FRAME   PUSH {r4-r11,lr}
        LDMIA   r1,{r4-r11}
        LDMIA   r2!,{r1,r3,r12,lr}
        SUBS    r4,r4,r1
        SBCS    r5,r5,r3
        SBCS    r6,r6,r12
        SBCS    r7,r7,lr
        LDMIA   r2,{r1,r3,r12,lr}
        SBCS    r8,r8,r1
        SBCS    r9,r9,r3
        SBCS    r10,r10,r12
        SBCS    r11,r11,lr
        SBC     r3,r3,r3
        BIC     r2,r3,#18
        ADDS    r4,r4,r2
        ADCS    r5,r5,r3
        ADCS    r6,r6,r3
        ADCS    r7,r7,r3
        ADCS    r8,r8,r3
        ADCS    r9,r9,r3
        ADCS    r10,r10,r3
        ADC     r11,r11,r3,LSR #1
        STMIA   r0,{r4-r11}
        POP     {r4-r11,pc}
        ENDP
        END
