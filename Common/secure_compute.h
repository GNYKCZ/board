#ifndef SECURE_CONTROL_COMPUTE_H
#define SECURE_CONTROL_COMPUTE_H
#include "field.h"

#define SC_ROWS 5U
#define SC_STATE 4U
#define SC_INPUT 2U
#define SC_INNER (SC_STATE + SC_INPUT)
#define SC_PREFIX_WORDS (SC_ROWS * SC_INNER + SC_STATE)

/* 单轮对象首次使用前清零。只有会话 owner 可以为新材料分配新对象。
 * u、v 必须保持有效且不可修改，直到打开前缀或废弃。
 * 所有输入和输出数组均须与对象及其他参数不重叠。
 * 矩阵及 U 按 5×6 行优先布局。前缀为 30 个 E 份额加 4 个状态掩码；
 * 后缀为 2 个输入掩码。结果前 4 项为待截断状态，第 5 项为控制输出。 */
typedef struct {
    const FieldElement *u, *v;
    FieldElement prefix[SC_PREFIX_WORDS];
    FieldElement base[SC_ROWS];
    FieldElement suffix[SC_ROWS * SC_INPUT];
    FieldElement input_mask[SC_INPUT];
    uint8_t party;
    uint8_t phase;
} SecureMatrixRound;

/* 返回借用的34个前缀份额。调用方须先完成编码，再打开前缀或废弃。 */
int sc_prefix(SecureMatrixRound *round, uint8_t party, const FieldElement *matrix,
              const FieldElement *state, const FieldElement *u, const FieldElement *v,
              const FieldElement **out);
/* Owner-only: cached=M_i-U_i for exactly this step, never a previous step. */
int sc_prefix_cached(SecureMatrixRound *round,uint8_t party,const FieldElement *matrix,
                    const FieldElement *state,const FieldElement *u,const FieldElement *v,
                    const FieldElement **out,const FieldElement *cached);
int sc_open_prefix(SecureMatrixRound *round, const FieldElement *peer);
int sc_bind(SecureMatrixRound *round, const FieldElement *w);
int sc_suffix(SecureMatrixRound *round, const FieldElement *input, FieldElement *out);
int sc_finish(SecureMatrixRound *round, const FieldElement *peer, FieldElement *out);
void sc_abort(SecureMatrixRound *round);

typedef struct {
    FieldElement base[SC_STATE];
    FieldElement masked[SC_STATE];
    uint8_t party;
    uint8_t phase;
} SecureTruncationRound;

/* Protocol 2 固定 ell=16，按状态行执行。raw/r/r_prime 均为本方份额。
 * 单轮对象首次使用前清零，输入和输出数组须独立于对象。
 * 会话层负责校验材料所属步和身份，以及确认提交。 */
int sc_trunc_prepare(SecureTruncationRound *round, uint8_t party, const FieldElement *raw,
                     const FieldElement *r, const FieldElement *r_prime);
/* 只有 P2 可导出掩码，且每轮只可导出一次。 */
int sc_trunc_p2_message(SecureTruncationRound *round, FieldElement *out);
/* P1 传入已校验的同轮 P2 消息。P2 在发送后传入 NULL。 */
int sc_trunc_finish(SecureTruncationRound *round, const FieldElement *peer, FieldElement *out);
void sc_trunc_abort(SecureTruncationRound *round);
#endif
