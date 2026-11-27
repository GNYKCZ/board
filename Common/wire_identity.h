#ifndef SECURE_CONTROL_WIRE_IDENTITY_H
#define SECURE_CONTROL_WIRE_IDENTITY_H
#include "field.h"
#include "truncation_profile.h"

#define WIRE_ROUND_ID_BYTES 39U /* round- + 32 hex digits + NUL */
#define WIRE_DIGEST_BYTES 32U

/* Session is a NUL-terminated UTF-8 string. Output is lowercase ASCII. */
int wire_round_id(char out[WIRE_ROUND_ID_BYTES], const char *session, uint64_t step);
/* context_digest is the normalized party-0 SeededContext digest. */
int wire_binding(uint8_t out[WIRE_DIGEST_BYTES], const uint8_t context_digest[WIRE_DIGEST_BYTES],
                 uint64_t capacity);
/* Context digest for the fixed MCU profile. Identity strings are UTF-8. */
int wire_context_digest(uint8_t out[WIRE_DIGEST_BYTES], const char *run,
                        const char *session, const char *epoch);
int wire_context_digest_role(uint8_t out[32], const char *run, const char *session,
                             const char *epoch, unsigned party);

typedef struct {
    uint32_t state[8];
    uint8_t block[64];
    uint32_t used;
    uint64_t length;
} WireSha256State;

/* Cached ChaCha20 state is sensitive. The owner clears it after use. */
typedef struct {
    uint8_t key[32],nonce[12],block[64];
    unsigned used,counter,bytes,fields,retry,limit,max_blocks,id,failed;
} WireSeedStream;
int wire_chacha_block(uint8_t out[64],const uint8_t key[32],const uint8_t nonce[12],uint32_t counter);
int wire_m127_key(uint8_t out[32],const uint8_t root[32],const uint8_t session[32],const uint8_t controller[32],unsigned id);
int wire_seed_stream_init_id(WireSeedStream *s,const uint8_t key[32],uint64_t step,unsigned id);
int wire_seed_read(WireSeedStream *s,uint8_t *out,unsigned count);
int wire_seed_field(WireSeedStream *s,FieldElement *out);
enum WireSeedLabel { WIRE_SEED_U, WIRE_SEED_V, WIRE_SEED_W, WIRE_SEED_R, WIRE_SEED_R_PRIME };
void wire_seed_stream_init(WireSeedStream *stream, const uint8_t key[32], const uint8_t digest[32],
                           uint64_t step);
/* One sequential ChaCha20 candidate. 1 = accepted, 0 = rejected, -1 = invalid. */
int wire_seed_attempt(WireSeedStream *stream, enum WireSeedLabel label, uint32_t index,
                      unsigned retry, FieldElement *out);
/* Dedicated Client/P2 measurement domain. The key and full binding are each 32 bytes. */
int wire_seeded_measurement_binding(uint8_t out[WIRE_DIGEST_BYTES],
                                   const uint8_t minimal_binding[WIRE_DIGEST_BYTES]);
int wire_p2_compact_binding(uint8_t out[WIRE_DIGEST_BYTES],
                            const uint8_t minimal_binding[WIRE_DIGEST_BYTES]);
/* On rejection exhaustion or invalid input, returns -1 and leaves out unchanged. */
int wire_seeded_measurement_shares(FieldElement out[2], const uint8_t key[32],
                                  const uint8_t binding[WIRE_DIGEST_BYTES], uint64_t step);
#endif
