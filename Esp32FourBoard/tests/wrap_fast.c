#define p255_add fast_add
#define p255_sub fast_sub
#define p255_acc_add fast_acc_add
#define p255_acc_finish fast_acc_finish
#define p255_modulus fast_modulus
#define p255_decode fast_decode
#define p255_candidate fast_candidate
#define p255_encode fast_encode
#define p255_scale fast_scale
#define p255_unscale fast_unscale
#define p255_centered_low16 fast_centered_low16
#define LIVE52_ESP32_FAST 1
#include "../../experiments/p25519/p25519.c"
