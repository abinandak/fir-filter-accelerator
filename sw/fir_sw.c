#include "fir_sw.h"
#include <string.h>
static int8_t g_coeff[FIR_NUM_TAPS];
static int8_t g_hist[FIR_NUM_TAPS];
void fir_sw_init(int8_t coeffs[FIR_NUM_TAPS]) {
    memcpy(g_coeff, coeffs, sizeof(g_coeff));
    fir_sw_reset();
}
void fir_sw_reset(void) {
    memset(g_hist, 0, sizeof(g_hist));
}
/* Same structure as the RTL: shift history, then MAC across all taps. */
int32_t fir_sw_step(int8_t sample) {
    int i;
    int32_t acc = 0;
    for (i = FIR_NUM_TAPS - 1; i > 0; i--)
       g_hist[i] = g_hist[i - 1];
    g_hist[0] = sample;
    for (i = 0; i < FIR_NUM_TAPS; i++)
       acc += (int32_t)g_hist[i] * (int32_t)g_coeff[i];
    return acc;
}
void fir_sw_block(const int8_t *in, int32_t *out, int n) {
    int i;
    fir_sw_reset();
    for (i = 0; i < n; i++)
       out[i] = fir_sw_step(in[i]);
}
