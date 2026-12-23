/* ====================================================================
* fir_sw.c / fir_sw.h
* Pure-software FIR filter — identical math to the hardware datapath.
* Used as the baseline for the HW vs SW performance/accuracy comparison.
 * ====================================================================
 * ======================================================== */
#ifndef FIR_SW_H
#define FIR_SW_H
#include <stdint.h>
#define FIR_NUM_TAPS 16
void fir_sw_init(int8_t coeffs[FIR_NUM_TAPS]);
void fir_sw_reset(void);
int32_t fir_sw_step(int8_t sample);
void fir_sw_block(const int8_t *in, int32_t *out, int n);
#endif
