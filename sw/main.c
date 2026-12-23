/* ====================================================================
* main.c — Vitis bare-metal application
* Runs on Zybo Z7-10 PS (ARM Cortex-A9).
*
* Flow:
* 1. For each of the three named passes (LOW PASS / HIGH PASS / BAND
*    PASS), read FIR_NUM_TAPS coefficients FROM UART (typed or sent as
*    a file, one value per line) and configure the FIR core via
*    AXI-Lite. The names are just run labels -- the actual filter
*    behavior is whatever coefficients are entered at that point.
* 2. Read NUM_SAMPLES samples FROM UART (typed by the user, one per
*    line) -- done once at startup, reused across all three passes.
* 3. For each pass: run the same samples through the software FIR
*    (fir_sw.c), timed with the SCU private timer.
* 4. Send the samples through AXI DMA -> PL FIR -> DMA back, and time
*    that path too.
* 5. Compare HW vs SW sample-by-sample, print PASS/FAIL, print cycle
*    counts and speedup over UART.
 * ====================================================================
 * ======================================================== */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xparameters.h"
#include "xaxidma.h"
#include "xil_io.h"
#include "xil_cache.h"
#include "xscutimer.h"
#include "xuartps.h"
#include "fir_sw.h"
#define DMA_DEV_ID                   0
#define FIR_BASEADDR                     XPAR_FIR_FILTER_TOP_0_BASEADDR
#define NUM_SAMPLES                      128
#define RESET_TIMEOUT_COUNT 10000
/* AXI-Lite coefficient register offsets (word-aligned, see fir_axi_lite_regs.v) */
#define FIR_COEFF_REG(n) (FIR_BASEADDR + ((n) * 4))
/* ---- UART line-entry buffer ---- */
#define UART_LINE_MAX 16 /* enough for "-128\r\n" plus margin */
static int8_t tx_buf[NUM_SAMPLES]                 __attribute__((aligned(64)));
static int32_t tx_buf_hw[NUM_SAMPLES] __attribute__((aligned(64)));
static XAxiDma AxiDma;
/* ----------------------------------------------------------------------
* SCU Private Timer — free-running stopwatch via down-counter.
* ---------------------------------------------------------------------- */
static XScuTimer ScuTimer;
static int scutimer_init(void) {
   int status;
    XScuTimer_Config cfg_local;
    cfg_local.BaseAddr = XPAR_SCUTIMER_BASEADDR;
    status = XScuTimer_CfgInitialize(&ScuTimer, &cfg_local, cfg_local.BaseAddr);
    if (status != XST_SUCCESS) return XST_FAILURE;
    XScuTimer_LoadTimer(&ScuTimer, 0xFFFFFFFF);
    XScuTimer_EnableAutoReload(&ScuTimer);
    XScuTimer_Start(&ScuTimer);
    return XST_SUCCESS;
}
static inline u32 scutimer_now(void) {
    return XScuTimer_GetCounterValue(&ScuTimer);
}
/* ----------------------------------------------------------------------
* Filter coefficients are no longer hardcoded -- read_coeffs_from_uart()
* (below) prompts for FIR_NUM_TAPS signed 8-bit values before each of
* the three named passes (LOW PASS / HIGH PASS / BAND PASS labels are
* just run labels now; the actual frequency behavior is whatever
* coefficients are typed in at that point).
* ---------------------------------------------------------------------- */
static void program_fir_coefficients(int8_t coeffs[FIR_NUM_TAPS]) {
    int i;
    for (i = 0; i < FIR_NUM_TAPS; i++) {
        Xil_Out32(FIR_COEFF_REG(i), (uint32_t)(int32_t)coeffs[i]);
    }
}
/* ----------------------------------------------------------------------
* UART sample entry.
*
* Prompts the user to type NUM_SAMPLES signed 8-bit values, one per
* line, terminated by Enter (\r and/or \n). Uses xil_getc/outbyte-style
* blocking reads via the standard stdin/stdout that Vitis wires to the
* UART by default in a bare-metal BSP — so plain getchar()/putchar()
* already go over the same serial port you're viewing in your terminal.
*
* Accepts optional leading '-', digits 0-9. Backspace ('\b' or 0x7F)
* deletes the last typed character so mistakes can be corrected before
* pressing Enter. Values are clamped to [-128, 127] (int8_t range) and
* re-prompted if out of range or non-numeric.
* ---------------------------------------------------------------------- */
/* Tracks whether the previous read_uart_line() call ended on '\r' or
* '\n', so a lone leftover partner byte (the other half of a CRLF or
* LFCR pair sent by the terminal for a single Enter press) can be
* swallowed at the START of the next call instead of being mistaken
* for an empty line. */
static int pending_eol = 0; /* 0 = none, otherwise the byte to skip once */
static int read_uart_line(char *line_buf, int max_len, int echo) {
    int idx = 0;
    int c;
    while (1) {
      c = inbyte(); /* blocking read of one character from UART/stdin */
/* Swallow a leftover CRLF/LFCR partner byte from the previous
* line, exactly once, before treating anything as real input. */
if (pending_eol && idx == 0 &&
    ((pending_eol == '\r' && c == '\n') || (pending_eol == '\n' && c == '\r'))) {
    pending_eol = 0;
    continue;
}
pending_eol = 0;
if (c == '\r' || c == '\n') {
    if (echo) {
        outbyte('\r');
        outbyte('\n');
    }
    line_buf[idx] = '\0';
    pending_eol = c; /* remember in case the partner byte follows */
    return idx;
} else if ((c == '\b' || c == 0x7F) && idx > 0) {
    idx--;
    if (echo) {
        outbyte('\b');
        outbyte(' ');
        outbyte('\b');
    }
} else if ((c == '-' && idx == 0) || (c >= '0' && c <= '9')) {
    if (idx < max_len - 1) {
        line_buf[idx++] = (char)c;
        if (echo) {
          outbyte((char)c);
                 }
             }
        }
        /* any other character is silently ignored */
    }
}
static void read_samples_from_uart(int8_t *buf, int n) {
    char line[UART_LINE_MAX];
    int i;
    long val;
    xil_printf("\r\n--- Ready to receive %d samples ---\r\n", n);
    xil_printf("Send the file or paste the %d samples (one per line, -128 to 127) now...\r\n", n);
    for (i = 0; i < n; ) {
        read_uart_line(line, UART_LINE_MAX, 0); /* echo = 0 (silent) */
        if (line[0] == '\0') {
             continue;
        }
        val = strtol(line, NULL, 10);
        if (val < -128 || val > 127) {
             xil_printf("\r\nError: sample[%d] value %ld is out of range (-128..127), try again\r\n", i, val);
             continue;
        }
        buf[i] = (int8_t)val;
        i++; /* only advance on a valid entry */
    }
    xil_printf("\r\n--- All %d samples received successfully! ---\r\n", n);
    /* Print a short preview to confirm */
    xil_printf("Received samples preview (first 16):\r\n");
    for (i = 0; i < 16 && i < n; i++) {
        xil_printf(" sample[%3d] = %d\r\n", i, buf[i]);
    }
    if (n > 16) {
        xil_printf(" ...\r\n");
    }
}
/* ----------------------------------------------------------------------
* UART coefficient entry. Same input mechanics as read_samples_from_uart()
* (reuses read_uart_line(), same validation/range rules), but labeled for
* coefficients and sized to FIR_NUM_TAPS rather than NUM_SAMPLES. Called
* once per named filter pass (LOW PASS / HIGH PASS / BAND PASS) so the
* person can type or send a different coefficient set for each run.
* ---------------------------------------------------------------------- */
static void read_coeffs_from_uart(const char *filter_name, int8_t *coeffs, int n) {
    char line[UART_LINE_MAX];
    int i;
    long val;
    xil_printf("\r\n--- Enter %d coefficients for %s ---\r\n", n, filter_name);
    xil_printf("Type a signed value (-128 to 127) and press Enter, %d times.\r\n", n);
    for (i = 0; i < n; ) {
        xil_printf("coeff[%3d] = ", i);
        read_uart_line(line, UART_LINE_MAX, 1); /* echo = 1 (active echo) */
        if (line[0] == '\0') {
            xil_printf(" (empty input, try again)\r\n");
            continue;
        }
        val = strtol(line, NULL, 10);
        if (val < -128 || val > 127) {
            xil_printf(" out of range for int8 (-128..127), try again\r\n");
            continue;
        }
        coeffs[i] = (int8_t)val;
        i++; /* only advance on a valid entry */
    }
    xil_printf("--- All %d coefficients for %s received ---\r\n", n, filter_name);
}
static int run_software_filter(int8_t coeffs[FIR_NUM_TAPS],
                         int8_t *in, int32_t *out, int n,
                         u32 *cycles_out) {
    u32 t_start, t_end;
    fir_sw_init(coeffs);
    t_start = scutimer_now();
    fir_sw_block(in, out, n);
    t_end = scutimer_now();
    *cycles_out = (t_start - t_end);
    return 0;
}
static int32_t hw_dma_out[NUM_SAMPLES] __attribute__((aligned(64)));
static int flush_hardware_pipeline(void) {
    int status;
    static int32_t zeros[FIR_NUM_TAPS] __attribute__((aligned(64))) = {0};
    static int32_t dummy_out[FIR_NUM_TAPS] __attribute__((aligned(64)));
    Xil_DCacheFlushRange((UINTPTR)zeros, FIR_NUM_TAPS * sizeof(int32_t));
   Xil_DCacheInvalidateRange((UINTPTR)dummy_out, FIR_NUM_TAPS * sizeof(int32_t));
    status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)dummy_out,
               FIR_NUM_TAPS * sizeof(int32_t), XAXIDMA_DEVICE_TO_DMA);
    if (status != XST_SUCCESS) return XST_FAILURE;
    status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)zeros,
              FIR_NUM_TAPS * sizeof(int32_t), XAXIDMA_DMA_TO_DEVICE);
    if (status != XST_SUCCESS) return XST_FAILURE;
    while (XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE)) {}
    while (XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA)) {}
    return XST_SUCCESS;
}
static int run_hardware_filter(int8_t *in, int32_t *out, int n, u32 *cycles_out) {
    int status;
    u32 t_start, t_end;
    int i;
    status = flush_hardware_pipeline();
    if (status != XST_SUCCESS) return status;
    for (i = 0; i < n; i++) {
        tx_buf_hw[i] = (int32_t)in[i];
    }
    Xil_DCacheFlushRange((UINTPTR)tx_buf_hw, n * sizeof(int32_t));
    Xil_DCacheInvalidateRange((UINTPTR)hw_dma_out, n * sizeof(int32_t));
    t_start = scutimer_now();
    status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)hw_dma_out,
                           n * sizeof(int32_t), XAXIDMA_DEVICE_TO_DMA);
    if (status != XST_SUCCESS) return XST_FAILURE;
    status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)tx_buf_hw,
                           n * sizeof(int32_t), XAXIDMA_DMA_TO_DEVICE);
    if (status != XST_SUCCESS) return XST_FAILURE;
    while (XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE)) {}
    while (XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA)) {}
    t_end = scutimer_now();
    *cycles_out = (t_start - t_end);
    Xil_DCacheInvalidateRange((UINTPTR)hw_dma_out, n * sizeof(int32_t));
    for (i = 0; i < n; i++)
      out[i] = hw_dma_out[i];
    return XST_SUCCESS;
}
static void run_one_filter_test(const char *name) {
    int8_t coeffs[FIR_NUM_TAPS];
    int32_t sw_out[NUM_SAMPLES];
    int32_t hw_out[NUM_SAMPLES];
    u32 sw_cycles = 0, hw_cycles = 0;
    int i, mismatches = 0;
    xil_printf("\r\n==================== %s ====================\r\n", name);
    read_coeffs_from_uart(name, coeffs, FIR_NUM_TAPS);
    program_fir_coefficients(coeffs);
    run_software_filter(coeffs, tx_buf, sw_out, NUM_SAMPLES, &sw_cycles);
  if (run_hardware_filter(tx_buf, hw_out, NUM_SAMPLES, &hw_cycles) !=
XST_SUCCESS) {
      xil_printf("DMA transfer FAILED for %s\r\n", name);
      return;
  }
  xil_printf("idx sample sw_out            hw_out       match\r\n");
  for (i = 0; i < NUM_SAMPLES; i++) {
      int match = (sw_out[i] == hw_out[i]);
      if (!match) mismatches++;
      if (i < 16 || !match) {
          xil_printf("%3d %4d %8d          %8d      %s\r\n",
                  i, tx_buf[i], (int)sw_out[i], (int)hw_out[i],
                  match ? "OK" : "MISMATCH");
      }
  }
  xil_printf("--------------------------------------------------\r\n");
  xil_printf("Samples             : %d\r\n", NUM_SAMPLES);
  xil_printf("Mismatches            : %d\r\n", mismatches);
  xil_printf("SW cycles            : %u\r\n", (unsigned int)sw_cycles);
  xil_printf("HW (DMA) cycles           : %u\r\n", (unsigned int)hw_cycles);
  if (hw_cycles > 0) {
      xil_printf("Speedup (SW/HW)          : %d.%02dx\r\n",
                (int)(sw_cycles / hw_cycles),
                (int)(((sw_cycles * 100) / hw_cycles) % 100));
  }
  xil_printf("Result            : %s\r\n", mismatches == 0 ? "HW MATCHES SW" : "HW DIFFERS FROM SW");
}
int main(void) {
    int status;
    XAxiDma_Config *dma_cfg;
    Xil_DCacheEnable();
    xil_printf("\r\n\r\n=== FIR Filter Accelerator: HW vs SW Demo (UART input) ===\r\n");
    if (scutimer_init() != XST_SUCCESS) {
        xil_printf("SCU Timer initialization failed\r\n");
        return XST_FAILURE;
    }
    dma_cfg = XAxiDma_LookupConfig(DMA_DEV_ID);
    if (!dma_cfg) {
        xil_printf("No DMA config found for device ID %d\r\n", DMA_DEV_ID);
        return XST_FAILURE;
    }
    status = XAxiDma_CfgInitialize(&AxiDma, dma_cfg);
    if (status != XST_SUCCESS) {
        xil_printf("DMA initialization failed\r\n");
        return XST_FAILURE;
    }
    if (XAxiDma_HasSg(&AxiDma)) {
        xil_printf("This app expects Simple-DMA mode, not Scatter-Gather. "
                  "Reconfigure the AXI DMA IP with SG disabled.\r\n");
        return XST_FAILURE;
    }
    /* ---- Read the 128 input samples from the UART terminal ---- */
    read_samples_from_uart(tx_buf, NUM_SAMPLES);
    Xil_DCacheFlushRange((UINTPTR)tx_buf, NUM_SAMPLES * sizeof(int8_t));
    run_one_filter_test("LOW PASS");
    run_one_filter_test("HIGH PASS");
    run_one_filter_test("BAND PASS");
    xil_printf("\r\n=== Demo complete ===\r\n");
    return 0;
}
