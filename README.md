# Parameterized FIR Filter Accelerator on Zynq-7000

A pipelined 8/16-tap FIR filter written in Verilog, integrated with the ARM processor of a Zybo Z7-10 and compared against the same filter in software.

## Architecture
- **AXI4-Lite:** loads filter coefficients at run time
- **AXI4-Stream + AXI DMA:** moves samples between DDR memory and the filter
- **Datapath:** delay line, one multiplier per tap, pipelined adder tree
- **Data:** signed 8-bit samples and coefficients, 24-bit accumulator
- **Software:** bare-metal C on the Cortex-A9, with results printed over UART

![Block design](docs/block_design.png)

## Results (16 taps, 128 samples)
| Filter | SW cycles | HW (DMA) cycles | Speedup | Mismatches |
|---|---|---|---|---|
| Low pass | 43599 | 3222 | 13.53x | 0 |
| High pass | 44817 | 3348 | 13.38x | 0 |
| Band pass | 44803 | 3302 | 13.56x | 0 |

Cycle counts are from the Cortex-A9 SCU private timer.

## A bug worth noting
The first adder tree was hardcoded and silently failed with 16 taps. It was replaced with a `generate`-based tree sized using `$clog2(NUM_TAPS)`.

## Folders
| Folder | Contents |
|---|---|
| `src/` | Verilog design |
| `tb/` | Self-checking testbench |
| `sw/` | Vitis application |
| `docs/` | Screenshots |

## Running it
1. Create a Vivado 2025.2 project for the Zybo Z7-10 and add the files in `src/`.
2. Build the block design (Zynq PS, AXI DMA with scatter-gather off, and `fir_filter_top`), then export the hardware.
3. Create a Vitis application with the files in `sw/` and run it.
4. In a serial terminal at 115200 baud, send 128 samples, then the coefficients for each pass.

For 8 taps, set `NUM_TAPS` in the hardware and `FIR_NUM_TAPS` in `sw/fir_sw.h` to 8.

## Simulation
    iverilog -g2012 -s tb_fir_filter_top src/*.v tb/*.v && vvp a.out
