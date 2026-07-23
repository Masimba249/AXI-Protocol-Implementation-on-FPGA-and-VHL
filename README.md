# AXI Protocol Implementation on FPGA (Verilog + MATLAB Verification)

A from-scratch implementation of two AXI protocol variants in Verilog, verified with a
MATLAB-based golden-model simulation flow, with an illustrative FPGA top level.

- **AXI4-Lite**: a 1-master / 3-slave interconnect (register file, memory, GPIO) with
  static address decoding and DECERR/SLVERR handling.
- **AXI4-Stream**: a synchronous FIFO with full TVALID/TREADY/TDATA/TLAST handshaking.
- **MATLAB**: generates test stimulus, runs a bit-accurate software "golden model" of
  the whole design, drives the Verilog simulation, and checks the DUT's output against
  the golden model transaction-by-transaction (with plots).
- **FPGA**: an illustrative top level (`rtl/fpga_top.v`) wiring the AXI4-Lite fabric to
  switches/buttons/LEDs, with an example (unofficial) Basys 3 pin-out.

Verified end-to-end with Icarus Verilog + MATLAB: **89/89 AXI4-Lite transactions** and
**105/105 AXI4-Stream beats** pass against the golden model (see [Verification
results](#verification-results)).

---

## 1. Architecture

### 1.1 AXI4-Lite fabric

```
                         axi_lite_master_bfm
                        (command-driven master)
                                 |
                                 v
                       axi_lite_interconnect
                (1 slave port  <->  3 master ports)
                 static address decode + DECERR
               /                |                \
              v                 v                 v
   axi_lite_regfile_slave  axi_lite_mem_slave  axi_lite_gpio_slave
     16 x 32-bit regs      256 x 32-bit words    LED (r/w) + SWITCH (ro)
```

**Memory map** (also in `rtl/axi_lite_defines.vh`, mirrored in
`matlab/axi_lite_golden_step.m` — keep both in sync if you change it):

| Slave      | Base address  | High address  | Size | Notes                                |
|------------|---------------|---------------|------|---------------------------------------|
| `regfile`  | `0x0000_0000` | `0x0000_003F` | 64 B | 16 x 32-bit read/write registers      |
| `mem`      | `0x0000_1000` | `0x0000_13FF` | 1 KB | 256 x 32-bit read/write words         |
| `gpio`     | `0x0000_2000` | `0x0000_2007` | 8 B  | offset `0x0`=LED (r/w), `0x4`=SWITCH (read-only) |
| *(other)*  | —             | —             | —    | interconnect returns **DECERR**       |

Protocol behaviour implemented by every slave:
- Byte-strobed writes (`WSTRB` honoured on both regfile and mem).
- Unaligned (non-word) accesses return **SLVERR**.
- Unmapped addresses are answered by the interconnect itself with **DECERR** —
  no slave ever sees them.
- Independent write (AW/W/B) and read (AR/R) channel FSMs, each supporting one
  outstanding transaction (the write FSM tracks AW and W handshakes independently
  since they may complete on different cycles, then freezes the routing decision
  the moment the AW handshake occurs).

### 1.2 AXI4-Stream FIFO

`rtl/axi_stream_fifo.v` is a parameterizable (`DATA_WIDTH`, `DEPTH`) synchronous FIFO
with an AXI4-Stream slave (input) and master (output) port. `TDATA`+`TLAST` are stored
together so packet boundaries survive the FIFO, and `TVALID` is only asserted when
there is real data to offer (no data ever "disappears" under backpressure).

### 1.3 FPGA demo top level

`rtl/fpga_top.v` wires the AXI4-Lite fabric to physical I/O: pressing `btn_write`
issues one real AXI4-Lite write (through the full master → interconnect → GPIO slave
path) of the current switch value into the LED register, which is then visible on the
board's LEDs. `rtl/demo_master_seq.v` is the tiny button-edge-detecting sequencer that
drives the master BFM's command interface. This is a teaching/demo top level (no
debouncing, no CDC, no PLL) — see [section 5](#5-fpga-build-optional) before using it
on real hardware.

---

## 2. Repository layout

```
rtl/                          Synthesizable Verilog
  axi_lite_defines.vh           shared address map / response-code constants
  axi_lite_master_bfm.v         command-driven AXI4-Lite master
  axi_lite_interconnect.v       1-master / 3-slave AXI4-Lite interconnect
  axi_lite_regfile_slave.v      16 x 32-bit register file slave
  axi_lite_mem_slave.v          256 x 32-bit memory slave
  axi_lite_gpio_slave.v         LED (r/w) + SWITCH (ro) GPIO slave
  axi_stream_fifo.v             AXI4-Stream synchronous FIFO
  demo_master_seq.v             button-triggered command sequencer (FPGA demo only)
  fpga_top.v                    illustrative FPGA top level

tb/                            Testbenches (Icarus Verilog)
  tb_axi_lite_top.v              drives the AXI4-Lite fabric from a stimulus file
  tb_axi_stream_fifo.v           drives the AXI4-Stream FIFO with randomized backpressure

sim/
  run_axi_lite_sim.sh / .ps1     compile + run the AXI4-Lite testbench
  run_axi_stream_sim.sh / .ps1   compile + run the AXI4-Stream testbench
  stimulus/                      MATLAB-generated stimulus + expected-result files
  results/                       simulation logs, VCD waveforms, result files, plots

matlab/
  axi_lite_golden_init.m         golden model: reset state
  axi_lite_golden_step.m         golden model: one AXI4-Lite transaction
  generate_axi_lite_stimulus.m   builds AXI4-Lite test vectors + expected results
  generate_axi_stream_stimulus.m builds AXI4-Stream test vectors
  check_axi_lite_results.m       compares DUT output vs. golden model, plots, PASS/FAIL
  check_axi_stream_results.m     same, for the AXI4-Stream FIFO
  run_full_flow.m                orchestrates the entire flow end-to-end

constraints/
  basys3_example.xdc            EXAMPLE (unofficial) pin mapping for fpga_top.v
```

---

## 3. Prerequisites

| Tool             | Used for                                  | Tested with |
|-------------------|--------------------------------------------|-------------|
| **MATLAB**        | stimulus generation, golden model, checking, plots | R2024b (needs `string` support, R2017a+) |
| **Icarus Verilog**| compiling/simulating the Verilog (`iverilog`, `vvp`) | 12.0 (`s20150603`) |
| *(optional)* Xilinx Vivado | synthesizing `fpga_top.v` for real hardware | not required for simulation |

No MATLAB toolboxes are required — only base MATLAB (`rng`, `textscan`, `bitand`, etc.).

Install Icarus Verilog:
- **Windows**: `winget install --id Icarus.Verilog -e` (or download from
  [bleyer.org/icarus](https://bleyer.org/icarus/)). After installing, make sure
  `iverilog`/`vvp` are on your `PATH` — the winget package typically installs to
  `C:\iverilog\bin`.
- **Linux**: `sudo apt install iverilog` (Debian/Ubuntu) or your distro's equivalent.
- **macOS**: `brew install icarus-verilog`.

---

## 4. Running the simulation

### 4.1 One command from MATLAB (recommended)

Open MATLAB, `cd` anywhere inside the repo (or just have the `matlab/` folder on your
path), and run:

```matlab
>> run_full_flow
```

This single call:
1. Generates AXI4-Lite and AXI4-Stream stimulus (`generate_axi_lite_stimulus.m`,
   `generate_axi_stream_stimulus.m`) — a mix of **directed** tests (every register,
   several memory words, byte-strobe partial writes, GPIO LED/SWITCH behaviour,
   deliberate unaligned/unmapped-address error cases) and **randomized** transactions
   (fixed RNG seed, so every run is reproducible) — and simultaneously runs each
   transaction through the MATLAB golden model to record the expected outcome.
2. Compiles and runs both Icarus Verilog testbenches (`iverilog` + `vvp` must be on
   your system `PATH`).
3. Compares the DUT's logged output against the golden model's expectations and
   prints a PASS/FAIL summary per transaction/beat, then plots the results and saves
   them as PNGs under `sim/results/`.

Expected output ends with:
```
PASS: all 89 AXI4-Lite transactions matched the golden model
PASS: all 105 AXI4-Stream beats matched (order + TDATA + TLAST preserved)

*** ALL CHECKS PASSED ***
```

### 4.2 Running the pieces individually

You can also drive each stage yourself, e.g. to iterate on the RTL without
regenerating stimulus every time:

```matlab
>> generate_axi_lite_stimulus();      % writes sim/stimulus/axi_lite_*.txt
>> generate_axi_stream_stimulus();    % writes sim/stimulus/axis_*.txt
```

```bash
# from the repository root (bash/Git Bash, or use the .ps1 scripts on Windows)
./sim/run_axi_lite_sim.sh
./sim/run_axi_stream_sim.sh
```

```matlab
>> check_axi_lite_results();
>> check_axi_stream_results();
```

### 4.3 Inspecting waveforms

Both testbenches dump VCD waveforms to `sim/results/axi_lite_wave.vcd` and
`sim/results/axis_wave.vcd`. Open them with GTKWave (or any VCD viewer):

```bash
gtkwave sim/results/axi_lite_wave.vcd
```

GTKWave opens at a default zoom of a few picoseconds around `t=0`, which is far
finer than the simulation's actual timescale (the AXI4-Lite run spans **4.575 µs**)
— you'll only see reset/undefined values until you zoom out. After opening:
1. In the **SST** pane (top-left), select the instance you care about
   (`tb_axi_lite_top` itself, or drill into `u_master` / `u_ic` / `u_regfile` /
   `u_mem` / `u_gpio` for internal signals).
2. Select signals in the **Signals** pane and click **Append** to add them to the
   **Waves** view.
3. Click the **zoom-to-fit** toolbar icon (or `Time -> Zoom -> Zoom Full`) to see
   the entire trace — that's when the 89 transactions actually become visible.

See [section 6.3](#63-gtkwave-waveform-inspection) for what a loaded session looks like.

---

## 5. FPGA build (optional)

`rtl/fpga_top.v` targets a generic board with `clk`, an active-high `rst` button,
`btn_write`/`btn_read` buttons, `sw[15:0]` switches, and `led[15:0]`.
`constraints/basys3_example.xdc` is an **example, unofficial** pin mapping for a
Digilent Basys 3 — verify every pin against your board's real reference constraints
file before building, and adjust `GPIO_WIDTH` / port widths if your board differs.

This is a teaching/demo top level: no button debouncing, no clock-domain crossing, no
PLL. Add a debounce/synchronizer stage before wiring real physical buttons if you take
this further than a quick demo.

To build in Vivado: create a new RTL project, add every file under `rtl/` (excluding
none — `fpga_top.v` needs all of them), add `constraints/basys3_example.xdc` (renamed/
adjusted for your board), set `fpga_top` as the top module, and run synthesis +
implementation + bitstream generation as usual.

---

## 6. Verification results

Running `run_full_flow` on this repo (Icarus Verilog 12.0, MATLAB R2024b) produces:

```
PASS: all 89 AXI4-Lite transactions matched the golden model
PASS: all 105 AXI4-Stream beats matched (order + TDATA + TLAST preserved)

*** ALL CHECKS PASSED ***
```

- **AXI4-Lite**: 89/89 transactions match the golden model — covering a full sweep of
  all 16 regfile registers, byte-strobed partial writes, 7 memory locations, GPIO
  LED read/write, GPIO SWITCH read-only behaviour, 2 deliberate SLVERR cases
  (unaligned write/read), 2 deliberate DECERR cases (unmapped write/read), and 30
  randomized transactions across all three slaves.
- **AXI4-Stream**: 105/105 beats (12 packets, random lengths 1-16 bytes) preserved in
  order with correct `TDATA`/`TLAST`, despite randomized idle gaps on the input side
  and randomized (~75%) backpressure on the output side.

These plots and the waveform capture below are checked into `docs/images/` so the
result is visible without having to re-run anything; `check_axi_lite_results.m` /
`check_axi_stream_results.m` regenerate fresh copies (as `sim/results/*.png`,
git-ignored) every time you run the flow.

### 6.1 AXI4-Lite: golden model vs. DUT

![AXI4-Lite golden model vs. DUT](docs/images/axi_lite_golden_vs_dut.jpg)

*Generated by `check_axi_lite_results.m` from `sim/stimulus/axi_lite_expected.txt`
(golden model) vs. `sim/results/axi_lite_results.txt` (DUT log).*

- **Top plot — transaction addresses.** Expected (blue circles) and DUT (orange x's)
  addresses for all 89 transactions overlaid exactly. The two large spikes around
  transaction #58-59 are not an error — they're the two deliberate **DECERR** test
  cases in the stimulus (an unmapped read at `0x5000_0000` and an unmapped write at
  `0x9999_0000`, ≈1.34e9 and ≈2.58e9 in decimal), which dwarf the real
  `0x0000_0000`-`0x0000_2007` address range on a linear axis. That both curves hit
  those spikes at exactly the same point confirms the DUT and the golden model agree
  on *which* address was unmapped, not just the in-range ones.
- **Bottom plot — RESP match.** A flat line at `MATCH` for all 89 transactions: every
  `BRESP`/`RRESP` code the DUT returned (`OKAY`, `SLVERR` for the 2 unaligned cases,
  `DECERR` for the 2 unmapped cases) equals the golden model's prediction, with zero
  mismatches.

### 6.2 AXI4-Stream: golden model vs. DUT

![AXI4-Stream FIFO golden model vs. DUT](docs/images/axi_stream_golden_vs_dut.jpg)

*Generated by `check_axi_stream_results.m` from `sim/stimulus/axis_expected.txt` vs.
`sim/results/axis_results.txt`.*

- **Top plot — data ordering.** Expected `TDATA` (blue circles) and DUT `TDATA`
  (orange x's) for all 105 beats sit exactly on top of each other across the whole
  run — despite the driver inserting randomized 0-2 cycle idle gaps between beats and
  the monitor applying randomized (~75%) backpressure on the output side, not a
  single beat was reordered, dropped, or duplicated.
- **Bottom plot — packet boundaries.** A stem at every beat index where `TLAST=1` was
  expected — 12 markers, one per packet, matching the 12 randomly-sized (1-16 byte)
  packets `generate_axi_stream_stimulus.m` generated. This confirms packet framing
  survived the FIFO intact, not just the raw byte stream.

### 6.3 GTKWave waveform inspection

![GTKWave session on axi_lite_wave.vcd](docs/images/gtkwave_axi_lite.png)

GTKWave opened on `sim/results/axi_lite_wave.vcd`. The **SST** pane (top-left) shows
the full design hierarchy dumped by `tb_axi_lite_top.v`'s `$dumpvars(0, ...)` —
`u_master`, `u_ic` (the interconnect), `u_regfile`, `u_mem`, and `u_gpio` are all
present as separate scopes, and drilling into `u_mem` (selected in this capture)
exposes its internal signals (`wstate`, `aw_done_r`, `w_strb_r`, `s_axi_rdata`, ...) —
useful for debugging a specific slave's FSM, not just its external AXI ports.

This particular capture is at GTKWave's **default startup zoom** (0-7 ps), which is
far finer than the simulation's actual timescale (the run spans 4.575 µs = 4,575,000
ps) — that's why the waves themselves show mostly flat/undefined values here. It
mainly demonstrates that the hierarchy and internal signals load and probe correctly.
To see the actual 89-transaction trace, click the zoom-to-fit toolbar icon (or
`Time -> Zoom -> Zoom Full`) after loading — see [section 4.3](#43-inspecting-waveforms).

### A note on the AXI4-Stream testbench

The stream testbench originally had a subtle same-edge testbench race: it drove new
`S_AXIS` stimulus (or re-rolled `M_AXIS_TREADY`) in the very same simulation delta-cycle
the DUT's `always @(posedge clk)` blocks were using those same signals to schedule their
own nonblocking updates, which occasionally corrupted ordering (a dropped beat here, a
duplicated one there, or worse, a lost item). The fix (in `tb/tb_axi_stream_fifo.v`) is
the standard idiom for this class of bug: read a signal that gates a same-edge decision
**immediately** after `@(posedge clk)` (so it matches exactly what the DUT itself just
used), and only insert a `#1` delay **after** that, before the testbench mutates any of
its own driven signals for the next iteration. If you extend these testbenches, keep
that ordering — dropping the delay (or moving it before the read) reintroduces the race.

---

## 7. Known simplifications

These are deliberate, documented simplifications appropriate for a teaching/reference
implementation, not oversights:

- Each AXI4-Lite channel (write, read) supports **one outstanding transaction at a
  time** — no ID-based reordering (consistent with AXI4-Lite, which has no ID signals).
- The interconnect's write-path routing assumes the master keeps `AWADDR` stable from
  `AWVALID` through the `AWREADY` handshake and does not start a new address phase
  before the previous transaction's `BVALID`/`BREADY` (true of the provided
  `axi_lite_master_bfm.v`).
- No AXI4-Stream `TKEEP`/`TSTRB`/`TID`/`TDEST` — only `TDATA`/`TLAST`, sufficient to
  demonstrate the core handshake and packet framing.
- `fpga_top.v` is illustrative (no debounce/CDC/PLL) — see [section 5](#5-fpga-build-optional).
