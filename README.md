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
- **Converter control**: a digital controller for a synchronous DC-DC buck converter
  (PWM with dead time, fixed-point PI loop, soft-start, hardware fault protection),
  exposed as an AXI4-Lite slave, with an FPGA top level for a Basys 3 + Pmod AD1, and
  verified closed-loop against a switching model of the power stage — see
  [section 8](#8-converter-control-dc-dc-buck-controller).
- **Fieldbus sync for an RTOS**: a SYNC0 synchronization unit (EtherCAT DC / PROFINET IRT)
  that applies RTOS-computed setpoints at a fixed instant, phase-locks the PWM to the bus
  cycle and stops the stage in hardware on a missed deadline, plus a FreeRTOS driver
  skeleton — see [section 9](#9-fieldbus-synchronization-for-an-rtos-ethercat--profinet).

Verified in simulation with Icarus Verilog + MATLAB:
- **89/89 AXI4-Lite transactions** and **105/105 AXI4-Stream beats** pass against the
  golden model.
- **56/56 converter-controller checks** and **10/10 board-level checks** pass, closed-loop
  against a switching power-stage model.
- **43/43 fieldbus-sync checks** pass, with a modelled RTOS whose response time varies by
  65 µs while setpoints still reach the plant within a 10 ns window after SYNC0.

See [section 6](#6-verification-results). Nothing has been synthesized or run on
hardware yet.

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
  conv_ctrl_defines.vh          converter-control register map
  axi_lite_conv_ctrl_slave.v    DC-DC buck controller (AXI4-Lite slave)  -- section 8
  conv_pwm.v / conv_pi_ctrl.v   PWM + dead time / PI loop + soft-start
  conv_adc_ad7476.v             SPI ADC reader (Pmod AD1)
  conv_init_seq.v, btn_debounce.v, fpga_converter_top.v   converter board top level
  sync_unit_defines.vh          fieldbus sync-unit register map
  axi_lite_sync_unit.v          SYNC0 sync unit: setpoint commit, capture, PLL  -- section 9
  foc_defines.vh                FOC drive register map
  axi_lite_foc_drive.v          FOC servo drive (AXI4-Lite slave)                -- section 10
  foc_core.v / foc_cordic.v     Clarke/Park, d-q current PI, SVPWM, CSP/CSV/CST loops / CORDIC
  foc_pwm3.v / foc_qei.v        center-aligned 3-phase PWM + dead time / encoder interface
  adc_ad7476_dual.v             simultaneous 2-channel current ADC reader (Pmod AD1)
  zynq_motion_pl.v              Zynq PL top: sync unit + FOC drive + ADC, Vivado interfaces

tb/                            Testbenches (Icarus Verilog)
  tb_axi_lite_top.v              drives the AXI4-Lite fabric from a stimulus file
  tb_axi_stream_fifo.v           drives the AXI4-Stream FIFO with randomized backpressure
  tb_converter_ctrl.v            closed-loop converter-controller verification (56 checks)
  tb_fpga_converter_top.v        converter board-level smoke test
  tb_sync_unit.v                 sync unit + converter + modelled RTOS (43 checks)
  tb_foc_cordic.v                CORDIC unit test (2006 vectors)
  tb_foc_drive.v                 sync unit + FOC drive + PMSM model + modelled RTOS
  pmsm_plant_model.v             inverter + PMSM + mechanics + encoder model (sim only)
  buck_plant_model.v             switching buck power-stage model (sim only)
  ad7476_model.v                 AD7476A serial-ADC model (sim only)

sim/
  run_axi_lite_sim.sh / .ps1     compile + run the AXI4-Lite testbench
  run_axi_stream_sim.sh / .ps1   compile + run the AXI4-Stream testbench
  run_converter_sim.sh / .ps1    compile + run both converter testbenches
  run_sync_sim.sh / .ps1         compile + run the sync-unit system testbench
  run_foc_sim.sh / .ps1          compile + run the CORDIC and FOC drive testbenches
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
  run_converter_flow.m           converter simulations + check + plot
  check_converter_results.m      converter check summary + closed-loop plot
  check_sync_results.m           sync-unit check summary + phase / setpoint plot
  check_foc_results.m            FOC drive check summary + current / speed / position plot

sw/motion_node/                FreeRTOS firmware skeleton for the sync unit (section 9)
  sync_unit_regs.h               register map for C (checked against the RTL)
  foc_drive_regs.h               FOC drive register map for C (checked against the RTL)
  motion_node.c / .h             SYNC0-driven motion task, ISR, start / fault handling
  example_app.c                  example application + deadline supervisor
  check_regmap.py, check.sh      register-map cross-check + compile check

sw/ethercat/                   EtherCAT CiA 402 drive firmware (section 10)
  lan9252_hal.c, lan9252_port.h  LAN9252 SPI hardware layer for SOES
  objectlist.c, utypes.h, ecat_options.h   CiA 402 object dictionary + PDO mapping
  cia402.c / .h                  CiA 402 drive state machine
  ethercat_app.c / .h            SOES + CiA 402 + FPGA glue (runs in the SYNC0 task)
  lan9252_port_zynq.c, ethercat_main_zynq.c   Zynq SPI + FreeRTOS tasks (not yet built)
  test/, check.sh                host tests (SOES fetched at a pinned commit)

vivado/zybo_motion_bd.tcl      Zynq block design for the Zybo Z7 (not yet run)
synth/run_yosys.sh             Yosys synthesis check, reports in synth/reports/

constraints/
  basys3_example.xdc            EXAMPLE (unofficial) pin mapping for fpga_top.v
  basys3_converter_example.xdc  EXAMPLE (unofficial) pin mapping for fpga_converter_top.v
  zybo_z7_motion.xdc            EXAMPLE pin mapping for the Zynq motion node (Zybo Z7)
```

---

## 3. Prerequisites

| Tool             | Used for                                  | Tested with |
|-------------------|--------------------------------------------|-------------|
| **MATLAB**        | stimulus generation, golden model, checking, plots | R2024b (needs `string` support, R2017a+) |
| **Icarus Verilog**| compiling/simulating the Verilog (`iverilog`, `vvp`) | 12.0 (`s20150603`) |
| *(optional)* Xilinx Vivado | synthesizing `fpga_top.v` / `fpga_converter_top.v` for real hardware | not required for simulation; no Vivado run has been done yet |
| *(optional)* Python 3 + gcc | `sw/motion_node/check.sh`, `sw/ethercat/check.sh` (register-map cross-check, firmware host tests) | Python 3.9, gcc 16.1 (MSYS2 MinGW-w64) |
| *(optional)* git | `sw/ethercat/check.sh` fetches SOES v3.2.1 | any |
| *(optional)* Yosys | `synth/run_yosys.sh` synthesis check | 0.71 via `pip install yowasp-yosys` |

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

The converter and fieldbus-sync testbenches are self-checking and are not part of
`run_full_flow`, because they simulate the power stage cycle by cycle and take a few
minutes each:

```bash
./sim/run_converter_sim.sh     # converter controller (56 checks) + board top (10 checks), ~3 min
./sim/run_sync_sim.sh          # sync unit + converter + modelled RTOS (43 checks), ~2.5 min
./sw/motion_node/check.sh      # firmware: register-map cross-check + compile check
```

```matlab
>> run_converter_flow          % runs both converter testbenches, then summary + plot
>> check_sync_results          % summary + plot after ./sim/run_sync_sim.sh
```

`tb_sync_unit` takes an optional random seed for its SYNC0 jitter and RTOS timing, e.g.
`vvp sim/results/sync_sim.out +seed=7`.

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

All results are from simulation (Icarus Verilog 12.0, MATLAB R2024b). Nothing has been
synthesized or run on hardware yet.

| Suite | Testbench | Result | Details |
|-------|-----------|--------|---------|
| AXI4-Lite fabric | `tb/tb_axi_lite_top.v` | **89/89** transactions match the golden model | below |
| AXI4-Stream FIFO | `tb/tb_axi_stream_fifo.v` | **105/105** beats match | below |
| Converter controller | `tb/tb_converter_ctrl.v` | **56/56** checks | [8.3](#83-verification) |
| Converter board top | `tb/tb_fpga_converter_top.v` | **10/10** checks | [8.3](#83-verification) |
| Fieldbus sync unit + RTOS model | `tb/tb_sync_unit.v` | **43/43** checks, 3 random seeds | [9.3](#93-verification) |
| Firmware register map | `sw/motion_node/check_regmap.py` | **71/71** symbols match the RTL | [9.4](#94-firmware-side-swmotion_node) |

Headline numbers:
- **Converter:** regulates 5.0 V to within 0.13% with under 40 mV p-p ripple, and
  restarts into a charged output without reverse inductor current.
- **Sync unit:** while the modelled RTOS's response time varies between 15 and 80 µs,
  setpoints reach the plant 30–39.5 ns after SYNC0 every cycle. The PWM stays locked to
  the bus cycle within a 38–50 ns spread, despite 50 ppm clock drift.

### AXI fabric

Running `run_full_flow` on this repo produces:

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

---

## 8. Converter control (DC-DC buck controller)

A complete digital voltage-mode controller for a synchronous buck converter, built as
a fourth AXI4-Lite peripheral. It is standalone: the verified 3-slave fabric above is
left unchanged, and the converter has its own top level and testbenches.

### 8.1 Architecture

```
 conv_init_seq ──cmd──► axi_lite_master_bfm ══AXI4-Lite══► axi_lite_conv_ctrl_slave
 (board "firmware":                                        ┌────────────────────────────────┐
  config table, ARM,                                       │ registers (CTRL, VREF, KP, ...) │
  VREF / fault-clear                                       │      │                         │
  buttons)                                                 │      ▼                         │
                                     adc_data/valid ──────►│ conv_pi_ctrl ──duty──► conv_pwm │──► pwm_h / pwm_l
                                                           │ (PI, soft-start,      (dead time,│     (gate driver)
                    conv_adc_ad7476 ◄──── adc_trig ────────│  pre-bias preload)    SR enable) │
                    (SPI, Pmod AD1)                        │ protection: OVP / OCP / ADC     │◄── ocp_n
                                                           │ timeout → latched, gates off    │
                                                           └────────────────────────────────┘
```

| File | Role |
|------|------|
| `rtl/conv_pwm.v` | 16-bit edge-aligned PWM; period/duty shadowed at period start (no runt pulses); dead-time insertion (`pwm_h`/`pwm_l` never both high); ADC trigger at mid on-time; gradual synchronous-rectifier enable |
| `rtl/conv_pi_ctrl.v` | Q4.12 fixed-point PI (2 DSP multiplies), integrator clamped to `[0, DUTY_MAX]` (anti-windup), soft-start reference ramp, pre-bias-safe start-up, bumpless open↔closed loop, slewed open-loop duty |
| `rtl/axi_lite_conv_ctrl_slave.v` | AXI4-Lite register block + hardware protection; instantiates the PI and PWM |
| `rtl/conv_adc_ad7476.v` | SPI reader for an AD7476A 12-bit ADC (Pmod AD1), 6.25 MHz SCLK, MISO synchronized |
| `rtl/conv_init_seq.v` | CPU-less "firmware": writes the configuration over AXI4-Lite after reset, then services ARM / set-VREF / fault-clear |
| `rtl/btn_debounce.v` | 2-FF synchronizer + 1 ms debouncer |
| `rtl/fpga_converter_top.v` | Board top level (synchronized reset, debounced inputs, hardware ARM interlock on the gate pins) |
| `constraints/basys3_converter_example.xdc` | Example (unofficial) Basys 3 pin-out: Pmod AD1 on JA, gate signals + `ocp_n` on JB |

**Protection is entirely in hardware** and does not rely on software polling. These
conditions immediately turn both switches off, clear the PI state, and latch until
`CTRL.FAULT_CLR` is written:
- **OVP**: an ADC sample above `OVP_LIMIT`.
- **OCP**: the external comparator pulls `ocp_n` low. `FAULT_CLR` is refused while the
  comparator is still asserted.
- **ADC timeout**: 8 PWM periods without a sample in closed loop.

**Start-up into a pre-biased output.** A synchronous buck that restarts at zero duty
into a charged output capacitor turns the low-side FET on almost 100% of the time and
discharges the capacitor through the inductor. An early version of this design did
exactly that in simulation: −8 A inductor current, with Vout swinging to −1.4 V after
every fault restart. Three mechanisms prevent it now:
1. The soft-start ramp begins at the *measured* output, not at 0.
2. The integrator is preloaded with `vmeas × FF_GAIN + dead time`, i.e. the duty that
   holds the present output.
3. The low-side switch stays off (diode emulation) until the loop has caught up. Its
   on-time is then brought in gradually (4 cycles per period) instead of all at once.

### 8.2 Register map (`rtl/conv_ctrl_defines.vh`, base `0x0000_3000` on the board)

| Offset | Name | Access | Description |
|--------|------|--------|-------------|
| `0x00` | `CTRL` | rw | `[0]` EN, `[1]` CLOSED_LOOP, `[2]` FAULT_CLR (write-1 pulse, reads 0), `[3]` VREF_SRC (1 = reference from the sync unit, section 9) |
| `0x04` | `STATUS` | ro | `[0]` running, `[1]` OVP, `[2]` OCP, `[3]` ADC timeout, `[4]` soft-start done, `[5]` duty saturated, `[6]` synchronous mode, `[7]` external (sync-unit) fault |
| `0x08` | `PERIOD` | rw | PWM period in clk cycles (reset 1000 = 100 kHz; min 16) |
| `0x0C` | `DEADTIME` | rw | dead time in clk cycles (reset 10 = 100 ns) |
| `0x10` | `VREF` | rw | output target, ADC codes |
| `0x14` | `KP` | rw | proportional gain, Q4.12 |
| `0x18` | `KI` | rw | integral gain per sample, Q4.12 |
| `0x1C` | `DUTY_MAX` | rw | duty clamp (reset **0**, so nothing switches until it is set) |
| `0x20` | `DUTY_MAN` | rw | open-loop duty (bring-up; slewed 1 count / period) |
| `0x24` | `RAMP_STEP` | rw | soft-start step, ADC codes per sample (0 = no ramp) |
| `0x28` | `OVP_LIMIT` | rw | over-voltage trip level, ADC codes (reset full scale) |
| `0x2C` | `VMEAS` | ro | last ADC sample |
| `0x30` | `DUTY` | ro | duty currently applied |
| `0x34` | `VREF_ACT` | ro | soft-start (ramped) reference |
| `0x38` | `SAMPLES` | ro | ADC samples consumed |
| `0x3C` | `ID` | ro | `0xC0DE0C01` |
| `0x40` | `FF_GAIN` | rw | start-up duty preload, Q4.12 duty counts per ADC code (≈ `PERIOD / VIN_codes`; 0 = off) |

AXI behaviour matches the other slaves: byte strobes, SLVERR on unaligned access, writes
to read-only registers ignored with OKAY, and unused slots `0x44`–`0x7C` read 0.

### 8.3 Verification

The simulated power stage (`tb/buck_plant_model.v`) is a *switching* model, not an
averaged one. It is stepped every 10 ns clock and driven by the real gate signals, so
dead time, body-diode conduction, DCM and shoot-through all behave as they would on
hardware:
- 12 V input, 22 µH (30 mΩ DCR), 220 µF (10 mΩ ESR), 5 Ω load.
- The output is sensed through a 0.25 divider into an AD7476A behavioural model
  (`tb/ad7476_model.v`), which the real SPI reader RTL reads.

```bash
./sim/run_converter_sim.sh          # or .\sim\run_converter_sim.ps1 — ~3 min
```
```matlab
>> run_converter_flow               % same, plus summary + plot (sim/results/conv_check.png)
```

Results (`KP = 128`, `KI = 20`, 100 kHz):

| Test | Result |
|------|--------|
| Register access (readback, WSTRB, SLVERR, RO, unused slots) | pass |
| Open loop, D = 250/1000 | 2.84 V (ideal 2.87 V); duty slew limits peak iL to 1.35 A (7.2 A without it) |
| Closed-loop soft-start to 5.0 V | 5.008 V average (+0.13%), 3% overshoot, < 40 mV p-p ripple |
| Load step 1 A → 2 A | 5.4% undershoot, recovers to 5.006 V |
| Reference step 5.0 V → 3.3 V | 3.31 V |
| OVP / OCP / ADC-timeout trip → clear → restart | gates off, latched until cleared; restart dip ≤ 57 mV, **inductor current never negative** |
| Continuous monitors | zero shoot-through cycles; dead time ≥ 11 cycles on every one of ~8000 turn-ons; zero reverse-current cycles in diode emulation |
| **Total** | **56/56 controller checks, 10/10 board-level checks** (`tb/tb_fpga_converter_top.v`: init sequencer, ARM switch, VREF button, OCP pin + clear button) |

![Converter closed-loop run](docs/images/converter_closed_loop.png)

*Top to bottom: output voltage against the ramped reference, inductor current and
applied duty over the full test sequence. Gaps are periods where the converter is
stopped or faulted, when no ADC samples are taken.*

### 8.4 FPGA build and bring-up

Add every file under `rtl/` plus `constraints/basys3_converter_example.xdc` to a Vivado
project, set `fpga_converter_top` as the top module, and build.

| Control | Function |
|---------|----------|
| `sw[15]` | ARM. Starts the converter with a soft-start; also hard-gates the PWM pins |
| `sw[11:0]` + `btnU` | load a new `VREF` (ADC codes; 1552 ≈ 5.0 V, 1024 ≈ 3.3 V with the 0.25 divider) |
| `btnD` | clear latched faults |
| `btnC` | reset |
| `led[0..6]` | running / OVP / OCP / ADC timeout / soft-start done / duty saturated / init done |
| `led[15:7]` | output-voltage bar graph (`VMEAS[11:3]`) |

> **This drives power hardware. Read this before connecting a power stage.**
> - The default gains, `FF_GAIN`, `OVP_LIMIT` and divider scaling in `conv_init_seq.v`
>   match the *simulated* stage. Re-derive them for your own L, C, Vin and sense
>   divider, and re-run the testbench with your values first.
> - `ocp_n` is fail-safe: it has a pull-down, so an unconnected pin reads as a permanent
>   over-current and the controller will not switch. Wire it to a real current
>   comparator. Tie it to 3V3 only for bench tests with no power stage.
> - Check gate-driver polarity and that your driver's own dead time doesn't conflict.
>   Watch `pwm_h`/`pwm_l` on a scope with the power stage unpowered before applying Vin.
> - The design has been verified in simulation only. It has **not** been synthesized
>   (no Vivado run was available) or tested on hardware.

### 8.5 Known limitations

- Voltage-mode PI control. The LC resonance (~2.3 kHz, Q ≈ 5) limits loop crossover to
  a few hundred Hz, so transients settle in milliseconds. Faster response would need a
  type-III compensator or current-mode control.
- No input-voltage feed-forward: `FF_GAIN` assumes a fixed nominal Vin. The second Pmod
  AD1 channel could measure Vin for this.
- The ADC samples mid on-time, where the output-ripple valley sits. This gives a small
  (~0.1–0.3%) high bias in the regulated average.
- OCP relies on an external comparator; there is no current sensing through the ADC.

---

## 9. Fieldbus synchronization for an RTOS (EtherCAT / PROFINET)

### 9.1 The problem

Coordinated multi-axis motion needs every drive to sample feedback and apply its
new setpoint at the same instant every cycle. EtherCAT (Distributed Clocks, SYNC0) and
PROFINET IRT (isochronous mode) deliver that instant to each node with sub-microsecond
accuracy. The weak link is usually the drive's own software. If an RTOS task applies
setpoints "when it gets round to it", every few microseconds of interrupt latency or
execution-time variation turns into axis-to-axis skew. A free-running PWM carrier adds
a slow beat against the bus cycle as well.

### 9.2 The approach: hardware owns *when*, the RTOS owns *what*

`rtl/axi_lite_sync_unit.v` sits between the fieldbus slave controller and the
converter. It handles the timing so that the RTOS only has to meet a **deadline**, not
hit an **instant**:

| When | What happens (hardware) |
|------|--------------------------|
| SYNC0 edge | Committed setpoints `SP0..3` become active (atomically, all four); if nothing was committed, the previous setpoints are held and a late cycle is counted. SYNC0 is timestamped and the PWM phase error measured. |
| SYNC0 + `CAPTURE_SHIFT` | Feedback `FB0..3` is captured as one consistent snapshot and the cycle IRQ is raised. |
| Any time before the next SYNC0 | The RTOS task reads FB, computes, writes SP and `COMMIT`. `COMMIT_LAT_MAX` records its worst response time in hardware. |
| Every PWM period | The carrier period is trimmed by ±1 clock (PI law, removes phase offset *and* ppm drift), so the PWM stays phase-locked to SYNC0. |
| `LATE_LIMIT` missed cycles, or no SYNC0 for 1.5 cycles | `SP_FAULT` / `SYNC_LOST` latched; the converter (via `ext_fault`) turns both gates off within one clock. |

The converter takes its reference from `SP0` when `CTRL.VREF_SRC = 1`, phase-locks
its PWM through a new `period_trim` input, and treats the sync unit's fault as
`STATUS.EXT`. With the hooks tied to 0 it behaves exactly as before: all 56 + 10
converter checks still pass.

Register map: `rtl/sync_unit_defines.vh` (mirrored for C in
`sw/motion_node/sync_unit_regs.h`).

### 9.3 Verification

`tb/tb_sync_unit.v` closes the full loop: sync unit + converter + SPI ADC + switching
power stage, driven by an **RTOS model**. The model wakes on the IRQ after a random 1–20 µs
interrupt latency, runs for a random 5–60 µs, then commits the next point of a
3.3 V → 5.0 V trajectory. SYNC0 runs at 250 µs (4 kHz) with **+50 ppm drift** against the
FPGA clock and **±20 ns edge jitter**.

```bash
./sim/run_sync_sim.sh                # or .\sim\run_sync_sim.ps1 — ~2.5 min
```
```matlab
>> check_sync_results                % summary + plot (sim/results/sync_check.png)
```

Results across three random seeds (20261130, 7, 424242); where seeds differ, the range
covers all three:

| Property | Result |
|----------|--------|
| RTOS commit time after SYNC0 | varies 15–80 µs from cycle to cycle |
| Setpoint applied after SYNC0 | **30.0–39.5 ns**, a spread of one clock, independent of RTOS timing |
| Feedback capture / IRQ | 5030–5039.5 ns after SYNC0 (`CAPTURE_SHIFT` = 5 µs), one-clock spread |
| PWM vs SYNC0, PLL off | drifts ~180 ns per 16 cycles (the beat) |
| PWM vs SYNC0, PLL on | locks in 13–14 cycles; within a 38–50 ns spread of the master's ideal time grid |
| `COMMIT_LAT_MAX` | 79.3 µs, matching the modelled RTOS worst case |
| Lost / torn / mid-cycle setpoints | none (sequence-tagged, checked every cycle) |
| Commit in the same clock as SYNC0 | applied cleanly one edge later |
| One RTOS overrun | setpoint held, counted as one late cycle, no fault |
| RTOS stall (3 cycles) | `SP_FAULT`, gates off **10 ns** later, clean recovery and relock |
| SYNC0 lost | `SYNC_LOST`, converter stopped, recovery and relock |
| **Total** | **43/43 checks** |

![Sync unit system run](docs/images/sync_unit_run.png)

*Top: PWM carrier phase at each SYNC0 edge: it drifts while free-running, then is
pulled in and held once the PLL is enabled (circles = locked). The two dips are the
deliberate fault tests, where the converter stops and its PWM with it. Bottom:
setpoint `SP0` and converter output. The output collapses during the two faults
because the hardware stops the converter, and recovers after the faults are cleared.*

### 9.4 Firmware side (`sw/motion_node/`)

A FreeRTOS driver for the CPU that will replace the CPU-less init sequencer:
- **ISR** (`motion_node_sync_isr`): acknowledges the level IRQ and calls
  `vTaskNotifyGiveFromISR`. That's all it does.
- **Motion task** (highest priority): reads `FB0..3`, calls the application's bounded
  `compute()` callback, then writes `SP0..3` and `COMMIT`. On `SP_FAULT` / `SYNC_LOST`
  it calls `on_fault()`. The hardware has already stopped the stage by then.
- `motion_node_start()` enables the converter only once a real setpoint has been
  applied, then waits for PLL lock. `motion_node_clear_faults()` clears the sync unit
  first, then the converter.
- `example_app.c` shows a rate-limited target from fieldbus process data, plus a
  low-priority supervisor that watches the hardware-measured deadline margin.

The motion task calls `compute()` every cycle, including while a fault is latched, with
the sync unit's status in `fb->sync_status`. That way a fieldbus layer can report the
fault in its statusword. `on_fault()` fires once when a fault appears. With
`conv_base = 0` the converter steps are skipped, so the application can manage another
stage, such as the FOC drive in section 10.

`sw/motion_node/check.sh` cross-checks all 126 register-map symbols (sync unit,
converter, FOC drive) between the C headers and the Verilog defines, and compiles the
driver with `-Wall -Wextra -Wpedantic -Werror`. That compile is against minimal FreeRTOS
API stubs (`host_check/`), so it checks the code compiles, not that it runs on a target.

### 9.5 Next steps

Section 10 implements the motor drive, the EtherCAT slave and the Zynq integration that
this section used to list as future work. PROFINET is still open: the open-source p-net
stack covers RT class only, and IRT isochronous mode needs certified hardware (e.g.
netX / ERTEC).

---

## 10. EtherCAT servo drive on a Zynq (FOC + CiA 402)

### 10.1 CiA 402 drive state machine

![CiA 402 drive state machine](docs/images/cia402_state_machine.png)

The drive follows the CiA 402 (IEC 61800-7-201) power state machine. The master moves
it through the states with the controlword (0x6040) and reads the state back from the
statusword (0x6041). The rule shown in the title is enforced in two places:

- **Bridge only switches in Operation enabled.** `ethercat_app.c` sends the FOC drive a
  mode other than `MODE_OFF` only in *Operation enabled*, plus a zero-velocity hold
  during *Quick stop active*. In every other state the drive receives `MODE_OFF`, which
  keeps all six gates low, and the position target tracks the actual position, so
  enabling never makes the axis jump.
- **Every fault ends with the FETs off.** Over-current, following error, current-ADC
  timeout and sync faults (late setpoints, lost SYNC0) are latched **in the FPGA**. The
  FPGA turns all six gates off within a clock cycle or two of detecting the fault,
  before the firmware has even seen it. Detection itself is immediate for sync faults;
  over-current is detected at the next 50 µs current sample. The state machine then reports *Fault reaction active* for one
  cycle and *Fault* until the master sends a fault reset: a 0→1 edge on controlword
  bit 7. The reset is only accepted once the hardware fault has cleared.

Implemented in `sw/ethercat/cia402.c`. `sw/ethercat/test/test_cia402.c` checks all of
the following:
- every transition in the diagram;
- the transitions it doesn't draw: *Disable voltage* from any powered state, *Shutdown*
  from *Switched on* / *Operation enabled*, and *Disable operation* back to *Switched on*;
- the statusword pattern of every state.

The diagram's annotations, compared with what the firmware does today:

| State | Diagram | Implementation |
|-------|---------|----------------|
| Not ready to switch on | self-test, ADC offset calibration | passes straight to *Switch on disabled* on the first cycle. Offset calibration is a separate commissioning step (`FOC_REG_RAW_ADC`, section 10.4), not yet automatic |
| Ready to switch on | bridge off, bus checked | bridge off. **No DC-bus voltage check yet:** the design doesn't measure the bus voltage |
| Switched on | bootstrap caps charged | bridge off. **No bootstrap pre-charge yet:** the low-side FETs are not pulsed before enabling |
| Operation enabled | loops closed, torque on | as drawn: CSP / CSV / CST from 0x6060, with velocity and torque offsets 0x60B1 / 0x60B2 |
| Quick stop active | ramp to stop, then off | zero-velocity hold (CSV, target 0), decelerating at the `IQ_LIMIT` torque limit rather than a configured ramp. Goes to *Switch on disabled* at standstill |
| Fault reaction active | brake ramp or coast | coast: the FPGA has already switched the bridge off, so the reaction is complete after one cycle |
| Fault | all FETs off, latched | as drawn |
