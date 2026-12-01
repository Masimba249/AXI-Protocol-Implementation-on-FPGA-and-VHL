// ---------------------------------------------------------------------------
// sync_unit_defines.vh
// Register map for rtl/axi_lite_sync_unit.v -- the fieldbus-synchronization
// unit that sits between an industrial-Ethernet slave controller (EtherCAT
// ESC SYNC0 / PROFINET IRT isochronous signal) and the converter / drive.
// Shared by the RTL, tb/tb_sync_unit.v and sw/motion_node/sync_unit_regs.h
// (keep all three in step).
//
// Only address bits [6:2] are decoded (32 x 32-bit slots, 128 B).
// ---------------------------------------------------------------------------
`ifndef SYNC_UNIT_DEFINES_VH
`define SYNC_UNIT_DEFINES_VH

`define SYNC_BASE              32'h0000_4000

`define SYNC_REG_CTRL           8'h00  // rw  see SYNC_CTRL_* (FAULT_CLR / STATS_CLR are write-1 pulses)
`define SYNC_REG_STATUS         8'h04  // ro  see SYNC_ST_*
`define SYNC_REG_IRQ_ACK        8'h08  // wo  write bit0 = 1 to clear the cycle interrupt (reads 0)
`define SYNC_REG_CYCLE_NOM      8'h0C  // rw  expected SYNC0 period, clk cycles (SYNC0-loss watchdog)
`define SYNC_REG_CAPTURE_SHIFT  8'h10  // rw  clk cycles after SYNC0 at which feedback is captured + IRQ raised
`define SYNC_REG_LATE_LIMIT     8'h14  // rw  consecutive missed commits that latch SP_FAULT (min 1)
`define SYNC_REG_PLL_CFG        8'h18  // rw  [7:0] max PWM phase correction per SYNC0 cycle, clk cycles
                                       //     [15:8] max trim per PWM period, clk cycles (0 -> 1)
`define SYNC_REG_PHASE_TARGET   8'h1C  // rw  [15:0] wanted PWM phase at SYNC0, clk cycles
`define SYNC_REG_COMMIT         8'h20  // w: bit0 = 1 -> apply SP0..3 at next SYNC0; r: [0] commit pending
`define SYNC_REG_SP0            8'h24  // rw  setpoint shadow registers (applied at SYNC0)
`define SYNC_REG_SP1            8'h28
`define SYNC_REG_SP2            8'h2C
`define SYNC_REG_SP3            8'h30
`define SYNC_REG_FB0            8'h34  // ro  feedback captured at SYNC0 + CAPTURE_SHIFT
`define SYNC_REG_FB1            8'h38
`define SYNC_REG_FB2            8'h3C
`define SYNC_REG_FB3            8'h40
`define SYNC_REG_SYNC_TS        8'h44  // ro  timestamp (TS_NOW) of the last SYNC0 edge
`define SYNC_REG_SYNC_PERIOD    8'h48  // ro  last measured SYNC0 period, clk cycles
`define SYNC_REG_PERIOD_MIN     8'h4C  // ro  min / max measured period since STATS_CLR (jitter)
`define SYNC_REG_PERIOD_MAX     8'h50
`define SYNC_REG_CYCLE_CNT      8'h54  // ro  SYNC0 edges seen while enabled
`define SYNC_REG_LATE_CNT       8'h58  // ro  total SYNC0 edges with no commit (after the first commit)
`define SYNC_REG_COMMIT_LAT     8'h5C  // ro  clk cycles from SYNC0 to the last COMMIT write
`define SYNC_REG_COMMIT_LAT_MAX 8'h60  // ro  worst COMMIT latency since STATS_CLR (RTOS response time)
`define SYNC_REG_PHASE_ERR      8'h64  // ro  [15:0] signed PWM phase error measured at last SYNC0
`define SYNC_REG_TS_NOW         8'h68  // ro  free-running timestamp, clk cycles
`define SYNC_REG_ID             8'h7C  // ro  SYNC_ID_VALUE

`define SYNC_ID_VALUE          32'h5C0E_0001

// CTRL bits
`define SYNC_CTRL_EN         0   // unit enabled (timestamping, capture, commit, watchdogs)
`define SYNC_CTRL_PLL_EN     1   // steer the PWM carrier into phase with SYNC0
`define SYNC_CTRL_FAULT_CLR  2   // pulse: clear SP_FAULT / SYNC_LOST
`define SYNC_CTRL_IRQ_EN     3   // drive the irq output
`define SYNC_CTRL_STATS_CLR  4   // pulse: reset PERIOD_MIN/MAX, COMMIT_LAT_MAX, LATE_CNT

// STATUS bits
`define SYNC_ST_ACTIVE       0   // SYNC0 edges are being received
`define SYNC_ST_LOCKED       1   // PWM carrier phase-locked to SYNC0
`define SYNC_ST_SP_FAULT     2   // LATE_LIMIT consecutive cycles without a commit (latched)
`define SYNC_ST_SYNC_LOST    3   // no SYNC0 for 1.5 x CYCLE_NOM (latched)
`define SYNC_ST_IRQ          4   // cycle interrupt pending
`define SYNC_ST_COMMIT_PEND  5   // commit waiting for the next SYNC0
`define SYNC_ST_SP_VALID     6   // at least one commit has been applied since enable

`endif
