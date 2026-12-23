# Non-Blocking 4-Way Set-Associative Cache Controller

A Verilog HDL implementation of a **16 KB, 4-way set-associative, write-back / write-allocate** non-blocking cache controller featuring out-of-order tagged transactions, line-level hazard stalling, Tree-PLRU replacement, and a 7-operation hardware cache maintenance FSM.

> **Status:** `[RTL Complete / Simulation-Verified / Synthesized — update status]`  
> **Tools:** Verilog HDL, Xilinx Vivado `[version]`

---

## Architecture Overview

| Parameter / Feature | Value / Implementation |
| :--- | :--- |
| **Total Capacity** | 16 KB (`128` sets × `4` ways × `32`-byte / `256`-bit lines) |
| **Data Array** | `512 × 256` bits (`131,072` bits total) |
| **Address Breakdown** | `20`-bit Tag \| `7`-bit Index \| `5`-bit Byte Offset |
| **Write Policy** | Write-back, write-allocate (full-line writes) |
| **Replacement Policy** | 3-bit Tree-PLRU per set |
| **Concurrency** | Non-blocking (hit-under-miss / miss-under-miss), `4`-bit tagged CPU request/response IDs |
| **In-Flight Buffers** | 16-entry memory request buffer (`mem_buf`), 16-entry writeback buffer (`wb_buf`) |
| **Hazard Control** | Same-line pending checks (`req_line_pending`, `req_line_wb_pending`) to prevent RAW/WAW/WAR hazards |

*(Note: Parameters such as `way_width`, `mem_id_width`, `wb_ind_width`, `mem_buf_depth`, and `wb_buf_depth` are declared in `advanced_cache_controller`, though the current implementation targets the fixed 4-way / 16-entry geometry above.)*

---

## Key Features

### Out-of-Order Request Handling
- Tracks outstanding read misses and writes in the 16-entry `mem_buf` and dirty evictions/flushes in the 16-entry `wb_buf`.
- Associates CPU transactions with `4`-bit request/response IDs so non-conflicting hits and misses can proceed while older misses are in flight.
- Stalls conflicting same-line accesses using `req_line_pending` and `req_line_wb_pending` to maintain ordering across reads and pending writebacks.

### Cache Maintenance FSM (`maint_req_op[2:0]`)

| Opcode | Operation | Scope |
| :---: | :--- | :--- |
| `3'b000` | Clean | All sets/ways |
| `3'b001` | Invalidate | All sets/ways |
| `3'b010` | Clean + Invalidate | All sets/ways |
| `3'b011` | Clean Line | Single address |
| `3'b100` | Invalidate Line | Single address |
| `3'b101` | Clean + Invalidate Line | Single address |
| `3'b110` | Drain / Fence | Flush `mem_buf` / `wb_buf` |
| `3'b111` | Invalid Opcode | Asserts `maint_resp_error` |

- Handles maintenance races against in-flight read misses by invalidating returning lines via `mem_resp_invalidated_now` and the pending-entry invalidate flag.

---

## Interface Summary

- **CPU Side:** Request write control (`cpu_req_write`), `4`-bit request/response IDs, response valid (`cpu_resp_valid`), and `256`-bit read data (`cpu_resp_rdata`). *(Add full port table from module header.)*
- **Memory Side:** Command valid (`mem_cmd_valid`), write control (`mem_req_write`), writeback data (`mem_req_wdata`), response valid (`mem_resp_valid`), and error flag (`mem_resp_error`).
- **Maintenance Side:** Operation selector (`maint_req_op[2:0]`), completion valid (`maint_resp_valid`), and error indicator (`maint_resp_error`).

---

## Repository Structure

```text
├── src/
│   └── advanced_cache_controller.v    # Main cache controller RTL (update path)
├── sim/
│   └── [testbench_name].v             # Testbench (update path)
└── README.md
```

---

## Simulation & Verification

1. Open Xilinx Vivado and create a new RTL project targeting `[FPGA Part / Board]`.
2. Add the RTL source (`advanced_cache_controller.v`) and simulation testbench (`[testbench_name].v`).
3. Run Behavioral Simulation and verify the following scenarios:
   - `[x]` Cold misses, read/write hits, and dirty victim evictions
   - `[x]` Hit-under-miss / miss-under-miss out-of-order completion
   - `[x]` Same-line hazard stalling (`req_line_pending`, `req_line_wb_pending`)
   - `[x]` Writeback buffer saturation and maintenance races against in-flight reads
   - `[ ]` `[Add any additional testbench corner cases verified]`

### Synthesis & Timing Results *(fill from Vivado reports)*

| Metric | Value |
| :--- | :--- |
| **Target Device** | `[FPGA Part, e.g., xc7a100tcsg324-1]` |
| **Clock Frequency ($F_{\max}$)** | `[X MHz]` |
| **LUTs / Flip-Flops** | `[LUTs] / [FFs]` |
| **BRAM / Distributed RAM** | `[Value]` |

---

## Current Design Constraints & Planned Improvements

- **Full-line writes only:** Write misses replace the entire `256`-bit line; byte-enable (`wstrb`) masking is not yet implemented.
- **No ready/valid backpressure:** `mem_cmd_valid`, `cpu_resp_valid`, and `maint_resp_valid` assume downstream acceptance without `*_ready` handshakes; AXI-style handshaking is planned.
- **Full parameterization & reset cleanup:** Replace unrolled 4-way / 16-entry branches with `for` loops, fix the `wb_buf` reset loop bound (`wb_buf_depth`), and separate the pending-read invalidate flag from `wb_idx` bit-aliasing.
- **Dirty refill & error-handling robustness:** Stall/buffer refills instead of skipping cache installation when `wb_buf_full` is asserted during a dirty-victim read miss; add retry limits and `maint_resp_error` reporting for `3'b000`, `3'b010`, and `3'b110`.
- **BRAM inference:** Convert combinational 4-way reads on `cache_data` and asynchronous resets on `valid_array`/`dirty_array` to synchronous read/reset paths for dense FPGA BRAM mapping.
