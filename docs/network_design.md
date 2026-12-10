# Module F: Distributed Communication Modeling (Virtual CAN, SPI & UART)

---

## 1. Virtual Controller Area Network (`VirtualCanBus`)

### Architecture & Timing Model
- **Arbitration:** Standard 11-bit CAN ID (`0..2047`), lowest numeric identifier wins non-destructive arbitration whenever the bus becomes idle.
- **Non-Preemptive Frame Transmission:** An in-flight frame cannot be interrupted by a higher-priority arrival; a newly arriving `0x100` frame experiences at most one lower-priority frame blocking period $B_m$ before transmitting.
- **Frame Duration & Bit-Stuffing Approximation (Davis et al., 2007):**
  At nominal `500 kbps` ($2\,\mu\text{s/bit}$), a standard frame with `DLC` bytes ($0 \le \text{DLC} \le 8$) contains `47 + 8 * DLC` base bits (including 3-bit Interframe Space) plus worst-case bit stuffing:
  $$N_{\text{bits}}(\text{DLC}) = 47 + 8 \cdot \text{DLC} + \left\lfloor \frac{34 + 8 \cdot \text{DLC} - 1}{4} \right\rfloor$$
  For `DLC = 8`, $N_{\text{bits}} = 135\,\text{bits} \implies C_m = 270\,\mu\text{s}$.
- **Worst-Case Response Time (Davis et al., 2007):** `VirtualCanBus::analyze_davis_wcrt` computes priority level-$m$ busy periods and per-instance waiting times $w_m(q)$ including blocking $B_m$ and higher-priority interference.

---

## 2. Virtual SPI (`VirtualSpiBus`) & UART (`VirtualUartChannel`)

- **SPI Interface:** Models Mode 0 (`CPOL=0, CPHA=0`), configurable `sclk_hz` (default `2 MHz`), CS setup/hold delays, and ChronosRT's 24-bit `[RW:1][ADDR:7][DATA:16]` transaction protocol against `SafetySupervisorRef`, including `0xA5` magic-key guard and `0xDEAD` / `BUS_ERR` invalid-address behavior.
- **UART Interface:** Models 8N1 framing (`10 bits/byte`) at configurable baud rate (`115200 bps` default) with sequential serialization queueing (`busy_until_ns_`).

---

## 3. Limitations, Mitacs Relevance & Exercises

- **Limitations:** Message/transaction-level network models omit differential CANH/CANL physical-layer reflections, clock-oscillator crystal drift, electromagnetic bit-flip bursts, and SPI edge-level setup/hold metastability (bit-level SPI RTL verification is covered in Phases 5–6).
- **Interview Questions:**
  1. Why was Tindell's 1994 CAN response-time equation revised by Davis et al. (2007)?
  2. Why does a high-priority CAN frame (`0x100`) still incur bounded latency jitter under heavy background traffic (`0x600`)?
- **Exercises:**
  1. Inject `frame_error_retry_probability = 0.05` in `E11` and measure tail latency (`p99`) inflation across CAN priority classes.
  2. Couple `VirtualUartChannel` serialization time into `LoggerDevs` to measure diagnostic channel saturation at high sample rates.
