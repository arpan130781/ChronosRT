# FPGA SPI Register Map Specification

All registers are 16-bit wide, addressed by a 7-bit byte/word index (`addr[6:0]`) inside a **24-bit SPI Mode 0 (`CPOL=0`, `CPHA=0`, MSB-first)** frame:

- **Frame format (MOSI):** `[Bit 23: RW (1=Write, 0=Read)] [Bits 22..16: ADDR (7 bits)] [Bits 15..0: WDATA (16 bits)]`
- **Response format (MISO):** `[Byte 0: Status echo (0xA0 | {2'b0, safety_state})] [Bytes 1..2: RDATA (16 bits, valid on Read)]`
- **Invalid address handling:** Reads return `0xDEAD` and increment `DIAG_ERR_CNT`; writes are ignored and set `BUS_ERR` sticky bit.

| Addr | Name | Access | Reset Value | Description |
|---|---|---|---|---|
| `0x00` | `CTRL_REG` | `RW` | `0x0007` | `[0]` Enable supervisor, `[1]` Watchdog enable, `[2]` Deadline monitor enable, `[3]` Force software fault (`SW_FAULT`), `[15:8]` Magic key (`0xA5`) required for `CMD_CTRL` strobes |
| `0x04` | `CMD_CTRL` | `W1P` | `0x0000` | Write-1-pulse (requires `CTRL_REG[15:8] == 0xA5` or inline key): `[0]` Heartbeat kick (`WDT_KICK`), `[1]` Task start (`TASK_START`), `[2]` Task complete (`TASK_DONE`), `[3]` Fault latch clear (`FAULT_CLR`), `[4]` Soft FSM reset, `[7:5]` Reserved (`0`), `[15:8]` 8-bit `TASK_JOB_ID` associating release and completion events |
| `0x08` | `TEMP_IN` | `RW` | `0x1900` | Signed Q8.8 temperature input (`0x1900` = `25.0 °C`; `0x8000` = invalid sentinel) |
| `0x0C` | `REQ_DUTY` | `RW` | `0x0000` | Requested cooling duty from software controller (`0..1000` per-mille) |
| `0x10` | `EFF_DUTY` | `RO` | `0x03E8` | Effective duty actually driving PWM (`1000` in `INITIALIZE`/`FAIL_SAFE`) |
| `0x14` | `WARN_THRESH` | `RW` | `0x2D00` | Signed Q8.8 warning threshold (`0x2D00` = `45.0 °C`) |
| `0x18` | `CRIT_THRESH` | `RW` | `0x3700` | Signed Q8.8 critical threshold (`0x3700` = `55.0 °C`) |
| `0x1C` | `SAFE_DUTY` | `RW` | `0x03E8` | Safe override duty in `FAIL_SAFE` (`0x03E8` = `1000` = 100%) |
| `0x20` | `WDT_TIMEOUT` | `RW` | `0x0032` | Watchdog timeout in `ce_1khz` ticks (default `50` ms) |
| `0x24` | `DL_LIMIT` | `RW` | `0x000A` | Deadline monitor maximum allowed ticks (default `10` ms) |
| `0x28` | `STATUS` | `RO` | `0x0000` | `[1:0]` `safety_state` (`0=INIT,1=NORM,2=WARN,3=FAIL`), `[2]` `override_active`, `[3]` `temp_warn_live`, `[4]` `temp_crit_live`, `[5]` `sensor_invalid_live`, `[6]` `wdt_expired_live` |
| `0x2C` | `FAULT_FLAGS` | `RO`/`W1C` | `0x0000` | Latched faults: `[0]` `CRIT_OVERTEMP`, `[1]` `SENSOR_INVALID`, `[2]` `WDT_TIMEOUT`, `[3]` `DEADLINE_MISS`, `[4]` `WARN_SEEN`, `[5]` `SW_FAULT`, `[6]` `BUS_ERR` |
| `0x30` | `DIAG_WDT_CNT` | `RO` | `0x0000` | Count of watchdog timeout events since reset |
| `0x34` | `DIAG_OVF_ERR` | `RO` | `0x0000` | `[7:0]` Invalid SPI address error count, `[15:8]` Override activation count (saturating) |
| `0x38` | `HEARTBEAT_AGE`| `RO` | `0x0000` | Current elapsed `ce_1khz` ticks since last valid heartbeat kick |
| `0x3C` | `ID_VERSION` | `RO` | `0x4301` | Read-only signature (`0x4301` = ChronosRT RTL rev 0.1) |
