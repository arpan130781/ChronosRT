`timescale 1ns/1ps

// Top-level ChronosRT FPGA Safety Supervisor integrating all digital subsystems.
module top #(
    parameter int unsigned TICK_CE_DIV         = 27000, // 27 MHz -> 1 kHz (override in fast sim)
    parameter int unsigned PWM_CE_DIV          = 1,
    parameter int unsigned INIT_SETTLE_CYCLES  = 2,
    parameter logic [15:0] DEFAULT_WDT_TIMEOUT = 16'd50,
    parameter logic [15:0] DEFAULT_DL_LIMIT    = 16'd10
) (
    input  logic        clk_sys,
    input  logic        rst_n_async,

    // Bit-level Mode-0 SPI slave interface
    input  logic        spi_cs_n_i,
    input  logic        spi_sclk_i,
    input  logic        spi_mosi_i,
    output logic        spi_miso_o,

    // Primary safety actuator & diagnostic outputs
    output logic        pwm_o,
    output logic [1:0]  safety_state_o,
    output logic        override_active_o,
    output logic [6:0]  fault_flags_o

`ifdef CHRONOS_COSIM
    // Optional synchronous 1-cycle MMIO register access for C++/Verilator co-simulation
    ,
    input  logic        mmio_wr_en_i,
    input  logic        mmio_rd_en_i,
    input  logic [6:0]  mmio_addr_i,
    input  logic [15:0] mmio_wdata_i,
    output logic [15:0] mmio_rdata_o,
    output logic [15:0] eff_duty_o,
    output logic        tick_ce_o
`endif
);
    logic        rst_n_sync;
    logic        tick_ce;
    logic        pwm_ce;

    logic        spi_wr_en, spi_rd_en;
    logic [6:0]  spi_addr;
    logic [15:0] spi_wdata;

    logic        bus_wr_en, bus_rd_en;
    logic [6:0]  bus_addr;
    logic [15:0] bus_wdata, bus_rdata;

    logic        supervisor_en, wdt_en, dl_en, sw_fault;
    logic signed [15:0] temp_q8_8, warn_thresh, crit_thresh;
    logic        sensor_valid_in;
    logic [15:0] req_duty, safe_duty, wdt_timeout, dl_limit;

    logic        wdt_kick, task_start, task_done, fault_clear, soft_reset;
    logic [7:0]  task_job_id;
    logic [6:0]  w1c_mask;
    logic        bus_err_pulse;

    logic        sensor_invalid_live, temp_warn_live, temp_crit_live;
    logic        wdt_expired_live, wdt_trip_pulse;
    logic [15:0] heartbeat_age, wdt_trip_cnt;
    logic        dl_miss_pulse;
    logic [6:0]  live_faults, latched_faults;
    logic        crit_fault_latched;

    logic [15:0] target_duty, eff_duty;
    logic [7:0]  override_cnt;
    logic [7:0]  status_echo;

    // Optional general-purpose event counter tracking completed safety overrides
    logic [15:0] unused_ovr_cnt;
    logic        unused_ovr_ovf;

    reset_sync u_reset_sync (
        .clk_sys     (clk_sys),
        .rst_n_async (rst_n_async),
        .rst_n_sync  (rst_n_sync)
    );

    clock_enable #(.DIV_COUNT(TICK_CE_DIV)) u_ce_tick (
        .clk_sys    (clk_sys),
        .rst_n_sync (rst_n_sync),
        .en_i       (1'b1),
        .ce_o       (tick_ce)
    );

    clock_enable #(.DIV_COUNT(PWM_CE_DIV)) u_ce_pwm (
        .clk_sys    (clk_sys),
        .rst_n_sync (rst_n_sync),
        .en_i       (1'b1),
        .ce_o       (pwm_ce)
    );

    assign status_echo = {4'hA, 2'b00, safety_state_o};

    spi_slave u_spi_slave (
        .clk_sys       (clk_sys),
        .rst_n_sync    (rst_n_sync),
        .spi_cs_n_i    (spi_cs_n_i),
        .spi_sclk_i    (spi_sclk_i),
        .spi_mosi_i    (spi_mosi_i),
        .spi_miso_o    (spi_miso_o),
        .status_echo_i (status_echo),
        .reg_wr_en_o   (spi_wr_en),
        .reg_rd_en_o   (spi_rd_en),
        .reg_addr_o    (spi_addr),
        .reg_wdata_o   (spi_wdata),
        .reg_rdata_i   (bus_rdata)
    );

`ifdef CHRONOS_COSIM
    assign bus_wr_en   = mmio_wr_en_i ? 1'b1 : spi_wr_en;
    assign bus_rd_en   = mmio_rd_en_i ? 1'b1 : spi_rd_en;
    assign bus_addr    = (mmio_wr_en_i || mmio_rd_en_i) ? mmio_addr_i : spi_addr;
    assign bus_wdata   = mmio_wr_en_i ? mmio_wdata_i : spi_wdata;
    assign mmio_rdata_o = bus_rdata;
    assign eff_duty_o   = eff_duty;
    assign tick_ce_o    = tick_ce;
`else
    assign bus_wr_en = spi_wr_en;
    assign bus_rd_en = spi_rd_en;
    assign bus_addr  = spi_addr;
    assign bus_wdata = spi_wdata;
`endif

    register_bank #(
        .DEFAULT_WDT_TIMEOUT (DEFAULT_WDT_TIMEOUT),
        .DEFAULT_DL_LIMIT    (DEFAULT_DL_LIMIT)
    ) u_reg_bank (
        .clk_sys               (clk_sys),
        .rst_n_sync            (rst_n_sync),
        .wr_en_i               (bus_wr_en),
        .rd_en_i               (bus_rd_en),
        .addr_i                (bus_addr),
        .wdata_i               (bus_wdata),
        .rdata_o               (bus_rdata),
        .supervisor_en_o       (supervisor_en),
        .wdt_en_o              (wdt_en),
        .dl_en_o               (dl_en),
        .sw_fault_o            (sw_fault),
        .temp_q8_8_o           (temp_q8_8),
        .sensor_valid_in_o     (sensor_valid_in),
        .req_duty_o            (req_duty),
        .warn_thresh_o         (warn_thresh),
        .crit_thresh_o         (crit_thresh),
        .safe_duty_o           (safe_duty),
        .wdt_timeout_o         (wdt_timeout),
        .dl_limit_o            (dl_limit),
        .wdt_kick_o            (wdt_kick),
        .task_start_o          (task_start),
        .task_done_o           (task_done),
        .fault_clear_o         (fault_clear),
        .soft_reset_o          (soft_reset),
        .task_job_id_o         (task_job_id),
        .w1c_mask_o            (w1c_mask),
        .bus_err_pulse_o       (bus_err_pulse),
        .safety_state_i        (safety_state_o),
        .override_active_i     (override_active_o),
        .temp_warn_live_i      (temp_warn_live),
        .temp_crit_live_i      (temp_crit_live),
        .sensor_invalid_live_i (sensor_invalid_live),
        .wdt_expired_live_i    (wdt_expired_live),
        .eff_duty_i            (eff_duty),
        .latched_faults_i      (latched_faults),
        .diag_wdt_cnt_i        (wdt_trip_cnt),
        .override_cnt_i        (override_cnt),
        .heartbeat_age_i       (heartbeat_age)
    );

    threshold_comparator u_thresh_cmp (
        .temp_q8_8_i      (temp_q8_8),
        .warn_thresh_i    (warn_thresh),
        .crit_thresh_i    (crit_thresh),
        .min_valid_i      (16'shEC00), // -20.0 degC
        .max_valid_i      (16'sh7800), // +120.0 degC
        .sensor_valid_i   (sensor_valid_in),
        .sensor_invalid_o (sensor_invalid_live),
        .temp_warn_o      (temp_warn_live),
        .temp_crit_o      (temp_crit_live)
    );

    watchdog u_watchdog (
        .clk_sys          (clk_sys),
        .rst_n_sync       (rst_n_sync),
        .wdt_en_i         (wdt_en && supervisor_en),
        .tick_ce_i        (tick_ce),
        .kick_i           (wdt_kick || soft_reset),
        .timeout_ticks_i  (wdt_timeout),
        .wdt_expired_o    (wdt_expired_live),
        .wdt_trip_pulse_o (wdt_trip_pulse),
        .heartbeat_age_o  (heartbeat_age),
        .trip_count_o     (wdt_trip_cnt)
    );

    deadline_monitor u_deadline_mon (
        .clk_sys      (clk_sys),
        .rst_n_sync   (rst_n_sync),
        .dl_en_i      (dl_en && supervisor_en && !soft_reset),
        .tick_ce_i    (tick_ce),
        .task_start_i (task_start),
        .task_done_i  (task_done),
        .job_id_i     (task_job_id),
        .dl_limit_i   (dl_limit),
        .dl_miss_o    (dl_miss_pulse)
    );

    assign live_faults = {
        bus_err_pulse,
        sw_fault,
        temp_warn_live,
        dl_miss_pulse,
        wdt_expired_live,
        sensor_invalid_live,
        temp_crit_live
    };

    fault_latch #(.WIDTH(7)) u_fault_latch (
        .clk_sys          (clk_sys),
        .rst_n_sync       (rst_n_sync),
        .live_faults_i    (live_faults),
        .clear_all_i      (fault_clear || soft_reset),
        .w1c_mask_i       (w1c_mask),
        .latched_faults_o (latched_faults)
    );

    // Critical mask excludes WARN_SEEN [4] and BUS_ERR [6]: bits [5], [3:0]
    assign crit_fault_latched = (latched_faults[5] || (|latched_faults[3:0]));

    safety_fsm #(
        .INIT_SETTLE_CYCLES (INIT_SETTLE_CYCLES),
        .MAX_DUTY           (1000)
    ) u_safety_fsm (
        .clk_sys           (clk_sys),
        .rst_n_sync        (rst_n_sync),
        .supervisor_en_i   (supervisor_en),
        .soft_reset_i      (soft_reset),
        .crit_fault_i      (crit_fault_latched),
        .temp_warn_i       (temp_warn_live),
        .req_duty_i        (req_duty),
        .safe_duty_i       (safe_duty),
        .safety_state_o    (safety_state_o),
        .override_active_o (override_active_o),
        .target_duty_o     (target_duty),
        .override_count_o  (override_cnt)
    );

    counter #(.WIDTH(16), .SATURATE(1'b1)) u_diagnostic_counter (
        .clk_sys    (clk_sys),
        .rst_n_sync (rst_n_sync),
        .clear_i    (soft_reset),
        .en_i       (wdt_trip_pulse),
        .load_i     (1'b0),
        .load_val_i (16'd0),
        .count_o    (unused_ovr_cnt),
        .overflow_o (unused_ovr_ovf)
    );

    pwm #(.PERIOD_STEPS(1000)) u_pwm (
        .clk_sys         (clk_sys),
        .rst_n_sync      (rst_n_sync),
        .ce_pwm_i        (pwm_ce),
        .pwm_en_i        (1'b1),
        .duty_req_i      (target_duty),
        .safe_override_i (override_active_o),
        .safe_duty_i     (safe_duty),
        .eff_duty_o      (eff_duty),
        .pwm_o           (pwm_o)
    );

    assign fault_flags_o = latched_faults;
endmodule
