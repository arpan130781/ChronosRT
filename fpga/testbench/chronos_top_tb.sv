`timescale 1ns/1ps

// Verification wrapper binding safety_sva onto top without altering synthesizable RTL ports.
module chronos_top_tb #(
    parameter int unsigned TICK_CE_DIV         = 10,
    parameter int unsigned PWM_CE_DIV          = 1,
    parameter int unsigned INIT_SETTLE_CYCLES  = 2,
    parameter logic [15:0] DEFAULT_WDT_TIMEOUT = 16'd8,
    parameter logic [15:0] DEFAULT_DL_LIMIT    = 16'd4
) (
    input  logic        clk_sys,
    input  logic        rst_n_async,
    input  logic        spi_cs_n_i,
    input  logic        spi_sclk_i,
    input  logic        spi_mosi_i,
    output logic        spi_miso_o,
    output logic        pwm_o,
    output logic [1:0]  safety_state_o,
    output logic        override_active_o,
    output logic [6:0]  fault_flags_o
`ifdef CHRONOS_COSIM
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
    top #(
        .TICK_CE_DIV         (TICK_CE_DIV),
        .PWM_CE_DIV          (PWM_CE_DIV),
        .INIT_SETTLE_CYCLES  (INIT_SETTLE_CYCLES),
        .DEFAULT_WDT_TIMEOUT (DEFAULT_WDT_TIMEOUT),
        .DEFAULT_DL_LIMIT    (DEFAULT_DL_LIMIT)
    ) u_dut (
        .clk_sys           (clk_sys),
        .rst_n_async       (rst_n_async),
        .spi_cs_n_i        (spi_cs_n_i),
        .spi_sclk_i        (spi_sclk_i),
        .spi_mosi_i        (spi_mosi_i),
        .spi_miso_o        (spi_miso_o),
        .pwm_o             (pwm_o),
        .safety_state_o    (safety_state_o),
        .override_active_o (override_active_o),
        .fault_flags_o     (fault_flags_o)
`ifdef CHRONOS_COSIM
        ,
        .mmio_wr_en_i      (mmio_wr_en_i),
        .mmio_rd_en_i      (mmio_rd_en_i),
        .mmio_addr_i       (mmio_addr_i),
        .mmio_wdata_i      (mmio_wdata_i),
        .mmio_rdata_o      (mmio_rdata_o),
        .eff_duty_o        (eff_duty_o),
        .tick_ce_o         (tick_ce_o)
`endif
    );

    logic dl_ids_unique;
    always_comb begin
        dl_ids_unique = 1'b1;
        for (int i = 0; i < 8; i++) begin
            for (int j = i + 1; j < 8; j++) begin
                if (u_dut.u_deadline_mon.valid_q[i] && u_dut.u_deadline_mon.valid_q[j] &&
                    (u_dut.u_deadline_mon.job_id_q[i] == u_dut.u_deadline_mon.job_id_q[j])) begin
                    dl_ids_unique = 1'b0;
                end
            end
        end
    end

    safety_sva u_sva (
        .clk_sys          (clk_sys),
        .rst_n_sync       (u_dut.rst_n_sync),
        .soft_reset_i     (u_dut.soft_reset),
        .safety_state_i   (safety_state_o),
        .override_active_i(override_active_o),
        .eff_duty_i       (u_dut.eff_duty),
        .req_duty_i       (u_dut.req_duty),
        .safe_duty_i      (u_dut.safe_duty),
        .live_faults_i    (u_dut.live_faults),
        .latched_faults_i (u_dut.latched_faults),
        .clear_all_i      (u_dut.fault_clear || u_dut.soft_reset),
        .w1c_mask_i       (u_dut.w1c_mask),
        .dl_ids_unique_i  (dl_ids_unique),
        .pwm_i            (pwm_o)
    );
endmodule
