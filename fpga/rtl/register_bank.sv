`timescale 1ns/1ps

// Hardware/software register bank implementing the ChronosRT SPI register map.
module register_bank #(
    parameter logic [15:0] DEFAULT_WDT_TIMEOUT = 16'd50,
    parameter logic [15:0] DEFAULT_DL_LIMIT    = 16'd10
) (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        wr_en_i,
    input  logic        rd_en_i,
    input  logic [6:0]  addr_i,
    input  logic [15:0] wdata_i,
    output logic [15:0] rdata_o,

    // Configuration outputs
    output logic        supervisor_en_o,
    output logic        wdt_en_o,
    output logic        dl_en_o,
    output logic        sw_fault_o,
    output logic signed [15:0] temp_q8_8_o,
    output logic        sensor_valid_in_o,
    output logic [15:0] req_duty_o,
    output logic signed [15:0] warn_thresh_o,
    output logic signed [15:0] crit_thresh_o,
    output logic [15:0] safe_duty_o,
    output logic [15:0] wdt_timeout_o,
    output logic [15:0] dl_limit_o,

    // Single-cycle control strobes & job ID
    output logic        wdt_kick_o,
    output logic        task_start_o,
    output logic        task_done_o,
    output logic        fault_clear_o,
    output logic        soft_reset_o,
    output logic [7:0]  task_job_id_o,
    output logic [6:0]  w1c_mask_o,
    output logic        bus_err_pulse_o,

    // Live status inputs
    input  logic [1:0]  safety_state_i,
    input  logic        override_active_i,
    input  logic        temp_warn_live_i,
    input  logic        temp_crit_live_i,
    input  logic        sensor_invalid_live_i,
    input  logic        wdt_expired_live_i,
    input  logic [15:0] eff_duty_i,
    input  logic [6:0]  latched_faults_i,
    input  logic [15:0] diag_wdt_cnt_i,
    input  logic [7:0]  override_cnt_i,
    input  logic [15:0] heartbeat_age_i
);
    localparam logic [15:0] ID_VERSION_CONST = 16'h4301;
    localparam logic [15:0] INVALID_ADDR_RSP = 16'hDEAD;

    logic [15:0] ctrl_reg_q;
    logic signed [15:0] temp_in_q;
    logic        sensor_valid_q;
    logic [15:0] req_duty_q;
    logic signed [15:0] warn_thresh_q;
    logic signed [15:0] crit_thresh_q;
    logic [15:0] safe_duty_q;
    logic [15:0] wdt_timeout_q;
    logic [15:0] dl_limit_q;
    logic [7:0]  bus_err_cnt_q;

    function automatic logic is_valid_addr(input logic [6:0] a);
        case (a)
            7'h00, 7'h04, 7'h08, 7'h0C, 7'h10, 7'h14, 7'h18, 7'h1C,
            7'h20, 7'h24, 7'h28, 7'h2C, 7'h30, 7'h34, 7'h38, 7'h3C: return 1'b1;
            default: return 1'b0;
        endcase
    endfunction

    assign supervisor_en_o   = ctrl_reg_q[0];
    assign wdt_en_o          = ctrl_reg_q[1];
    assign dl_en_o           = ctrl_reg_q[2];
    assign sw_fault_o        = ctrl_reg_q[3];
    assign temp_q8_8_o       = temp_in_q;
    assign sensor_valid_in_o = sensor_valid_q;
    assign req_duty_o        = req_duty_q;
    assign warn_thresh_o     = warn_thresh_q;
    assign crit_thresh_o     = crit_thresh_q;
    assign safe_duty_o       = safe_duty_q;
    assign wdt_timeout_o     = wdt_timeout_q;
    assign dl_limit_o        = dl_limit_q;

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            ctrl_reg_q      <= 16'h0007; // Supervisor + WDT + Deadline monitor enabled
            temp_in_q       <= 16'sh1900; // 25.0 degC
            sensor_valid_q  <= 1'b1;
            req_duty_q      <= 16'd0;
            warn_thresh_q   <= 16'sh2D00; // 45.0 degC
            crit_thresh_q   <= 16'sh3700; // 55.0 degC
            safe_duty_q     <= 16'd1000;  // 100.0%
            wdt_timeout_q   <= DEFAULT_WDT_TIMEOUT;
            dl_limit_q      <= DEFAULT_DL_LIMIT;
            bus_err_cnt_q   <= 8'd0;
            wdt_kick_o      <= 1'b0;
            task_start_o    <= 1'b0;
            task_done_o     <= 1'b0;
            fault_clear_o   <= 1'b0;
            soft_reset_o    <= 1'b0;
            task_job_id_o   <= 8'd0;
            w1c_mask_o      <= 7'd0;
            bus_err_pulse_o <= 1'b0;
        end else begin
            wdt_kick_o      <= 1'b0;
            task_start_o    <= 1'b0;
            task_done_o     <= 1'b0;
            fault_clear_o   <= 1'b0;
            soft_reset_o    <= 1'b0;
            task_job_id_o   <= 8'd0;
            w1c_mask_o      <= 7'd0;
            bus_err_pulse_o <= 1'b0;

            if (rd_en_i && !is_valid_addr(addr_i)) begin
                bus_err_pulse_o <= 1'b1;
                if (bus_err_cnt_q != 8'hFF) begin
                    bus_err_cnt_q <= bus_err_cnt_q + 8'd1;
                end
            end

            if (wr_en_i) begin
                case (addr_i)
                    7'h00: ctrl_reg_q <= wdata_i;
                    7'h04: begin
                        if (ctrl_reg_q[15:8] == 8'hA5) begin
                            wdt_kick_o    <= wdata_i[0];
                            task_start_o  <= wdata_i[1];
                            task_done_o   <= wdata_i[2];
                            fault_clear_o <= wdata_i[3];
                            soft_reset_o  <= wdata_i[4];
                            task_job_id_o <= wdata_i[15:8];
                        end
                    end
                    7'h08: temp_in_q     <= $signed(wdata_i);
                    7'h0C: req_duty_q    <= wdata_i;
                    7'h14: warn_thresh_q <= $signed(wdata_i);
                    7'h18: crit_thresh_q <= $signed(wdata_i);
                    7'h1C: safe_duty_q   <= wdata_i;
                    7'h20: wdt_timeout_q <= wdata_i;
                    7'h24: dl_limit_q    <= wdata_i;
                    7'h2C: w1c_mask_o    <= wdata_i[6:0];
                    // Read-only registers silently ignore writes; invalid addresses raise BUS_ERR.
                    7'h10, 7'h28, 7'h30, 7'h34, 7'h38, 7'h3C: ;
                    default: begin
                        bus_err_pulse_o <= 1'b1;
                        if (bus_err_cnt_q != 8'hFF) begin
                            bus_err_cnt_q <= bus_err_cnt_q + 8'd1;
                        end
                    end
                endcase
            end
        end
    end

    always_comb begin
        case (addr_i)
            7'h00: rdata_o = ctrl_reg_q;
            7'h04: rdata_o = 16'h0000;
            7'h08: rdata_o = $unsigned(temp_in_q);
            7'h0C: rdata_o = req_duty_q;
            7'h10: rdata_o = eff_duty_i;
            7'h14: rdata_o = $unsigned(warn_thresh_q);
            7'h18: rdata_o = $unsigned(crit_thresh_q);
            7'h1C: rdata_o = safe_duty_q;
            7'h20: rdata_o = wdt_timeout_q;
            7'h24: rdata_o = dl_limit_q;
            7'h28: rdata_o = {
                9'd0,
                wdt_expired_live_i,
                sensor_invalid_live_i,
                temp_crit_live_i,
                temp_warn_live_i,
                override_active_i,
                safety_state_i
            };
            7'h2C: rdata_o = {9'd0, latched_faults_i};
            7'h30: rdata_o = diag_wdt_cnt_i;
            7'h34: rdata_o = {override_cnt_i, bus_err_cnt_q};
            7'h38: rdata_o = heartbeat_age_i;
            7'h3C: rdata_o = ID_VERSION_CONST;
            default: rdata_o = INVALID_ADDR_RSP;
        endcase
    end
endmodule
