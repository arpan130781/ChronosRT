`timescale 1ns/1ps

// 1000-step (0.1% resolution) synchronous PWM generator with safe-duty override.
module pwm #(
    parameter int unsigned PERIOD_STEPS = 1000
) (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        ce_pwm_i,
    input  logic        pwm_en_i,
    input  logic [15:0] duty_req_i,
    input  logic        safe_override_i,
    input  logic [15:0] safe_duty_i,
    output logic [15:0] eff_duty_o,
    output logic        pwm_o
);
    localparam logic [15:0] MAX_DUTY = PERIOD_STEPS[15:0];
    localparam logic [15:0] MAX_CNT  = (PERIOD_STEPS > 0) ? (PERIOD_STEPS[15:0] - 16'd1) : 16'd0;

    logic [15:0] cnt_q;
    logic [15:0] selected_raw;
    logic [15:0] selected_clamped;

    always_comb begin
        selected_raw     = safe_override_i ? safe_duty_i : duty_req_i;
        selected_clamped = (selected_raw > MAX_DUTY) ? MAX_DUTY : selected_raw;
    end

    assign eff_duty_o = selected_clamped;

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            cnt_q <= 16'd0;
            pwm_o <= 1'b0;
        end else begin
            if (ce_pwm_i) begin
                if (cnt_q >= MAX_CNT) begin
                    cnt_q <= 16'd0;
                end else begin
                    cnt_q <= cnt_q + 16'd1;
                end
            end
            pwm_o <= pwm_en_i && (cnt_q < selected_clamped);
        end
    end
endmodule
