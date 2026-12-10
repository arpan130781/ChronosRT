`timescale 1ns/1ps

// Deterministic 4-state safety supervisor FSM with strict priority override arbitration.
module safety_fsm #(
    parameter int unsigned INIT_SETTLE_CYCLES = 2,
    parameter int unsigned MAX_DUTY           = 1000
) (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        supervisor_en_i,
    input  logic        soft_reset_i,
    input  logic        crit_fault_i,
    input  logic        temp_warn_i,
    input  logic [15:0] req_duty_i,
    input  logic [15:0] safe_duty_i,
    output logic [1:0]  safety_state_o,
    output logic        override_active_o,
    output logic [15:0] target_duty_o,
    output logic [7:0]  override_count_o
);
    typedef enum logic [1:0] {
        ST_INITIALIZE = 2'd0,
        ST_NORMAL     = 2'd1,
        ST_WARNING    = 2'd2,
        ST_FAIL_SAFE  = 2'd3
    } state_t;

    localparam logic [15:0] DUTY_CAP = MAX_DUTY[15:0];

    state_t      state_q;
    logic [15:0] settle_cnt_q;
    logic        prev_override_q;

    logic [15:0] req_clamped;
    logic [15:0] safe_clamped;

    always_comb begin
        req_clamped  = (req_duty_i > DUTY_CAP) ? DUTY_CAP : req_duty_i;
        safe_clamped = (safe_duty_i > DUTY_CAP) ? DUTY_CAP : safe_duty_i;
    end

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync || soft_reset_i) begin
            state_q         <= ST_INITIALIZE;
            settle_cnt_q    <= 16'd0;
            prev_override_q <= 1'b1;
            override_count_o <= 8'd0;
        end else begin
            // Strict state priority: FAIL_SAFE > INITIALIZE_SETTLE > WARNING > NORMAL
            if (crit_fault_i) begin
                state_q <= ST_FAIL_SAFE;
            end else if (state_q == ST_INITIALIZE) begin
                if (supervisor_en_i && (int'(settle_cnt_q) >= INIT_SETTLE_CYCLES)) begin
                    state_q <= temp_warn_i ? ST_WARNING : ST_NORMAL;
                end else if (supervisor_en_i) begin
                    settle_cnt_q <= settle_cnt_q + 16'd1;
                end
            end else if (temp_warn_i) begin
                state_q <= ST_WARNING;
            end else begin
                state_q <= ST_NORMAL;
            end

            if (override_active_o && !prev_override_q) begin
                if (override_count_o != 8'hFF) begin
                    override_count_o <= override_count_o + 8'd1;
                end
            end
            prev_override_q <= override_active_o;
        end
    end

    always_comb begin
        safety_state_o = state_q;
        case (state_q)
            ST_INITIALIZE,
            ST_FAIL_SAFE: begin
                override_active_o = 1'b1;
                target_duty_o     = safe_clamped;
            end
            ST_WARNING,
            ST_NORMAL: begin
                override_active_o = 1'b0;
                target_duty_o     = req_clamped;
            end
            default: begin
                override_active_o = 1'b1;
                target_duty_o     = safe_clamped;
            end
        endcase
    end
endmodule
