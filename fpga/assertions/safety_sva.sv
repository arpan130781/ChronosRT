`timescale 1ns/1ps

// ChronosRT RTL safety invariants monitor.
// Implemented using registered prior-cycle state and clocked SystemVerilog immediate assertions
// for full compatibility with Verilator (--assert) and open-source simulation toolchains.
module safety_sva (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        soft_reset_i,
    input  logic [1:0]  safety_state_i,
    input  logic        override_active_i,
    input  logic [15:0] eff_duty_i,
    input  logic [15:0] req_duty_i,
    input  logic [15:0] safe_duty_i,
    input  logic [6:0]  live_faults_i,
    input  logic [6:0]  latched_faults_i,
    input  logic        clear_all_i,
    input  logic [6:0]  w1c_mask_i,
    input  logic        dl_ids_unique_i,
    input  logic        pwm_i
);
    localparam logic [1:0]  ST_INITIALIZE = 2'd0;
    localparam logic [1:0]  ST_NORMAL     = 2'd1;
    localparam logic [1:0]  ST_WARNING    = 2'd2;
    localparam logic [1:0]  ST_FAIL_SAFE  = 2'd3;
    localparam logic [15:0] MAX_DUTY      = 16'd1000;

    logic        have_prev_q;
    logic        prev_rst_n_q;
    logic        prev_soft_rst_q;
    logic [6:0]  prev_latched_q;
    logic [6:0]  prev_live_q;
    logic        prev_clear_all_q;
    logic [6:0]  prev_w1c_q;
    logic        prev_crit_q;
    logic [15:0] prev_eff_duty_q;
    logic        prev_prev_duty_valid_q;

    wire [15:0] safe_clamped   = (safe_duty_i > MAX_DUTY) ? MAX_DUTY : safe_duty_i;
    wire [15:0] req_clamped    = (req_duty_i  > MAX_DUTY) ? MAX_DUTY : req_duty_i;
    wire        crit_latched   = latched_faults_i[5] || (|latched_faults_i[3:0]);
    wire        crit_live_any  = live_faults_i[5]    || (|live_faults_i[3:0]);
    logic       prev_crit_live_q;

    always_ff @(posedge clk_sys) begin
        // Check reset output safety on cycles *after* synchronous reset was sampled low
        // (avoids false triggering at the exact edge where async reset arrives)
        if (!rst_n_sync) begin
            if (have_prev_q && !prev_rst_n_q) begin
                sva_reset_state: assert (safety_state_i == ST_INITIALIZE)
                    else $error("[SVA] safety_state must be ST_INITIALIZE while rst_n_sync=0");
                sva_reset_override: assert (override_active_i == 1'b1)
                    else $error("[SVA] override_active must be 1 while rst_n_sync=0");
                sva_reset_faults_zero: assert (latched_faults_i == 7'd0)
                    else $error("[SVA] latched_faults must clear while rst_n_sync=0");
            end
            prev_prev_duty_valid_q <= 1'b0;
        end else begin
            // Also verify synchronous reset took effect cleanly on the first active cycle after reset
            if (have_prev_q && !prev_rst_n_q) begin
                sva_post_reset_state: assert (safety_state_i == ST_INITIALIZE)
                    else $error("[SVA] safety_state must start in ST_INITIALIZE after reset");
                sva_post_reset_override: assert (override_active_i == 1'b1)
                    else $error("[SVA] override_active must be 1 right after reset");
            end
            // Invariant 1: Effective duty must never exceed 1000 (100.0%) and deadline IDs are unique
            sva_dl_ids_unique: assert (dl_ids_unique_i == 1'b1)
                else $error("[SVA] Duplicate active deadline job_id detected across deadline_monitor slots");
            sva_eff_duty_bounded: assert (eff_duty_i <= MAX_DUTY)
                else $error("[SVA] eff_duty=%0d exceeded MAX_DUTY=%0d", eff_duty_i, MAX_DUTY);

            // Targeted pipeline timing bound: un-cleared critical live fault latches in <= 1 clk_sys cycle
            if (have_prev_q && prev_rst_n_q && !prev_soft_rst_q && !prev_clear_all_q && prev_crit_live_q) begin
                sva_live_crit_latches_1cyc: assert (crit_latched == 1'b1)
                    else $error("[SVA] Active live critical fault failed to latch within 1 clock cycle");
            end

            // Invariant 2: INITIALIZE and FAIL_SAFE force override_active=1 and safe_clamped duty
            if (safety_state_i == ST_INITIALIZE || safety_state_i == ST_FAIL_SAFE) begin
                sva_safe_override_asserted: assert (override_active_i == 1'b1)
                    else $error("[SVA] override_active must be 1 in INITIALIZE/FAIL_SAFE");
                sva_safe_duty_forced: assert (eff_duty_i == safe_clamped)
                    else $error("[SVA] eff_duty=%0d != safe_clamped=%0d in override state",
                                eff_duty_i, safe_clamped);
            end

            // Invariant 3: NORMAL and WARNING follow clamped req_duty without override
            if (safety_state_i == ST_NORMAL || safety_state_i == ST_WARNING) begin
                sva_normal_no_override: assert (override_active_i == 1'b0)
                    else $error("[SVA] override_active must be 0 in NORMAL/WARNING");
                sva_normal_duty_tracks_req: assert (eff_duty_i == req_clamped)
                    else $error("[SVA] eff_duty=%0d != req_clamped=%0d in NORMAL/WARNING",
                                eff_duty_i, req_clamped);
            end

            // Invariant 4: Critical latched fault transitions FSM into FAIL_SAFE on next clock
            if (have_prev_q && prev_rst_n_q && !prev_soft_rst_q && prev_crit_q) begin
                sva_crit_forces_failsafe: assert (safety_state_i == ST_FAIL_SAFE)
                    else $error("[SVA] Critical fault at cycle t failed to drive FAIL_SAFE at t+1 (state=%0d)",
                                safety_state_i);
            end

            // Invariant 5: Sticky fault monotonicity (bits only clear via explicit clear_all or W1C)
            if (have_prev_q && prev_rst_n_q) begin
                for (int b = 0; b < 7; b++) begin
                    if (prev_latched_q[b] && !latched_faults_i[b]) begin
                        sva_sticky_clear_authorized: assert (
                            prev_clear_all_q || (prev_w1c_q[b] && !prev_live_q[b])
                        ) else $error("[SVA] Fault bit %0d cleared without clear_all or authorized W1C", b);
                    end
                end
            end

            // Invariant 6: Registered PWM boundary guarantees for constant 0% or 100% effective duty
            if (have_prev_q && prev_rst_n_q && prev_prev_duty_valid_q) begin
                if (prev_eff_duty_q == 16'd0) begin
                    sva_pwm_zero: assert (pwm_i == 1'b0)
                        else $error("[SVA] pwm_o high when prior eff_duty == 0");
                end else if (prev_eff_duty_q >= MAX_DUTY) begin
                    sva_pwm_full: assert (pwm_i == 1'b1)
                        else $error("[SVA] pwm_o low when prior eff_duty >= MAX_DUTY");
                end
            end

            prev_prev_duty_valid_q <= 1'b1;
        end

        have_prev_q      <= 1'b1;
        prev_rst_n_q     <= rst_n_sync;
        prev_soft_rst_q  <= soft_reset_i;
        prev_latched_q   <= latched_faults_i;
        prev_live_q      <= live_faults_i;
        prev_clear_all_q <= clear_all_i;
        prev_w1c_q       <= w1c_mask_i;
        prev_crit_q      <= crit_latched;
        prev_crit_live_q <= crit_live_any;
        prev_eff_duty_q  <= eff_duty_i;
    end
endmodule
