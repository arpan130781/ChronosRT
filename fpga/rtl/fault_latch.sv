`timescale 1ns/1ps

// Sticky fault flag latch supporting clear-all (retaining active faults) and per-bit W1C.
module fault_latch #(
    parameter int unsigned WIDTH = 7
) (
    input  logic             clk_sys,
    input  logic             rst_n_sync,
    input  logic [WIDTH-1:0] live_faults_i,
    input  logic             clear_all_i,
    input  logic [WIDTH-1:0] w1c_mask_i,
    output logic [WIDTH-1:0] latched_faults_o
);
    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            latched_faults_o <= '0;
        end else if (clear_all_i) begin
            // Clear resolved faults while preserving any persistent live fault conditions.
            latched_faults_o <= live_faults_i;
        end else begin
            latched_faults_o <= (latched_faults_o & ~w1c_mask_i) | live_faults_i;
        end
    end
endmodule
