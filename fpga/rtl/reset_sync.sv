`timescale 1ns/1ps

// Two-stage active-low reset synchronizer (async assert, synchronous deassert).
module reset_sync (
    input  logic clk_sys,
    input  logic rst_n_async,
    output logic rst_n_sync
);
    logic [1:0] sync_ff;

    always_ff @(posedge clk_sys or negedge rst_n_async) begin
        if (!rst_n_async) begin
            sync_ff <= 2'b00;
        end else begin
            sync_ff <= {sync_ff[0], 1'b1};
        end
    end

    assign rst_n_sync = sync_ff[1];
endmodule
