`timescale 1ns/1ps

// Parameterized synchronous clock-enable pulse generator (single clock domain).
module clock_enable #(
    parameter int unsigned DIV_COUNT = 27000
) (
    input  logic clk_sys,
    input  logic rst_n_sync,
    input  logic en_i,
    output logic ce_o
);
    generate
        if (DIV_COUNT <= 1) begin : gen_pass
            always_ff @(posedge clk_sys) begin
                if (!rst_n_sync || !en_i) begin
                    ce_o <= 1'b0;
                end else begin
                    ce_o <= 1'b1;
                end
            end
        end else begin : gen_div
            localparam int unsigned W = $clog2(DIV_COUNT);
            localparam logic [W-1:0] CNT_MAX = W'(DIV_COUNT - 1);

            logic [W-1:0] cnt_q;

            always_ff @(posedge clk_sys) begin
                if (!rst_n_sync || !en_i) begin
                    cnt_q <= '0;
                    ce_o  <= 1'b0;
                end else if (cnt_q >= CNT_MAX) begin
                    cnt_q <= '0;
                    ce_o  <= 1'b1;
                end else begin
                    cnt_q <= cnt_q + W'(1);
                    ce_o  <= 1'b0;
                end
            end
        end
    endgenerate
endmodule
