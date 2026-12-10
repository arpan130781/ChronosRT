`timescale 1ns/1ps

// Reusable parameterized synchronous counter with optional saturation and overflow strobe.
module counter #(
    parameter int unsigned WIDTH    = 16,
    parameter bit          SATURATE = 1'b0
) (
    input  logic             clk_sys,
    input  logic             rst_n_sync,
    input  logic             clear_i,
    input  logic             en_i,
    input  logic             load_i,
    input  logic [WIDTH-1:0] load_val_i,
    output logic [WIDTH-1:0] count_o,
    output logic             overflow_o
);
    localparam logic [WIDTH-1:0] ALL_ONES = {WIDTH{1'b1}};

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync || clear_i) begin
            count_o    <= '0;
            overflow_o <= 1'b0;
        end else if (load_i) begin
            count_o    <= load_val_i;
            overflow_o <= 1'b0;
        end else if (en_i) begin
            if (count_o == ALL_ONES) begin
                overflow_o <= 1'b1;
                if (!SATURATE) begin
                    count_o <= '0;
                end
            end else begin
                count_o    <= count_o + {{(WIDTH-1){1'b0}}, 1'b1};
                overflow_o <= 1'b0;
            end
        end else begin
            overflow_o <= 1'b0;
        end
    end
endmodule
