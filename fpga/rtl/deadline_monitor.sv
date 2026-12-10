`timescale 1ns/1ps

// Task deadline monitor measuring active cycles between task_start_i and task_done_i.
module deadline_monitor (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        dl_en_i,
    input  logic        tick_ce_i,
    input  logic        task_start_i,
    input  logic        task_done_i,
    input  logic [15:0] dl_limit_i,
    output logic        dl_miss_o
);
    logic        active_q;
    logic [15:0] elapsed_q;

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync || !dl_en_i) begin
            active_q  <= 1'b0;
            elapsed_q <= 16'd0;
            dl_miss_o <= 1'b0;
        end else begin
            dl_miss_o <= 1'b0;

            if (task_start_i && !task_done_i) begin
                active_q  <= 1'b1;
                elapsed_q <= 16'd0;
            end else if (task_done_i) begin
                if (active_q && (elapsed_q > dl_limit_i)) begin
                    dl_miss_o <= 1'b1;
                end
                active_q  <= 1'b0;
                elapsed_q <= 16'd0;
            end else if (active_q && tick_ce_i) begin
                if (elapsed_q >= dl_limit_i) begin
                    dl_miss_o <= 1'b1;
                end else begin
                    elapsed_q <= elapsed_q + 16'd1;
                end
            end
        end
    end
endmodule
