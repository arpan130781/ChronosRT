`timescale 1ns/1ps

// Synchronous Mode-0 (CPOL=0, CPHA=0) 24-bit SPI slave oversampled on clk_sys.
// MOSI frame: [23] RW (1=Write, 0=Read), [22:16] ADDR[6:0], [15:0] WDATA.
// MISO frame: [23:16] status_echo_i, [15:0] reg_rdata_i.
module spi_slave (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        spi_cs_n_i,
    input  logic        spi_sclk_i,
    input  logic        spi_mosi_i,
    output logic        spi_miso_o,
    input  logic [7:0]  status_echo_i,
    output logic        reg_wr_en_o,
    output logic        reg_rd_en_o,
    output logic [6:0]  reg_addr_o,
    output logic [15:0] reg_wdata_o,
    input  logic [15:0] reg_rdata_i
);
    logic [2:0] cs_sync_q;
    logic [2:0] sclk_sync_q;
    logic [1:0] mosi_sync_q;

    logic       cs_n_cur;
    logic       cs_fall;
    logic       sclk_rise;
    logic       sclk_fall;
    logic       mosi_cur;

    logic [4:0]  bit_cnt_q;
    logic        rw_q;
    logic [6:0]  addr_q;
    logic [14:0] wdata_shift_q;
    logic [6:0]  tx_byte0_q;
    logic [14:0] tx_rdata_q;

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            cs_sync_q   <= 3'b111;
            sclk_sync_q <= 3'b000;
            mosi_sync_q <= 2'b00;
        end else begin
            cs_sync_q   <= {cs_sync_q[1:0], spi_cs_n_i};
            sclk_sync_q <= {sclk_sync_q[1:0], spi_sclk_i};
            mosi_sync_q <= {mosi_sync_q[0], spi_mosi_i};
        end
    end

    assign cs_n_cur  = cs_sync_q[1];
    assign cs_fall   = (cs_sync_q[2:1] == 2'b10);
    assign sclk_rise = (!cs_n_cur) && (sclk_sync_q[2:1] == 2'b01);
    assign sclk_fall = (!cs_n_cur) && (sclk_sync_q[2:1] == 2'b10);
    assign mosi_cur  = mosi_sync_q[1];

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            bit_cnt_q     <= 5'd0;
            rw_q          <= 1'b0;
            addr_q        <= 7'd0;
            wdata_shift_q <= 15'd0;
            tx_byte0_q    <= 7'd0;
            tx_rdata_q    <= 15'd0;
            spi_miso_o    <= 1'b0;
            reg_wr_en_o   <= 1'b0;
            reg_rd_en_o   <= 1'b0;
            reg_addr_o    <= 7'd0;
            reg_wdata_o   <= 16'd0;
        end else begin
            reg_wr_en_o <= 1'b0;
            reg_rd_en_o <= 1'b0;

            if (cs_n_cur) begin
                bit_cnt_q  <= 5'd0;
                spi_miso_o <= 1'b0;
            end else if (cs_fall) begin
                bit_cnt_q  <= 5'd0;
                tx_byte0_q <= status_echo_i[6:0];
                spi_miso_o <= status_echo_i[7];
            end else if (sclk_rise) begin
                if (bit_cnt_q == 5'd0) begin
                    rw_q <= mosi_cur;
                end else if (bit_cnt_q <= 5'd7) begin
                    addr_q <= {addr_q[5:0], mosi_cur};
                    if (bit_cnt_q == 5'd7) begin
                        reg_addr_o  <= {addr_q[5:0], mosi_cur};
                        reg_rd_en_o <= !rw_q;
                    end
                end else if (bit_cnt_q <= 5'd23) begin
                    wdata_shift_q <= {wdata_shift_q[13:0], mosi_cur};
                    if (bit_cnt_q == 5'd23 && rw_q) begin
                        reg_wr_en_o <= 1'b1;
                        reg_addr_o  <= addr_q;
                        reg_wdata_o <= {wdata_shift_q[14:0], mosi_cur};
                    end
                end
                if (bit_cnt_q < 5'd24) begin
                    bit_cnt_q <= bit_cnt_q + 5'd1;
                end
            end else if (sclk_fall) begin
                if (bit_cnt_q < 5'd8) begin
                    tx_byte0_q <= {tx_byte0_q[5:0], 1'b0};
                    spi_miso_o <= tx_byte0_q[6];
                end else if (bit_cnt_q == 5'd8) begin
                    tx_rdata_q <= reg_rdata_i[14:0];
                    spi_miso_o <= reg_rdata_i[15];
                end else if (bit_cnt_q < 5'd24) begin
                    tx_rdata_q <= {tx_rdata_q[13:0], 1'b0};
                    spi_miso_o <= tx_rdata_q[14];
                end
            end
        end
    end
endmodule
