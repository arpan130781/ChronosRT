`timescale 1ns/1ps

// Watchdog heartbeat monitor driven by synchronous tick clock-enable.
module watchdog (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        wdt_en_i,
    input  logic        tick_ce_i,
    input  logic        kick_i,
    input  logic [15:0] timeout_ticks_i,
    output logic        wdt_expired_o,
    output logic        wdt_trip_pulse_o,
    output logic [15:0] heartbeat_age_o,
    output logic [15:0] trip_count_o
);
    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync) begin
            heartbeat_age_o  <= 16'd0;
            wdt_expired_o    <= 1'b0;
            wdt_trip_pulse_o <= 1'b0;
            trip_count_o     <= 16'd0;
        end else begin
            wdt_trip_pulse_o <= 1'b0;

            if (!wdt_en_i) begin
                heartbeat_age_o <= 16'd0;
                wdt_expired_o   <= 1'b0;
            end else if (kick_i) begin
                heartbeat_age_o <= 16'd0;
                wdt_expired_o   <= 1'b0;
            end else if (tick_ce_i) begin
                if (timeout_ticks_i == 16'd0) begin
                    if (!wdt_expired_o) begin
                        wdt_trip_pulse_o <= 1'b1;
                        if (trip_count_o != 16'hFFFF) begin
                            trip_count_o <= trip_count_o + 16'd1;
                        end
                    end
                    wdt_expired_o <= 1'b1;
                end else if (heartbeat_age_o + 16'd1 >= timeout_ticks_i) begin
                    heartbeat_age_o <= timeout_ticks_i;
                    if (!wdt_expired_o) begin
                        wdt_trip_pulse_o <= 1'b1;
                        if (trip_count_o != 16'hFFFF) begin
                            trip_count_o <= trip_count_o + 16'd1;
                        end
                    end
                    wdt_expired_o <= 1'b1;
                end else begin
                    heartbeat_age_o <= heartbeat_age_o + 16'd1;
                end
            end
        end
    end
endmodule
