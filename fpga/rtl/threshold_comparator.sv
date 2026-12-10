`timescale 1ns/1ps

// Signed Q8.8 fixed-point temperature threshold and validity comparator.
// 1 LSB = 1/256 degC = 0.00390625 degC. 16'sh8000 is reserved as invalid sentinel.
module threshold_comparator (
    input  logic signed [15:0] temp_q8_8_i,
    input  logic signed [15:0] warn_thresh_i,
    input  logic signed [15:0] crit_thresh_i,
    input  logic signed [15:0] min_valid_i,
    input  logic signed [15:0] max_valid_i,
    input  logic               sensor_valid_i,
    output logic               sensor_invalid_o,
    output logic               temp_warn_o,
    output logic               temp_crit_o
);
    localparam logic signed [15:0] INVALID_SENTINEL = 16'sh8000;

    always_comb begin
        sensor_invalid_o = (!sensor_valid_i) ||
                           (temp_q8_8_i == INVALID_SENTINEL) ||
                           (temp_q8_8_i < min_valid_i) ||
                           (temp_q8_8_i > max_valid_i);

        temp_crit_o = (!sensor_invalid_o) && (temp_q8_8_i >= crit_thresh_i);
        temp_warn_o = (!sensor_invalid_o) && (temp_q8_8_i >= warn_thresh_i);
    end
endmodule
