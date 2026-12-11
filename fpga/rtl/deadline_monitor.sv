`timescale 1ns/1ps

// Parameterized associative multi-slot task deadline monitor supervising
// release-to-completion response times across up to NUM_SLOTS overlapping jobs.
// Uses explicit 8-bit job identifiers and retains expired-job markers until each
// overdue job actually completes, preventing late completions from evicting newer jobs.
module deadline_monitor #(
    parameter int unsigned NUM_SLOTS = 8
) (
    input  logic        clk_sys,
    input  logic        rst_n_sync,
    input  logic        dl_en_i,
    input  logic        tick_ce_i,
    input  logic        task_start_i,
    input  logic        task_done_i,
    input  logic [7:0]  job_id_i,
    input  logic [15:0] dl_limit_i,
    output logic        dl_miss_o
);
    localparam int unsigned COUNT_W = $clog2(NUM_SLOTS + 1);

    logic [15:0]                  tick_epoch_q;
    logic [COUNT_W-1:0]           count_q;
    logic [NUM_SLOTS-1:0]         valid_q;
    logic [NUM_SLOTS-1:0]         expired_q;
    logic [NUM_SLOTS-1:0][7:0]    job_id_q;
    logic [NUM_SLOTS-1:0][15:0]   rel_epoch_q;

    logic [15:0]                  next_epoch;
    logic [NUM_SLOTS-1:0]         done_match_raw;
    logic                         any_done_match;
    logic                         idle_self_complete;
    logic [NUM_SLOTS-1:0]         retire_slot_mask;
    logic [NUM_SLOTS-1:0]         shift_down;
    logic                         matched_seen;
    logic                         done_overdue;
    logic [NUM_SLOTS-1:0]         id_conflict_raw;
    logic                         id_collision;
    logic [NUM_SLOTS-1:0]         slot_exp_edge;
    logic [NUM_SLOTS-1:0]         slot_exp_updated;
    logic [COUNT_W-1:0]           post_retire_cnt;
    logic                         do_push;
    logic                         push_overflow;

    logic [COUNT_W-1:0]           count_next;
    logic [NUM_SLOTS-1:0]         valid_next;
    logic [NUM_SLOTS-1:0]         expired_next;
    logic [NUM_SLOTS-1:0][7:0]    job_id_next;
    logic [NUM_SLOTS-1:0][15:0]   rel_epoch_next;
    logic                         dl_miss_next;

    always_comb begin
        next_epoch = tick_ce_i ? (tick_epoch_q + 16'd1) : tick_epoch_q;

        for (int i = 0; i < int'(NUM_SLOTS); i++) begin
            done_match_raw[i] = task_done_i && valid_q[i] && (job_id_q[i] == job_id_i);
        end
        any_done_match     = |done_match_raw;
        idle_self_complete = task_start_i && task_done_i && !any_done_match;

        // Retire at most the oldest matching occupied slot for task_done_i.
        retire_slot_mask = '0;
        shift_down       = '0;
        matched_seen     = 1'b0;
        done_overdue     = 1'b0;
        for (int i = 0; i < int'(NUM_SLOTS); i++) begin
            if (done_match_raw[i] && !matched_seen) begin
                retire_slot_mask[i] = 1'b1;
                matched_seen        = 1'b1;
                if (expired_q[i] || ((tick_epoch_q - rel_epoch_q[i]) > dl_limit_i)) begin
                    done_overdue = 1'b1;
                end
            end
            shift_down[i] = matched_seen;
        end

        // Flag any surviving active job crossing dl_limit on tick_ce_i and retain it as expired.
        for (int i = 0; i < int'(NUM_SLOTS); i++) begin
            slot_exp_edge[i] = tick_ce_i && valid_q[i] && !retire_slot_mask[i] && !expired_q[i] &&
                               ((tick_epoch_q - rel_epoch_q[i]) >= dl_limit_i);
            slot_exp_updated[i] = expired_q[i] || slot_exp_edge[i];
        end

        // Reject duplicate active/expired job_id pushes to preserve unique outstanding IDs.
        for (int i = 0; i < int'(NUM_SLOTS); i++) begin
            id_conflict_raw[i] = valid_q[i] && !retire_slot_mask[i] && (job_id_q[i] == job_id_i);
        end
        id_collision = task_start_i && !idle_self_complete && (|id_conflict_raw);

        post_retire_cnt = matched_seen ? (count_q - COUNT_W'(1)) : count_q;
        do_push         = task_start_i && !idle_self_complete && !id_collision &&
                          (int'(post_retire_cnt) < int'(NUM_SLOTS));
        push_overflow   = task_start_i && !idle_self_complete && !id_collision &&
                          (int'(post_retire_cnt) >= int'(NUM_SLOTS));
        count_next      = do_push ? (post_retire_cnt + COUNT_W'(1)) : post_retire_cnt;

        for (int i = 0; i < int'(NUM_SLOTS); i++) begin
            if (do_push && (COUNT_W'(i) == post_retire_cnt)) begin
                valid_next[i]     = 1'b1;
                expired_next[i]   = 1'b0;
                job_id_next[i]    = job_id_i;
                rel_epoch_next[i] = next_epoch;
            end else if (shift_down[i]) begin
                if (i + 1 < int'(NUM_SLOTS)) begin
                    valid_next[i]     = valid_q[i + 1];
                    expired_next[i]   = slot_exp_updated[i + 1];
                    job_id_next[i]    = job_id_q[i + 1];
                    rel_epoch_next[i] = rel_epoch_q[i + 1];
                end else begin
                    valid_next[i]     = 1'b0;
                    expired_next[i]   = 1'b0;
                    job_id_next[i]    = 8'd0;
                    rel_epoch_next[i] = 16'd0;
                end
            end else begin
                valid_next[i]     = valid_q[i];
                expired_next[i]   = slot_exp_updated[i];
                job_id_next[i]    = job_id_q[i];
                rel_epoch_next[i] = rel_epoch_q[i];
            end
        end

        dl_miss_next = done_overdue || (|slot_exp_edge) || push_overflow || id_collision;
    end

    always_ff @(posedge clk_sys) begin
        if (!rst_n_sync || !dl_en_i) begin
            tick_epoch_q <= 16'd0;
            count_q      <= '0;
            valid_q      <= '0;
            expired_q    <= '0;
            job_id_q     <= '0;
            rel_epoch_q  <= '0;
            dl_miss_o    <= 1'b0;
        end else begin
            tick_epoch_q <= next_epoch;
            count_q      <= count_next;
            valid_q      <= valid_next;
            expired_q    <= expired_next;
            job_id_q     <= job_id_next;
            rel_epoch_q  <= rel_epoch_next;
            dl_miss_o    <= dl_miss_next;
        end
    end
endmodule
