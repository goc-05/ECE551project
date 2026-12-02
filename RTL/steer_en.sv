module steer_en #(
    parameter bit fast_sim = 1'b1
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [11:0] lft_ld,
    input  logic [11:0] rght_ld,
    output logic        en_steer,
    output logic        rider_off
);

    localparam logic [12:0] MIN_RIDER_WT  = 13'h200;
    localparam logic [12:0] WT_HYSTERESIS = 13'h040;

    logic [12:0] sum;
    logic [11:0] diff;

    logic [12:0] quarter_sum;
    logic [16:0] sum_times_15;
    logic [12:0] fifteen_sixteenths_sum;

    logic sum_gt_min;
    logic sum_lt_min;
    logic diff_gt_1_4;
    logic diff_gt_15_16;

    logic [25:0] tmr;
    logic        tmr_full;
    logic        clr_tmr;

    // The sum needs 13 bits because both load-cell inputs are 12 bits.
    assign sum = {1'b0, lft_ld} + {1'b0, rght_ld};

    // Absolute difference between the left and right load cells.
    assign diff = (lft_ld >= rght_ld)
                ? (lft_ld - rght_ld)
                : (rght_ld - lft_ld);

    // Hysteresis around the minimum rider-weight threshold.
    assign sum_gt_min = sum > (MIN_RIDER_WT + WT_HYSTERESIS);
    assign sum_lt_min = sum < (MIN_RIDER_WT - WT_HYSTERESIS);

    // Compare the absolute load difference with 1/4 of the total load.
    assign quarter_sum = sum >> 2;
    assign diff_gt_1_4 = {1'b0, diff} > quarter_sum;

    // Compute floor(15 * sum / 16). The widened intermediate prevents
    // overflow when multiplying the 13-bit sum by 15.
    assign sum_times_15 = ({4'b0000, sum} << 4) - {4'b0000, sum};
    assign fifteen_sixteenths_sum = sum_times_15[16:4];
    assign diff_gt_15_16 =
        {1'b0, diff} > fifteen_sixteenths_sum;

    // At 50 MHz, 2^26 clock cycles are approximately 1.34 seconds.
    // For fast simulation, only the low 15 bits are checked.
    assign tmr_full = fast_sim ? &tmr[14:0] : &tmr[25:0];

    // The state machine clears the timer whenever the rider is absent or
    // not sufficiently balanced. Saturating at full prevents wraparound.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            tmr <= 26'd0;
        else if (clr_tmr)
            tmr <= 26'd0;
        else if (!tmr_full)
            tmr <= tmr + 26'd1;
    end

    steer_en_SM iSM (
        .clk           (clk),
        .rst_n         (rst_n),
        .tmr_full      (tmr_full),
        .sum_gt_min    (sum_gt_min),
        .sum_lt_min    (sum_lt_min),
        .diff_gt_1_4   (diff_gt_1_4),
        .diff_gt_15_16 (diff_gt_15_16),
        .clr_tmr       (clr_tmr),
        .en_steer      (en_steer),
        .rider_off     (rider_off)
    );

endmodule
