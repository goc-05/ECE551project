module balance_cntrl #(
    parameter bit fast_sim = 1'b1,
    parameter bit PIPELINED = 1'b0
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               vld,
    input  logic signed [15:0] ptch,
    input  logic signed [15:0] ptch_rt,
    input  logic               pwr_up,
    input  logic               rider_off,
    input  logic        [11:0] steer_pot,
    input  logic               en_steer,

    output logic signed [11:0] lft_spd,
    output logic signed [11:0] rght_spd,
    output logic               too_fast
);

    wire signed [11:0] PID_cntrl;
    wire        [7:0]  ss_tmr;
    logic signed [11:0] math_pid;
    logic        [7:0]  math_timer;

    PID #(
        .fast_sim(fast_sim)
    ) iPID (
        .clk       (clk),
        .rst_n     (rst_n),
        .vld       (vld),
        .ptch      (ptch),
        .ptch_rt   (ptch_rt),
        .pwr_up    (pwr_up),
        .rider_off (rider_off),
        .ss_tmr    (ss_tmr),
        .PID_cntrl (PID_cntrl)
    );

    // End the PID path before the variable soft-start multiplier.
    if (PIPELINED) begin : gen_pid_pipe
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                math_pid   <= '0;
                math_timer <= '0;
            end else begin
                math_pid   <= PID_cntrl;
                math_timer <= ss_tmr;
            end
        end
    end else begin : gen_combinational_pid
        assign math_pid = PID_cntrl;
        assign math_timer = ss_tmr;
    end

    SegwayMath #(.PIPELINED(PIPELINED)) iSegwayMath (
        .PID_cntrl (math_pid),
        .ss_tmr    (math_timer),
        .steer_pot (steer_pot),
        .en_steer  (en_steer),
        .pwr_up    (pwr_up),
        .lft_spd   (lft_spd),
        .rght_spd  (rght_spd),
        .too_fast  (too_fast),
        .clk       (clk),
        .rst_n     (rst_n)
    );

endmodule
