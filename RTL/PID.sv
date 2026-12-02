module PID #(
    parameter bit fast_sim = 1'b1
    )(
    input logic signed [15:0] ptch,
    input logic signed [15:0] ptch_rt,

    input logic clk,
    input logic rst_n,
    input logic vld,
    input logic rider_off,
    input logic pwr_up,

    output logic [7:0] ss_tmr,
    output logic signed [11:0] PID_cntrl
);

    // Internal signals
    logic signed [9:0]  ptch_err_sat;
    logic signed [14:0] P_term;
    logic signed [14:0] I_term;
    logic signed [12:0] D_term;

    // Integrator signals
    logic signed [17:0] integrator;
    logic signed [17:0] err_ext;
    logic signed [17:0] integrator_sum;
    logic ov;

    // Extended P, I, D terms
    logic signed [15:0] P_term_ext;
    logic signed [15:0] I_term_ext;
    logic signed [15:0] D_term_ext;
    logic signed [15:0] sum;

    // Soft-start timer
    logic [26:0] long_tmr;
    logic [26:0] tmr_inc;

    // P coefficient = +9
    localparam signed [4:0] P_COEFF = 5'sh09;


    ////////////////////////////////////////////////////////////
    // 1. Saturate 16-bit ptch to signed 10-bit
    //    Range: -512 to +511
    ////////////////////////////////////////////////////////////

    assign ptch_err_sat =
            (!ptch[15] && |ptch[14:9]) ? 10'sh1FF :
            ( ptch[15] && ~&ptch[14:9]) ? 10'sh200 :
                                          ptch[9:0];


    ////////////////////////////////////////////////////////////
    // 2. P term
    //    P_term = ptch_err_sat * 9
    ////////////////////////////////////////////////////////////

    assign P_term = ptch_err_sat * P_COEFF;


    ////////////////////////////////////////////////////////////
    // 3. I term / Integrator design
    ////////////////////////////////////////////////////////////

    // Sign extend 10-bit pitch error to 18 bits
    assign err_ext = {{8{ptch_err_sat[9]}}, ptch_err_sat};

    // Candidate next integrator value
    assign integrator_sum = integrator + err_ext;

    // Signed overflow detection:
    // Same-sign operands producing an opposite-sign result
    assign ov = (~(integrator[17] ^ err_ext[17])) &
                ( integrator_sum[17] ^ integrator[17]);


    // Integrator register
    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n)
            integrator <= 18'sd0;

        else if (rider_off)
            integrator <= 18'sd0;

        else if (vld && !ov)
            integrator <= integrator_sum;

    end


    // I_term
    generate
    if (fast_sim) begin : gen_fast_sim

        // Fast simulation: use integrator[15:1].
        // Saturate if the result cannot fit in signed 15 bits.
        assign I_term =
            (!integrator[17] && |integrator[16:15]) ? 15'sh3FFF :
            ( integrator[17] && ~&integrator[16:15]) ? 15'sh4000 :
                                                      integrator[15:1];

        assign tmr_inc = 27'd256;

    end
    else begin : gen_normal_sim

        // Normal FPGA behavior: integrator / 64
        assign I_term =
            {{3{integrator[17]}}, integrator[17:6]};

        assign tmr_inc = 27'd1;

    end
endgenerate


    ////////////////////////////////////////////////////////////
    // 4. D term
    //    D_term = -(ptch_rt / 64)
    ////////////////////////////////////////////////////////////

    assign D_term = -(ptch_rt >>> 6);


    ////////////////////////////////////////////////////////////
    // 5. Sign extend P, I, D to 16 bits
    ////////////////////////////////////////////////////////////

    assign P_term_ext = {{1{P_term[14]}}, P_term};

    assign I_term_ext = {{1{I_term[14]}}, I_term};

    assign D_term_ext = {{3{D_term[12]}}, D_term};


    ////////////////////////////////////////////////////////////
    // 6. Add P + I + D
    ////////////////////////////////////////////////////////////

    assign sum = P_term_ext +
                 I_term_ext +
                 D_term_ext;


    ////////////////////////////////////////////////////////////
    // 7. Saturate 16-bit sum to signed 12-bit
    //    Range: -2048 to +2047
    ////////////////////////////////////////////////////////////

    assign PID_cntrl =
            (!sum[15] && |sum[14:11]) ? 12'sh7FF :
            ( sum[15] && ~&sum[14:11]) ? 12'sh800 :
                                         sum[11:0];


    ////////////////////////////////////////////////////////////
    // 8. Soft-start timer
    ////////////////////////////////////////////////////////////

    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n)
            long_tmr <= 27'h0000000;

        // Before balance control is powered up,
        // timer must remain zero
        else if (!pwr_up)
            long_tmr <= 27'h0000000;

        // Stop counting once ss_tmr reaches 8'hFF
        else if (!(&long_tmr[26:19]))
            long_tmr <= long_tmr + tmr_inc;

    end


    // Upper 8 bits form the soft-start timer output
    assign ss_tmr = long_tmr[26:19];


endmodule