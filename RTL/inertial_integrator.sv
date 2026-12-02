module inertial_integrator(
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     vld,
    input  logic signed       [15:0] ptch_rt,
    input  logic signed       [15:0] AZ,
    output logic signed       [15:0] ptch
);

    localparam logic signed [15:0] PTCH_RT_OFFSET = 16'sh0050;
    localparam logic signed [15:0] AZ_OFFSET      = 16'sh00A0;

    logic signed [26:0] ptch_int;
    logic signed [15:0] ptch_rt_comp;
    logic signed [15:0] AZ_comp;

    logic signed [25:0] ptch_acc_product;
    logic signed [15:0] ptch_acc;

    logic signed [26:0] ptch_rt_comp_ext;
    logic signed [26:0] fusion_ptch_offset;

    // Gyro offset compensation
    assign ptch_rt_comp = ptch_rt - PTCH_RT_OFFSET;

    // Accel offset compensation
    assign AZ_comp      = AZ - AZ_OFFSET;

    // Calculate pitch from the accelerometer reading.
    assign ptch_acc_product = AZ_comp * $signed(327);

    assign ptch_acc = {
        {3{ptch_acc_product[25]}},
        ptch_acc_product[25:13]
    };

    // Scale the accumulator by 2^11 to produce the pitch output.
    assign ptch = ptch_int[26:11];

    // Sign-extend the 16-bit pitch rate to the 27-bit accumulator width.
    assign ptch_rt_comp_ext = {
        {11{ptch_rt_comp[15]}},
        ptch_rt_comp
    };

    // Slowly pull the integrated pitch toward the accelerometer pitch.
    always_comb begin
        if (ptch_acc > ptch)
            fusion_ptch_offset = 27'sd1024;
        else
            fusion_ptch_offset = -27'sd1024;
    end

    // Integrate only when a new inertial sample is valid.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            ptch_int <= 27'sd0;
        else if (vld)
            ptch_int <= ptch_int
                      - ptch_rt_comp_ext
                      + fusion_ptch_offset;
    end

endmodule
