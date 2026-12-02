module PWM11 (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [10:0] duty,
    output logic        PWM1,
    output logic        PWM2,
    output logic        PWM_synch,
    output logic        ovr_I_blank
);
    localparam [10:0] NONOVERLAP = 11'h040;

    logic [10:0] cnt;
    logic [11:0] duty_plus_nonoverlap;   // 12-bit so the sum can't wrap

    assign duty_plus_nonoverlap = {1'b0, duty} + {1'b0, NONOVERLAP};

    // 11-bit free-running counter
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cnt <= 11'h000;
        else
            cnt <= cnt + 11'h001;
    end

    // PWM1: high from NONOVERLAP to duty (reset has priority over set)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            PWM1 <= 1'b0;
        else if (cnt >= duty)
            PWM1 <= 1'b0;
        else if (cnt >= NONOVERLAP)
            PWM1 <= 1'b1;
    end

    // PWM2: high from duty+NONOVERLAP to 2047 (reset has priority over set)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            PWM2 <= 1'b0;
        else if (&cnt)
            PWM2 <= 1'b0;
        else if ({1'b0, cnt} >= duty_plus_nonoverlap)
            PWM2 <= 1'b1;
    end

    assign PWM_synch = ~|cnt;

    // Blank over-current for 128 clks after each PWM edge
    assign ovr_I_blank =
        ((cnt > NONOVERLAP) && (cnt < NONOVERLAP + 12'd128)) ||
        (({1'b0, cnt} > duty_plus_nonoverlap) &&
         ({1'b0, cnt} < duty_plus_nonoverlap + 12'd128));

endmodule