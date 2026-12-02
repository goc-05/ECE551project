module SPI_main (
    input  logic        clk,
    input  logic        rst_n,
    output logic        SS_n,
    output logic        SCLK,
    output logic        MOSI,
    input  logic        MISO,
    input  logic        wrt,
    input  logic [15:0] wt_data,
    output logic        done,
    output logic [15:0] rd_data
);

    // Internal Signals
    logic [3:0] SCLK_div;
    logic ld_SCLK;
    logic smpl;
    logic shft_imm;

    logic [15:0] shft_reg;
    logic MISO_smpl;
    logic init;
    logic shft;

    logic [3:0] bit_cntr;
    logic done15;
    logic set_done;

    // FSM States
    typedef enum logic [1:0] {
        IDLE,
        FRONT,
        TRANSFER,
        BACK
    } state_t;

    state_t state, nxt_state;


    // 1. SCLK Divider
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            SCLK_div <= 4'b1011;
        else if (ld_SCLK)
            SCLK_div <= 4'b1011;
        else
            SCLK_div <= SCLK_div + 1'b1;
    end

    assign SCLK = SCLK_div[3];

    assign smpl = (SCLK_div == 4'b0111);
    assign shft_imm = (SCLK_div == 4'b1111);


    // 2. MISO Sampling
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            MISO_smpl <= 1'b0;
        else if (smpl)
            MISO_smpl <= MISO;
    end


    // 3. 16-bit Shift Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            shft_reg <= 16'h0000;
        else if (init)
            shft_reg <= wt_data;
        else if (shft)
            shft_reg <= {shft_reg[14:0], MISO_smpl};
    end

    assign MOSI = shft_reg[15];
    assign rd_data = shft_reg;


    // 4. Bit Counter
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            bit_cntr <= 4'b0000;
        else if (init)
            bit_cntr <= 4'b0000;
        else if (shft)
            bit_cntr <= bit_cntr + 1'b1;
    end

    assign done15 = &bit_cntr;


    // 5. FSM State Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= IDLE;
        else
            state <= nxt_state;
    end


    // 6. FSM Next State and Output Logic
    always_comb begin

        // Default values
        nxt_state = state;
        init = 1'b0;
        shft = 1'b0;
        ld_SCLK = 1'b0;
        set_done = 1'b0;

        case (state)

            IDLE: begin
                ld_SCLK = 1'b1;

                if (wrt) begin
                    init = 1'b1;
                    nxt_state = FRONT;
                end
            end

            FRONT: begin
                // First SCLK falling edge:
                // do not shift the register
                if (shft_imm)
                    nxt_state = TRANSFER;
            end

            TRANSFER: begin
                // Shift on subsequent falling edges
                if (shft_imm)
                    shft = 1'b1;

                // Last MISO bit is sampled
                // on the 16th rising edge
                if (done15 && smpl)
                    nxt_state = BACK;
            end

            BACK: begin
                // Hold SCLK high and perform
                // the final shift
                if (SCLK_div == 4'b1011) begin
                    ld_SCLK = 1'b1;
                    shft = 1'b1;
                    set_done = 1'b1;
                    nxt_state = IDLE;
                end
            end

            default: begin
                nxt_state = IDLE;
                ld_SCLK = 1'b1;
            end

        endcase
    end


    // 7. Registered SS_n and done
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            SS_n <= 1'b1;
            done <= 1'b0;
        end
        else if (init) begin
            SS_n <= 1'b0;
            done <= 1'b0;
        end
        else if (set_done) begin
            SS_n <= 1'b1;
            done <= 1'b1;
        end
    end

endmodule
