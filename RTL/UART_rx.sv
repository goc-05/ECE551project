// UART receiver from HW3
module UART_rx (
    input  logic       RX,
    input  logic       clk,
    input  logic       rst_n,
    input  logic       clr_rdy,
    output logic [7:0] rx_data,
    output logic       rdy
);

    localparam logic [12:0] HALF_BAUD = 13'd2603;
    localparam logic [12:0] FULL_BAUD = 13'd5207;

    logic RX_ff1, RX_ff2, RX_ff3;
    logic RX_sync;

    logic [8:0]  rx_shft_reg;
    logic [12:0] baud_cnt;
    logic [3:0]  bit_cnt;

    logic start, receiving, shift, finished, set_rdy;

    typedef enum logic [1:0] {
        IDLE,
        START,
        RECEIVE
    } rx_state_t;

    rx_state_t state, nxt_state;

    // Synchronizer with asynchronous preset
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            RX_ff1 <= 1'b1;
        else
            RX_ff1 <= RX;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            RX_ff2 <= 1'b1;
        else
            RX_ff2 <= RX_ff1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            RX_ff3 <= 1'b1;
        else
            RX_ff3 <= RX_ff2;
    end

    assign RX_sync = RX_ff3;

    // Baud counter
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            baud_cnt <= 13'd0;
        else if (start)
            baud_cnt <= HALF_BAUD;
        else if (shift)
            baud_cnt <= FULL_BAUD;
        else if (receiving)
            baud_cnt <= baud_cnt - 1'b1;
    end

    assign shift = receiving && (baud_cnt == 13'd0);

    // RX shift register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rx_shft_reg <= 9'h1FF;
        else if (shift)
            rx_shft_reg <= {RX_sync, rx_shft_reg[8:1]};
    end

    assign rx_data = rx_shft_reg[7:0];

    // Bit counter
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            bit_cnt <= 4'd0;
        else if (start)
            bit_cnt <= 4'd0;
        else if (shift)
            bit_cnt <= bit_cnt + 4'd1;
    end

    assign finished = (bit_cnt == 4'd10);

    // Data ready flag
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rdy <= 1'b0;
        else if (start || clr_rdy)
            rdy <= 1'b0;
        else if (set_rdy)
            rdy <= 1'b1;
    end

    // RX FSM state flops
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= IDLE;
        else
            state <= nxt_state;
    end

    // RX FSM
    always_comb begin
        nxt_state = state;
        start     = 1'b0;
        receiving = 1'b0;
        set_rdy   = 1'b0;

        case (state)

            IDLE: begin
                if (!RX_sync)
                    nxt_state = START;
            end

            START: begin
                start     = 1'b1;
                nxt_state = RECEIVE;
            end

            RECEIVE: begin
                receiving = 1'b1;

                if (finished) begin
                    set_rdy   = 1'b1;
                    nxt_state = IDLE;
                end
            end

            default: nxt_state = IDLE;

        endcase
    end

endmodule
