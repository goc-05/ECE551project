module Auth_blk (
    input  logic       RX,
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rider_off,

    output logic       pwr_up
);

    logic [7:0] rx_data;
    logic       rx_rdy;
    logic       clr_rx_rdy;

    UART_rx iUART_rx (
        .RX      (RX),
        .clk     (clk),
        .rst_n   (rst_n),
        .clr_rdy (clr_rx_rdy),
        .rx_data (rx_data),
        .rdy     (rx_rdy)
    );

    auth_SM iAUTH_SM (
        .clk        (clk),
        .rst_n      (rst_n),
        .rx_data    (rx_data),
        .rx_rdy     (rx_rdy),
        .rider_off  (rider_off),
        .clr_rx_rdy (clr_rx_rdy),
        .pwr_up     (pwr_up)
    );

endmodule

// Authentication State Machine
module auth_SM (
    input  logic       clk,
    input  logic       rst_n,
    input  logic [7:0] rx_data,
    input  logic       rx_rdy,
    input  logic       rider_off,
    output logic       clr_rx_rdy,
    output logic       pwr_up
);

    localparam logic [7:0] START_CODE = 8'h47; // G
    localparam logic [7:0] STOP_CODE  = 8'h53; // S

     typedef enum logic [1:0] {
        POWER_OFF,
        POWER_ON,
        STOP_PENDING
    } auth_state_t;

    auth_state_t state, nxt_state;

    // Acknowledge received byte
    assign clr_rx_rdy = rx_rdy;

    // State flops
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= POWER_OFF;
        else
            state <= nxt_state;
    end

    // Next state logic
    always_comb begin
        nxt_state = state;

        case (state)

            POWER_OFF: begin
                if (rx_rdy && rx_data == START_CODE)
                    nxt_state = POWER_ON;
            end

            POWER_ON: begin
                if (rx_rdy && rx_data == STOP_CODE) begin
                    if (rider_off)
                        nxt_state = POWER_OFF;
                    else
                        nxt_state = STOP_PENDING;
                end
            end

            STOP_PENDING: begin
                if (rx_rdy && rx_data == START_CODE)
                    nxt_state = POWER_ON;
                else if (rider_off)
                    nxt_state = POWER_OFF;
            end

            default: nxt_state = POWER_OFF;

        endcase
    end

    // Moore output
    assign pwr_up = (state != POWER_OFF);

endmodule


