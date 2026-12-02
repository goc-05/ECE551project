
module UART_tx (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       trmt,
    input  logic [7:0] tx_data,
    output logic       TX,
    output logic       tx_done
);

    // 50 MHz / 9600 baud = 5208 clocks per bit
    localparam logic [12:0] BAUD_MAX = 13'd5207;

    typedef enum logic {
        IDLE,
        TRANSMIT
    } state_t;

    state_t state, nxt_state;

    logic [8:0]  tx_shft_reg;
    logic [12:0] baud_cnt;
    logic [3:0]  bit_cnt;

    logic load, transmitting, shift, set_done;

    assign TX = tx_shft_reg[0];

    assign shift = transmitting &&
                   (baud_cnt == BAUD_MAX);

    // State register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= IDLE;
        else
            state <= nxt_state;
    end

    // Datapath
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_shft_reg <= 9'h1FF;
            baud_cnt    <= 13'd0;
            bit_cnt     <= 4'd0;
            tx_done     <= 1'b0;
        end
        else if (load) begin
            tx_shft_reg <= {tx_data, 1'b0};
            baud_cnt    <= 13'd0;
            bit_cnt     <= 4'd0;
            tx_done     <= 1'b0;
        end
        else if (transmitting) begin
            if (shift) begin
                tx_shft_reg <= {1'b1, tx_shft_reg[8:1]};
                baud_cnt    <= 13'd0;
                bit_cnt     <= bit_cnt + 4'd1;
            end
            else begin
                baud_cnt <= baud_cnt + 13'd1;
            end

            if (set_done)
                tx_done <= 1'b1;
        end
    end

    // FSM
    always_comb begin
        nxt_state    = state;
        load         = 1'b0;
        transmitting = 1'b0;
        set_done     = 1'b0;

        case (state)
            IDLE: begin
                if (trmt) begin
                    load      = 1'b1;
                    nxt_state = TRANSMIT;
                end
            end

            TRANSMIT: begin
                transmitting = 1'b1;

                if (shift && (bit_cnt == 4'd9)) begin
                    set_done  = 1'b1;
                    nxt_state = IDLE;
                end
            end

            default: nxt_state = IDLE;
        endcase
    end

endmodule
