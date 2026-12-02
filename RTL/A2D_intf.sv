module A2D_intf (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        nxt,
    output logic [11:0] lft_ld,
    output logic [11:0] rght_ld,
    output logic [11:0] steer_pot,
    output logic [11:0] batt,
    output logic        SS_n,
    output logic        SCLK,
    output logic        MOSI,
    input  logic        MISO
);

    // SPI_main signals
    logic wrt;
    logic done;
    logic [15:0] wt_data;
    logic [15:0] rd_data;

    SPI_main iSPI_main (
        .clk(clk),
        .rst_n(rst_n),
        .SS_n(SS_n),
        .SCLK(SCLK),
        .MOSI(MOSI),
        .MISO(MISO),
        .wrt(wrt),
        .wt_data(wt_data),
        .done(done),
        .rd_data(rd_data)
    );

    // Round Robin Counter
    logic [1:0] rr_cnt;
    logic [2:0] chn_num;

    always_comb begin
        case (rr_cnt)
            2'd0:    chn_num = 3'd0;
            2'd1:    chn_num = 3'd4;
            2'd2:    chn_num = 3'd5;
            2'd3:    chn_num = 3'd6;
            default: chn_num = 3'd0;
        endcase
    end

    // FSM
    typedef enum logic [2:0] {
        IDLE,
        START_SELECT,
        WAIT_SELECT,
        START_READ,
        WAIT_READ,
        UPDATE
    } state_t;

    state_t state, next_state;

    logic update;

    // State register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= IDLE;
        else
            state <= next_state;
    end

    // Next state and output logic
    always_comb begin
        next_state = state;
        wrt = 1'b0;
        wt_data = 16'h0000;
        update = 1'b0;

        case (state)

            IDLE: begin
                if (nxt)
                    next_state = START_SELECT;
            end

            START_SELECT: begin
                wrt = 1'b1;
                wt_data = {2'b00, chn_num, 11'b0};
                next_state = WAIT_SELECT;
            end

            WAIT_SELECT: begin
                if (done)
                    next_state = START_READ;
            end

            START_READ: begin
                wrt = 1'b1;
                wt_data = 16'h0000;
                next_state = WAIT_READ;
            end

            WAIT_READ: begin
                if (done)
                    next_state = UPDATE;
            end

            UPDATE: begin
                update = 1'b1;
                next_state = IDLE;
            end

            default: next_state = IDLE;

        endcase
    end

    // Holding registers and Round Robin Counter
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_cnt <= 2'd0;
            lft_ld <= 12'h000;
            rght_ld <= 12'h000;
            steer_pot <= 12'h000;
            batt <= 12'h000;
        end
        else if (update) begin
            case (rr_cnt)
                2'd0: lft_ld <= rd_data[11:0];
                2'd1: rght_ld <= rd_data[11:0];
                2'd2: steer_pot <= rd_data[11:0];
                2'd3: batt <= rd_data[11:0];
                default: ;
            endcase

            rr_cnt <= rr_cnt + 2'd1;
        end
    end

endmodule
