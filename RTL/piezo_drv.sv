module piezo_drv #(
    parameter FAST_SIM = 1'b1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic en_steer,
    input  logic too_fast,
    input  logic batt_low,
    output logic piezo,
    output logic piezo_n
);


//Note selection
logic [1:0] note_sel;
logic play_note;
logic new_note;

//Frequency generator
logic [15:0] freq_cnt;
logic [15:0] half_period;
logic wave;

localparam int FREQ_STEP = FAST_SIM ? 64 : 1;

//Note duration counter
logic [24:0] note_cnt;
logic [24:0] note_duration;
logic [1:0] duration_sel;
logic note_done;

localparam logic [24:0] NOTE_STEP = FAST_SIM ? 25'd64 : 25'd1;


//Repeat timer
logic [27:0] repeat_cnt;
logic repeat_en;
logic restart_repeat;
logic repeat_done;

localparam logic [27:0] REPEAT_CYCLES = 28'd150000000;
localparam logic [27:0] REPEAT_STEP = FAST_SIM ? 28'd64 : 28'd1;

//Detect end of repeat interval
assign repeat_done = repeat_en &&
                     (repeat_cnt >= REPEAT_CYCLES - REPEAT_STEP);

//Repeat counter
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        repeat_cnt <= 28'd0;

    else if (!repeat_en || restart_repeat || repeat_done)
        repeat_cnt <= 28'd0;

    else
        repeat_cnt <= repeat_cnt + REPEAT_STEP;
end

//Select note duration
always_comb begin
    case (duration_sel)
        2'd0: note_duration = 25'd8388608;  // 2^23
        2'd1: note_duration = 25'd12582912; // 2^23 + 2^22
        2'd2: note_duration = 25'd4194304;  // 2^22
        2'd3: note_duration = 25'd16777216; // 2^24
        default: note_duration = 25'd8388608;
    endcase
end

//Detect end of note
assign note_done = play_note &&
                   (note_cnt >= note_duration - NOTE_STEP);

//Count note duration
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        note_cnt <= 25'd0;

    else if (!play_note || new_note || note_done)
        note_cnt <= 25'd0;

    else
        note_cnt <= note_cnt + NOTE_STEP;
end


// Select note frequency
always_comb begin
    case (note_sel)
        2'd0: half_period = 16'd15944; // G6
        2'd1: half_period = 16'd11945; // C7
        2'd2: half_period = 16'd9480;  // E7
        2'd3: half_period = 16'd7972;  // G7
        default: half_period = 16'd15944;
    endcase
end

//Frequency counter
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        freq_cnt <= 16'd0;
        wave <= 1'b0;
    end
    else if (!play_note || new_note) begin
        freq_cnt <= 16'd0;
        wave <= 1'b0;
    end
    else if (freq_cnt + FREQ_STEP >= half_period) begin
        freq_cnt <= 16'd0;
        wave <= ~wave;
    end
    else
        freq_cnt <= freq_cnt + FREQ_STEP;
end

// Differential output
assign piezo = play_note ? wave : 1'b0;
assign piezo_n = play_note ? ~wave : 1'b0;

//FSM States
typedef enum logic [1:0] {
    IDLE,
    PLAY,
    WAIT
} state_t;

state_t state;

//Playback modes
typedef enum logic [1:0] {
    MODE_NONE,
    MODE_NORMAL,
    MODE_BATTERY,
    MODE_FAST
} mode_t;

mode_t requested_mode;
mode_t active_mode;

logic [2:0] note_idx;


//Input priority
always_comb begin
    if (too_fast)
        requested_mode = MODE_FAST;
    else if (batt_low)
        requested_mode = MODE_BATTERY;
    else if (en_steer)
        requested_mode = MODE_NORMAL;
    else
        requested_mode = MODE_NONE;
end


//Select note and duration
always_comb begin
    note_sel = 2'd0;
    duration_sel = 2'd0;

    case (active_mode)

        MODE_NORMAL: begin
            case (note_idx)
                3'd0: note_sel = 2'd0; // G6
                3'd1: note_sel = 2'd1; // C7
                3'd2: note_sel = 2'd2; // E7
                3'd3: begin
                    note_sel = 2'd3;   // G7
                    duration_sel = 2'd1;
                end
                3'd4: begin
                    note_sel = 2'd2;   // E7
                    duration_sel = 2'd2;
                end
                3'd5: begin
                    note_sel = 2'd3;   // G7
                    duration_sel = 2'd3;
                end
                default: note_sel = 2'd0;
            endcase
        end

        MODE_FAST: begin
            case (note_idx)
                3'd0: note_sel = 2'd0; // G6
                3'd1: note_sel = 2'd1; // C7
                3'd2: note_sel = 2'd2; // E7
                default: note_sel = 2'd0;
            endcase
        end

        MODE_BATTERY: begin
            case (note_idx)
                3'd0: begin
                    note_sel = 2'd3;   // G7
                    duration_sel = 2'd3;
                end
                3'd1: begin
                    note_sel = 2'd2;   // E7
                    duration_sel = 2'd2;
                end
                3'd2: begin
                    note_sel = 2'd3;   // G7
                    duration_sel = 2'd1;
                end
                3'd3: note_sel = 2'd2; // E7
                3'd4: note_sel = 2'd1; // C7
                3'd5: note_sel = 2'd0; // G6
                default: note_sel = 2'd0;
            endcase
        end

        default: note_sel = 2'd0;

    endcase
end


//Counter control
assign play_note = (state == PLAY);

assign repeat_en = (state != IDLE) &&
                   (active_mode == MODE_NORMAL ||
                    active_mode == MODE_BATTERY);


//FSM
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state <= IDLE;
        active_mode <= MODE_NONE;
        note_idx <= 3'd0;
        new_note <= 1'b0;
        restart_repeat <= 1'b0;
    end
    else begin
        new_note <= 1'b0;
        restart_repeat <= 1'b0;

        //Stop when all inputs are inactive
        if (requested_mode == MODE_NONE) begin
            state <= IDLE;
            active_mode <= MODE_NONE;
            note_idx <= 3'd0;
            restart_repeat <= 1'b1;
        end

        //Too fast has highest priority
        else if (requested_mode == MODE_FAST &&
                 active_mode != MODE_FAST) begin
            state <= PLAY;
            active_mode <= MODE_FAST;
            note_idx <= 3'd0;
            new_note <= 1'b1;
            restart_repeat <= 1'b1;
        end

        //Switch mode after too_fast is cleared
        else if (active_mode == MODE_FAST &&
                 requested_mode != MODE_FAST) begin
            state <= PLAY;
            active_mode <= requested_mode;
            note_idx <= 3'd0;
            new_note <= 1'b1;
            restart_repeat <= 1'b1;
        end

        else begin
            case (state)

                IDLE: begin
                    state <= PLAY;
                    active_mode <= requested_mode;
                    note_idx <= 3'd0;
                    new_note <= 1'b1;
                    restart_repeat <= 1'b1;
                end

                PLAY: begin
                    if (note_done) begin

                        //Normal and battery: 6 notes
                        if ((active_mode == MODE_NORMAL ||
                             active_mode == MODE_BATTERY) &&
                             note_idx == 3'd5)
                            state <= WAIT;

                        //Too fast: repeat first 3 notes
                        else if (active_mode == MODE_FAST &&
                                 note_idx == 3'd2) begin
                            note_idx <= 3'd0;
                            new_note <= 1'b1;
                        end

                        else begin
                            note_idx <= note_idx + 3'd1;
                            new_note <= 1'b1;
                        end
                    end
                end

                WAIT: begin
                    if (requested_mode != active_mode) begin
                        state <= PLAY;
                        active_mode <= requested_mode;
                        note_idx <= 3'd0;
                        new_note <= 1'b1;
                        restart_repeat <= 1'b1;
                    end
                    else if (repeat_done) begin
                        state <= PLAY;
                        note_idx <= 3'd0;
                        new_note <= 1'b1;
                    end
                end

                default: state <= IDLE;

            endcase
        end
    end
end

endmodule