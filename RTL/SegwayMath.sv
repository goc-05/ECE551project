
module SegwayMath(
    input logic signed [11:0] PID_cntrl,
    input logic [7:0]  ss_tmr,
    input logic [11:0] steer_pot,
    input logic en_steer,
    input logic pwr_up,

    output logic signed [11:0] lft_spd,
    output logic signed [11:0] rght_spd,
    output logic too_fast
);

    // Soft Start
    logic signed [19:0] PID_mult;
    logic signed [11:0] PID_ss; 

    assign PID_mult = PID_cntrl * $signed({1'b0, ss_tmr});

    assign PID_ss = PID_mult >>> 8;

    // Steering input
    logic [11:0] steer_pot_sat;
    logic signed [12:0] steer_diff;
    logic signed [14:0] steer_mult;
    logic signed [12:0] steer_ctrl;

    logic signed [12:0] PID_ss_ext;

    logic signed [12:0] lft_torque;
    logic signed [12:0] rght_torque;


    // Limit steering potentiometer
    assign steer_pot_sat =
           (steer_pot < 12'h200) ? 12'h200 :
           (steer_pot > 12'hE00) ? 12'hE00 :
                                   steer_pot;


    // Convert steering potentiometer to signed value
    assign steer_diff =
        $signed({1'b0, steer_pot_sat}) - 13'sh07FF;


    // Scale steering by 3/16
    assign steer_mult = steer_diff * 15'sd3;

    assign steer_ctrl = steer_mult >>> 4;


    // Sign extend PID_ss from 12 bits to 13 bits
    assign PID_ss_ext = {PID_ss[11], PID_ss};


    // Form left/right torque
    assign lft_torque = en_steer ?
                        PID_ss_ext + steer_ctrl :
                        PID_ss_ext;

    assign rght_torque = en_steer ?
                         PID_ss_ext - steer_ctrl :
                         PID_ss_ext;

    //Deadzone Shaping
    localparam logic signed [12:0] MIN_DUTY        = 13'h0A8;
    localparam logic signed [12:0] LOW_TORQUE_BAND = 13'd42;
    localparam logic signed [3:0]  GAIN_MULT       = 4'd4;

    logic signed [12:0] lft_torque_comp;
    logic signed [12:0] rght_torque_comp;

    logic [12:0] lft_torque_abs;
    logic [12:0] rght_torque_abs;

    logic signed [12:0] lft_torque_gain;
    logic signed [12:0] rght_torque_gain;

    logic signed [12:0] lft_shaped;
    logic signed [12:0] rght_shaped;

    assign lft_torque_comp = lft_torque[12] ?
                             lft_torque - MIN_DUTY :
                             lft_torque + MIN_DUTY;
                        
    assign rght_torque_comp = rght_torque[12] ?
                              rght_torque - MIN_DUTY :
                              rght_torque + MIN_DUTY;

    assign lft_torque_abs = lft_torque[12] ?
                            -lft_torque :
                            lft_torque;

    assign rght_torque_abs = rght_torque[12] ?
                            -rght_torque :
                             rght_torque;

    assign lft_torque_gain = lft_torque * $signed(GAIN_MULT);
    assign rght_torque_gain = rght_torque * $signed(GAIN_MULT);

    assign lft_shaped = !pwr_up ?
                    13'sd0 :
                    (lft_torque_abs < LOW_TORQUE_BAND) ?
                    lft_torque_gain :
                    lft_torque_comp;

    assign rght_shaped = !pwr_up ?
                        13'sd0 :
                        (rght_torque_abs < LOW_TORQUE_BAND) ?
                        rght_torque_gain :
                        rght_torque_comp;


    assign lft_spd = (!lft_shaped[12] && lft_shaped[11]) ?
                 12'sh7FF :
                 (lft_shaped[12] && !lft_shaped[11]) ?
                 12'sh800 :
                 lft_shaped[11:0];
    
    assign rght_spd = (!rght_shaped[12] && rght_shaped[11]) ?
                  12'sh7FF :
                  (rght_shaped[12] && !rght_shaped[11]) ?
                  12'sh800 :
                  rght_shaped[11:0];

    assign too_fast = (lft_spd > $signed(12'd1536)) ||
                  (rght_spd > $signed(12'd1536));
endmodule