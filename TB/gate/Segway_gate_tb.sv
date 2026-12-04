`timescale 1ns/1ps

module Segway_gate_tb();

//// Interconnects to DUT/support defined as type wire /////
wire SS_n,SCLK,MOSI,MISO,INT;				// to inertial sensor
wire A2D_SS_n,A2D_SCLK,A2D_MOSI,A2D_MISO;	// to A2D converter
wire RX_TX;
wire PWM1_rght, PWM2_rght, PWM1_lft, PWM2_lft;
wire piezo,piezo_n;
wire cmd_sent;
wire rst_n;					// synchronized global reset

////// Stimulus is declared as type reg ///////
reg clk, RST_n;
reg [7:0] cmd;				// command host is sending to DUT
reg send_cmd;				// asserted to initiate sending of command
reg signed [15:0] rider_lean;
reg [11:0] ld_cell_lft, ld_cell_rght,steerPot,batt;	// A2D values
reg OVR_I_lft, OVR_I_rght;

////////////////////////////////////////////////////////////////
// Instantiate Physical Model of Segway with Inertial sensor //
//////////////////////////////////////////////////////////////
SegwayModel iPHYS(.clk(clk),.RST_n(RST_n),.SS_n(SS_n),.SCLK(SCLK),
                  .MISO(MISO),.MOSI(MOSI),.INT(INT),.PWM1_lft(PWM1_lft),
				  .PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
				  .PWM2_rght(PWM2_rght),.rider_lean(rider_lean));

/////////////////////////////////////////////////////////
// Instantiate Model of A2D for load cell and battery //
///////////////////////////////////////////////////////
ADC128S_FC iA2D(.clk(clk),.rst_n(RST_n),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
             .MISO(A2D_MISO),.MOSI(A2D_MOSI),.ld_cell_lft(ld_cell_lft),.ld_cell_rght(ld_cell_rght),
			 .steerPot(steerPot),.batt(batt));

//// Instantiate UART_tx (mimics command from BLE module) //////
UART_tx iTX(.clk(clk),.rst_n(rst_n),.TX(RX_TX),.trmt(send_cmd),.tx_data(cmd),.tx_done(cmd_sent));

/////////////////////////////////////
// Instantiate reset synchronizer //
///////////////////////////////////
rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));

localparam logic [11:0] CENTER_STEER = 12'h7FF;
localparam logic [11:0] NORMAL_BATT  = 12'hC00;
localparam logic [11:0] RIDER_LOAD   = 12'h300;
localparam logic [7:0]  GO           = "G";
localparam logic [7:0]  STOP         = "S";
localparam int PWM_PERIOD = 2048;

wire [3:0] motor_pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

always #10 clk = ~clk;

// Sample on falling edges after the RTL and any gate delays have settled.
task automatic cycles(input int count);
    repeat (count) @(negedge clk);
endtask

task automatic init_system;
    clk = 0;
    RST_n = 1;
    cmd = 0;
    send_cmd = 0;
    rider_lean = 0;
    ld_cell_lft = 0;
    ld_cell_rght = 0;
    steerPot = CENTER_STEER;
    batt = NORMAL_BATT;
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    cycles(1);
    RST_n = 0;
    cycles(8);
    if (motor_pwm !== 4'b0000)
        $fatal(1, "Motor outputs must be low during reset");
    RST_n = 1;
    cycles(8);
endtask

task automatic send_command(input logic [7:0] value);
    cmd = value;
    send_cmd = 1;
    cycles(1);
    send_cmd = 0;
    for (int i = 0; i < 60000; i++) begin
        if (cmd_sent === 1'b1) begin
            cycles(16);
            return;
        end
        cycles(1);
    end
    $fatal(1, "UART timed out sending 0x%02h", value);
endtask

// Count high cycles on every output over one whole PWM frame.
task automatic measure_pwm(output int l1, l2, r1, r2);
    l1 = 0;
    l2 = 0;
    r1 = 0;
    r2 = 0;
    repeat (PWM_PERIOD) begin
        cycles(1);
        if ((^motor_pwm) === 1'bx)
            $fatal(1, "Unknown PWM output: %b", motor_pwm);
        if ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))
            $fatal(1, "Overlapping PWM outputs: %b", motor_pwm);
        l1 += int'(PWM1_lft);
        l2 += int'(PWM2_lft);
        r1 += int'(PWM1_rght);
        r2 += int'(PWM2_rght);
    end
endtask

function automatic int magnitude(input int value);
    return (value < 0) ? -value : value;
endfunction

initial begin
    #160_000_000;
    $fatal(1, "Segway testbench watchdog expired");
end

Segway iDUT (
    .clk(clk), .RST_n(RST_n),
    .INERT_SS_n(SS_n), .INERT_MOSI(MOSI), .INERT_SCLK(SCLK),
    .INERT_MISO(MISO), .INERT_INT(INT),
    .A2D_SS_n(A2D_SS_n), .A2D_MOSI(A2D_MOSI),
    .A2D_SCLK(A2D_SCLK), .A2D_MISO(A2D_MISO),
    .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
    .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght),
    .OVR_I_lft(OVR_I_lft), .OVR_I_rght(OVR_I_rght),
    .piezo_n(piezo_n), .piezo(piezo), .RX(RX_TX)
);

task automatic test_gate;
    int l1, l2, r1, r2, idle_l1, idle_r1;
    bit drive_changed;
    ld_cell_lft = RIDER_LOAD;
    ld_cell_rght = RIDER_LOAD;
    cycles(150000);
    measure_pwm(l1, l2, r1, r2);
    if (l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Missing neutral PWM before G: %0d %0d %0d %0d", l1,l2,r1,r2);
    idle_l1 = l1;
    idle_r1 = r1;
    send_command(GO);
    cycles(350000);
    rider_lean = 16'sh0FFF;
    drive_changed = 0;
    for (int frame = 0; frame < 64 && !drive_changed; frame++) begin
        measure_pwm(l1, l2, r1, r2);
        drive_changed = (magnitude(l1 - idle_l1) > 24 &&
                         magnitude(r1 - idle_r1) > 24 &&
                         ((l1 > idle_l1) == (r1 > idle_r1)));
    end
    if (!drive_changed)
        $fatal(1, "Gate PWM stayed at neutral after G and the lean step");
    $display("PASS gate smoke: G accepted, both motors respond to rider lean");
endtask

initial begin
    init_system();
    test_gate();
    $display("PASS Segway_gate_tb");
    $finish;
end

endmodule
