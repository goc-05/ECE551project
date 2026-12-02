`timescale 1ns/1ps

module Segway_tb();
			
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
	 
////// Instantiate DUT ////////
`ifdef GATE_LEVEL
Segway iDUT(.clk(clk),.RST_n(RST_n),.INERT_SS_n(SS_n),.INERT_MOSI(MOSI),
`else
Segway #(.fast_sim(1'b1)) iDUT(.clk(clk),.RST_n(RST_n),.INERT_SS_n(SS_n),.INERT_MOSI(MOSI),
`endif
            .INERT_SCLK(SCLK),.INERT_MISO(MISO),.INERT_INT(INT),.A2D_SS_n(A2D_SS_n),
			.A2D_MOSI(A2D_MOSI),.A2D_SCLK(A2D_SCLK),.A2D_MISO(A2D_MISO),
			.PWM1_lft(PWM1_lft),.PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
			.PWM2_rght(PWM2_rght),.OVR_I_lft(OVR_I_lft),.OVR_I_rght(OVR_I_rght),
			.piezo_n(piezo_n),.piezo(piezo),.RX(RX_TX));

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

`ifdef GATE_LEVEL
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
`else
task automatic test_step(input logic signed [15:0] lean);
    int angle, peak, tail, directed_peak;
    rider_lean = lean;
    for (int phase = 0; phase < 2; phase++) begin
        peak = 0;
        tail = 0;
        directed_peak = 0;
        for (int frame = 0; frame < 488; frame++) begin
            cycles(PWM_PERIOD);
            if ((^iPHYS.theta_platform) === 1'bx)
                $fatal(1, "Angle became unknown for step %0d", lean);
            angle = int'($signed(iPHYS.theta_platform));
            if (magnitude(angle) > peak)
                peak = magnitude(angle);
            if ((lean < 0 ? -angle : angle) > directed_peak)
                directed_peak = (lean < 0 ? -angle : angle);
            if (frame >= 450 && magnitude(angle) > tail)
                tail = magnitude(angle);
        end
        if ((phase == 0 && directed_peak < 128) || peak < 128 ||
            tail > 1536 || tail * 4 >= peak)
            $fatal(1, "Lean %0d phase %0d: peak=%0d directed=%0d tail=%0d",
                   lean, phase, peak, directed_peak, tail);
        $display("PASS lean %0d phase %0d: peak=%0d, tail=%0d", lean, phase, peak, tail);
        rider_lean = 0;
    end
endtask

task automatic test_steering;
    int l1, l2, r1, r2;
    steerPot = 12'hA40;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    if (l1 - r1 < 32 || r2 - l2 < 32)
        $fatal(1, "High steering pot did not increase left vs right drive: %0d %0d", l1,r1);

    steerPot = 12'h5C0;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    if (r1 - l1 < 32 || l2 - r2 < 32)
        $fatal(1, "Low steering pot did not increase right vs left drive: %0d %0d", l1,r1);
    steerPot = CENTER_STEER;
    $display("PASS steering in both directions");
endtask

task automatic test_battery;
    bit seen_high, seen_low;
    batt = 12'h7FF;
    cycles(42000);
    if (iDUT.batt_low !== 1'b1)
        $fatal(1, "ADC battery reading below threshold did not raise batt_low");
    seen_high = 0;
    seen_low = 0;
    repeat (1024) begin
        cycles(1);
        if ((piezo ^ piezo_n) !== 1'b1)
            $fatal(1, "Battery warning must drive complementary piezo outputs");
        seen_high |= piezo;
        seen_low |= !piezo;
    end
    if (!(seen_high && seen_low))
        $fatal(1, "Battery warning did not toggle the piezo");
    batt = 12'h800;
    cycles(42000);
    if (iDUT.batt_low !== 1'b0 || {piezo,piezo_n} !== 2'b00)
        $fatal(1, "Battery warning did not clear at threshold");
    batt = NORMAL_BATT;
    $display("PASS low battery warning and recovery");
endtask

// Inject a high PID demand to exercise the warning path deterministically.
task automatic test_speed_warning;
    bit seen_high, seen_low;
    force iDUT.iBAL.PID_cntrl = 12'sh700;
    cycles(16);
    if (iDUT.too_fast !== 1'b1 || iDUT.iBUZZ.active_mode !== iDUT.iBUZZ.MODE_FAST)
        $fatal(1, "High PID demand did not select the speed warning");
    seen_high = 0;
    seen_low = 0;
    repeat (640) begin
        cycles(1);
        if ((piezo ^ piezo_n) !== 1'b1)
            $fatal(1, "Speed warning must drive complementary piezo outputs");
        seen_high |= piezo;
        seen_low |= !piezo;
    end
    if (!(seen_high && seen_low))
        $fatal(1, "Speed warning did not toggle the piezo");
    release iDUT.iBAL.PID_cntrl;
    cycles(8192);
    if (iDUT.too_fast !== 1'b0)
        $fatal(1, "Speed warning did not clear after release");
    $display("PASS speed warning and recovery with injected PID demand");
endtask

task automatic wait_pwm_count(input logic [10:0] target);
    for (int i = 0; i < PWM_PERIOD; i++) begin
        if (iDUT.iDRV.iPWM_lft.cnt === target)
            return;
        cycles(1);
    end
    $fatal(1, "Timed out waiting for PWM counter %0d", target);
endtask

task automatic pulse_overcurrent(input bit right_motor);
    OVR_I_lft = !right_motor;
    OVR_I_rght = right_motor;
    cycles(8);
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    cycles(4);
endtask

task automatic test_overcurrent;
    int l1, l2, r1, r2;
    wait_pwm_count(11'd100);
    pulse_overcurrent(0);
    if (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1)
        $fatal(1, "An overcurrent pulse in the blanking window cut PWM");

    for (int frame = 0; frame < 34; frame++) begin
        wait_pwm_count(11'd512);
        if (frame < 2 && (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1))
            $fatal(1, "PWM did not recover in the next frame");
        pulse_overcurrent(frame[0]);
        if (motor_pwm !== 4'b0000)
            $fatal(1, "Overcurrent on motor %0d did not cut PWM", frame[0]);
    end
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b1)
        $fatal(1, "Repeated overcurrent did not latch shutdown");
    measure_pwm(l1, l2, r1, r2);
    if ((l1 + l2 + r1 + r2) != 0)
        $fatal(1, "PWM resumed without a reset after latched shutdown");

    RST_n = 0;
    cycles(8);
    RST_n = 1;
    cycles(3 * PWM_PERIOD);
    measure_pwm(l1, l2, r1, r2);
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b0 || l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Reset did not clear shutdown and restore neutral PWM");
    $display("PASS left/right overcurrent, blanking, latched shutdown and reset");
endtask

task automatic test_system;
    int l1, l2, r1, r2;
    cycles(125000);
    if (iPHYS.NEMO_setup !== 1'b1 || iDUT.batt !== NORMAL_BATT ||
        iDUT.steer_pot !== CENTER_STEER || iDUT.rider_off !== 1'b1 ||
        iDUT.pwr_up !== 1'b0 || iDUT.en_steer !== 1'b0)
        $fatal(1, "Sensor initialization or reset defaults failed");
    measure_pwm(l1, l2, r1, r2);
    if (l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Missing neutral PWM");
    send_command("X");
    if (iDUT.pwr_up !== 1'b0)
        $fatal(1, "Invalid UART command powered up DUT");
    $display("PASS reset, sensors, neutral PWM and invalid command");

    test_battery();
    ld_cell_lft = RIDER_LOAD;
    cycles(90000);
    if (iDUT.lft_ld !== RIDER_LOAD || iDUT.rght_ld !== 12'h000 ||
        iDUT.en_steer !== 1'b0)
        $fatal(1, "An unbalanced rider enabled steering or ADC load readings are wrong");
    ld_cell_rght = RIDER_LOAD;
    cycles(90000);
    if (iDUT.rght_ld !== RIDER_LOAD || iDUT.en_steer !== 1'b1 ||
        iDUT.rider_off !== 1'b0)
        $fatal(1, "Balanced rider did not enable steering");
    send_command(GO);
    if (iDUT.pwr_up !== 1'b1)
        $fatal(1, "G command did not enable power");
    cycles(350000);
    $display("PASS balanced rider and UART start");

    test_step(16'sh0FFF);
    test_step(-16'sh0FFF);
    test_steering();
    test_speed_warning();
    send_command(STOP);
    if (iDUT.pwr_up !== 1'b1)
        $fatal(1, "S should defer power-off while rider is on");
    ld_cell_lft = 0;
    ld_cell_rght = 0;
    cycles(90000);
    if (iDUT.pwr_up !== 1'b0 || iDUT.rider_off !== 1'b1 ||
        iDUT.en_steer !== 1'b0)
        $fatal(1, "S did not power off after rider dismounted");
    $display("PASS UART stop defers until dismount");

    test_overcurrent();
endtask
`endif

initial begin
    init_system();
`ifdef GATE_LEVEL
    test_gate();
`else
    test_system();
`endif
    $display("PASS Segway_tb");
    $finish;
end

initial begin
    #160_000_000;
    $fatal(1, "Segway testbench watchdog expired");
end

endmodule	
