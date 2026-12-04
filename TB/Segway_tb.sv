`timescale 1ns/1ps

// DEMO: This is a self-checking, system-level testbench for our Segway.
// We apply different inputs and check the response automatically.
module Segway_tb();

// 1. TESTBENCH ARCHITECTURE
//// Interconnects to DUT/support defined as type wire /////
wire SS_n,SCLK,MOSI,MISO,INT;				// to inertial sensor
wire A2D_SS_n,A2D_SCLK,A2D_MOSI,A2D_MISO;	// to A2D converter
wire RX_TX;
wire PWM1_rght, PWM2_rght, PWM1_lft, PWM2_lft;
wire piezo,piezo_n;
wire cmd_sent;
wire rst_n;					// synchronized global reset

// These are the inputs we control to simulate different operating conditions.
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
// The physical model takes motor PWM and rider lean and returns sensor feedback.
// This creates a closed-loop system for testing the balance controller.
SegwayModel iPHYS(.clk(clk),.RST_n(RST_n),.SS_n(SS_n),.SCLK(SCLK),
                  .MISO(MISO),.MOSI(MOSI),.INT(INT),.PWM1_lft(PWM1_lft),
				  .PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
				  .PWM2_rght(PWM2_rght),.rider_lean(rider_lean));

/////////////////////////////////////////////////////////
// Instantiate Model of A2D for load cell and battery //
///////////////////////////////////////////////////////
// The ADC model provides load-cell, steering and battery readings over SPI.
ADC128S_FC iA2D(.clk(clk),.rst_n(RST_n),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
             .MISO(A2D_MISO),.MOSI(A2D_MOSI),.ld_cell_lft(ld_cell_lft),.ld_cell_rght(ld_cell_rght),
			 .steerPot(steerPot),.batt(batt));

//// Instantiate UART_tx (mimics command from BLE module) //////
// The UART transmitter lets us send commands as if they came from the BLE module.
UART_tx iTX(.clk(clk),.rst_n(rst_n),.TX(RX_TX),.trmt(send_cmd),.tx_data(cmd),.tx_done(cmd_sent));

/////////////////////////////////////
// Instantiate reset synchronizer //
///////////////////////////////////
// The reset synchronizer provides the reset used by our UART transmitter.
rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));

// Default sensor values, UART commands and the 11-bit PWM period.
localparam logic [11:0] CENTER_STEER = 12'h7FF;
localparam logic [11:0] NORMAL_BATT  = 12'hC00;
localparam logic [11:0] RIDER_LOAD   = 12'h300;
localparam logic [7:0]  GO           = "G";
localparam logic [7:0]  STOP         = "S";
localparam int PWM_PERIOD = 2048;

// Combine all four motor outputs so we can check them together.
wire [3:0] motor_pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

// Toggle every 10 ns to generate a 50 MHz clock (20 ns period).
always #10 clk = ~clk;

// 2. SUPPORTING TASKS
// Sample on falling edges after the RTL and any gate delays have settled.
task automatic cycles(input int count);
    repeat (count) @(negedge clk);
endtask

// 3. INITIALIZATION: Set the default inputs and check reset behavior.
task automatic init_system;
    clk = 0;
    RST_n = 1;
    cmd = 0;
    send_cmd = 0;
    // Start with no rider, centered steering, normal battery and no faults.
    rider_lean = 0;
    ld_cell_lft = 0;
    ld_cell_rght = 0;
    steerPot = CENTER_STEER;
    batt = NORMAL_BATT;
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    cycles(1);
    // Assert reset for eight cycles and check that all motor outputs are low.
    RST_n = 0;
    cycles(8);
    if (motor_pwm !== 4'b0000)
        $fatal(1, "Motor outputs must be low during reset");
    // Release reset and allow the system to settle.
    RST_n = 1;
    cycles(8);
endtask

// Send an 8-bit UART command and wait for transmission to complete.
task automatic send_command(input logic [7:0] value);
    // Start the transmitter with a one-cycle send_cmd pulse.
    cmd = value;
    send_cmd = 1;
    cycles(1);
    send_cmd = 0;
    // Wait for cmd_sent, with a 60,000-cycle timeout to avoid hanging.
    for (int i = 0; i < 60000; i++) begin
        if (cmd_sent === 1'b1) begin
            // Allow extra time for the DUT to process the received command.
            cycles(16);
            return;
        end
        cycles(1);
    end
    $fatal(1, "UART timed out sending 0x%02h", value);
endtask

// Count high cycles on every output over one whole PWM frame.
// Measure duty cycles by counting high samples over 2048 clock cycles.
task automatic measure_pwm(output int l1, l2, r1, r2);
    l1 = 0;
    l2 = 0;
    r1 = 0;
    r2 = 0;
    repeat (PWM_PERIOD) begin
        cycles(1);
        // Reject unknown PWM values (X or Z).
        if ((^motor_pwm) === 1'bx)
            $fatal(1, "Unknown PWM output: %b", motor_pwm);
        // Check that both PWM outputs of the same motor are not high together.
        if ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))
            $fatal(1, "Overlapping PWM outputs: %b", motor_pwm);
        // Add one for each output that is high at this sample.
        l1 += int'(PWM1_lft);
        l2 += int'(PWM2_lft);
        r1 += int'(PWM1_rght);
        r2 += int'(PWM2_rght);
    end
endtask

// Absolute value helper used to measure the platform angle.
function automatic int magnitude(input int value);
    return (value < 0) ? -value : value;
endfunction

// Global watchdog: stop the simulation if it runs longer than 160 ms.
initial begin
    #160_000_000;
    $fatal(1, "Segway testbench watchdog expired");
end

// Our actual Segway DUT, with fast simulation mode enabled.
Segway #(.fast_sim(1'b1)) iDUT (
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

// 6. SELF-BALANCING: Test the platform response to a step in rider lean.
// Phase 0 applies the lean; phase 1 removes it and checks recovery.
task automatic test_step(input logic signed [15:0] lean);
    int angle, peak, tail, directed_peak;
    // Apply a positive or negative leaning input to the physical model.
    rider_lean = lean;
    for (int phase = 0; phase < 2; phase++) begin
        // Reset the angle measurements for each phase.
        peak = 0;
        tail = 0;
        directed_peak = 0;
        // Observe 488 PWM frames, sampling the platform angle once per frame.
        for (int frame = 0; frame < 488; frame++) begin
            cycles(PWM_PERIOD);
            if ((^iPHYS.theta_platform) === 1'bx)
                $fatal(1, "Angle became unknown for step %0d", lean);
            // Read the signed platform angle from the physical model.
            angle = int'($signed(iPHYS.theta_platform));
            // peak: largest absolute angle during this phase.
            if (magnitude(angle) > peak)
                peak = magnitude(angle);
            // directed_peak: largest response in the direction of the applied lean.
            if ((lean < 0 ? -angle : angle) > directed_peak)
                directed_peak = (lean < 0 ? -angle : angle);
            // tail: largest absolute angle during the last 38 frames.
            if (frame >= 450 && magnitude(angle) > tail)
                tail = magnitude(angle);
        end
        // Require a peak of at least 128 and the correct direction in phase 0.
        // The tail must be at most 1536 and less than 25% of the peak.
        if ((phase == 0 && directed_peak < 128) || peak < 128 ||
            tail > 1536 || tail * 4 >= peak)
            $fatal(1, "Lean %0d phase %0d: peak=%0d directed=%0d tail=%0d",
                   lean, phase, peak, directed_peak, tail);
        $display("PASS lean %0d phase %0d: peak=%0d, tail=%0d", lean, phase, peak, tail);
        // Remove the leaning input for the recovery phase.
        rider_lean = 0;
    end
endtask

// 7. STEERING: Compare the left and right motor duty cycles in both directions.
task automatic test_steering;
    int l1, l2, r1, r2;
    // Above center: wait for the ADC and motor control to update.
    steerPot = 12'hA40;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    // Left PWM1 and right PWM2 must each exceed their counterpart by 32 cycles.
    if (l1 - r1 < 32 || r2 - l2 < 32)
        $fatal(1, "High steering pot did not increase left vs right drive: %0d %0d", l1,r1);

    // Below center: expect the duty-cycle differences to reverse.
    steerPot = 12'h5C0;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    if (r1 - l1 < 32 || l2 - r2 < 32)
        $fatal(1, "Low steering pot did not increase right vs left drive: %0d %0d", l1,r1);
    // Restore neutral steering after testing both directions.
    steerPot = CENTER_STEER;
    $display("PASS steering in both directions");
endtask

// 4. BATTERY WARNING: Test both sides of the low-battery threshold.
task automatic test_battery;
    bit seen_high, seen_low;
    // 0x7FF is one count below 0x800, so batt_low should go high.
    batt = 12'h7FF;
    cycles(42000);
    if (iDUT.batt_low !== 1'b1)
        $fatal(1, "ADC battery reading below threshold did not raise batt_low");
    seen_high = 0;
    seen_low = 0;
    // Sample the buzzer for 1024 cycles and check complementary outputs.
    repeat (1024) begin
        cycles(1);
        if ((piezo ^ piezo_n) !== 1'b1)
            $fatal(1, "Battery warning must drive complementary piezo outputs");
        // Track whether the piezo reaches both high and low.
        seen_high |= piezo;
        seen_low |= !piezo;
    end
    // Fail if the buzzer never changes state during the observation window.
    if (!(seen_high && seen_low))
        $fatal(1, "Battery warning did not toggle the piezo");
    // At 0x800, the warning should clear and both piezo outputs should be low.
    batt = 12'h800;
    cycles(42000);
    if (iDUT.batt_low !== 1'b0 || {piezo,piezo_n} !== 2'b00)
        $fatal(1, "Battery warning did not clear at threshold");
    // Restore the normal battery level.
    batt = NORMAL_BATT;
    $display("PASS low battery warning and recovery");
endtask

// Inject a high PID demand to exercise the warning path deterministically.
// 8. SPEED WARNING: Inject a high PID demand to test the warning path.
// This tests the warning logic, not the actual physical speed.
task automatic test_speed_warning;
    bit seen_high, seen_low;
    // Force the internal PID signal to trigger the warning directly.
    force iDUT.iBAL.PID_cntrl = 12'sh700;
    cycles(16);
    // Check the speed flag and the selected buzzer mode.
    if (iDUT.too_fast !== 1'b1 || iDUT.iBUZZ.active_mode !== iDUT.iBUZZ.MODE_FAST)
        $fatal(1, "High PID demand did not select the speed warning");
    seen_high = 0;
    seen_low = 0;
    // Check complementary piezo outputs and confirm that the buzzer toggles.
    repeat (640) begin
        cycles(1);
        if ((piezo ^ piezo_n) !== 1'b1)
            $fatal(1, "Speed warning must drive complementary piezo outputs");
        seen_high |= piezo;
        seen_low |= !piezo;
    end
    if (!(seen_high && seen_low))
        $fatal(1, "Speed warning did not toggle the piezo");
    // Release the forced signal and verify that the speed warning clears.
    release iDUT.iBAL.PID_cntrl;
    cycles(8192);
    if (iDUT.too_fast !== 1'b0)
        $fatal(1, "Speed warning did not clear after release");
    $display("PASS speed warning and recovery with injected PID demand");
endtask

// Wait for a specific PWM counter value, with a one-period timeout.
task automatic wait_pwm_count(input logic [10:0] target);
    for (int i = 0; i < PWM_PERIOD; i++) begin
        if (iDUT.iDRV.iPWM_lft.cnt === target)
            return;
        cycles(1);
    end
    $fatal(1, "Timed out waiting for PWM counter %0d", target);
endtask

// Inject an overcurrent pulse on either the left or right motor.
// Hold the fault for eight cycles, then clear it and wait four more cycles.
task automatic pulse_overcurrent(input bit right_motor);
    OVR_I_lft = !right_motor;
    OVR_I_rght = right_motor;
    cycles(8);
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    cycles(4);
endtask

// 10. OVERCURRENT PROTECTION: Check blanking, cutoff, shutdown and reset.
task automatic test_overcurrent;
    int l1, l2, r1, r2;
    // Counter = 100: a pulse inside the blanking window should not cut PWM.
    wait_pwm_count(11'd100);
    pulse_overcurrent(0);
    if (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1)
        $fatal(1, "An overcurrent pulse in the blanking window cut PWM");

    // Counter = 512: inject faults outside the blanking window over 34 frames.
    // Alternate between left and right motors and check early frame recovery.
    for (int frame = 0; frame < 34; frame++) begin
        wait_pwm_count(11'd512);
        if (frame < 2 && (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1))
            $fatal(1, "PWM did not recover in the next frame");
        pulse_overcurrent(frame[0]);
        // After the fault pulse, all four PWM outputs should be low.
        if (motor_pwm !== 4'b0000)
            $fatal(1, "Overcurrent on motor %0d did not cut PWM", frame[0]);
    end
    // Repeated faults should latch the shutdown signal.
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b1)
        $fatal(1, "Repeated overcurrent did not latch shutdown");
    // Verify that PWM stays off for a full period without another reset.
    measure_pwm(l1, l2, r1, r2);
    if ((l1 + l2 + r1 + r2) != 0)
        $fatal(1, "PWM resumed without a reset after latched shutdown");

    // Reset the system to clear the latched fault.
    RST_n = 0;
    cycles(8);
    RST_n = 1;
    cycles(3 * PWM_PERIOD);
    // Verify shutdown is cleared and neutral PWM returns (at least 900 high cycles each).
    measure_pwm(l1, l2, r1, r2);
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b0 || l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Reset did not clear shutdown and restore neutral PWM");
    $display("PASS left/right overcurrent, blanking, latched shutdown and reset");
endtask

// MAIN TEST SEQUENCE: This task runs the actual tests in presentation order.
task automatic test_system;
    int l1, l2, r1, r2;
    // 3. INITIALIZATION: Wait for sensor setup and check default DUT states.
    cycles(125000);
    if (iPHYS.NEMO_setup !== 1'b1 || iDUT.batt !== NORMAL_BATT ||
        iDUT.steer_pot !== CENTER_STEER || iDUT.rider_off !== 1'b1 ||
        iDUT.pwr_up !== 1'b0 || iDUT.en_steer !== 1'b0)
        $fatal(1, "Sensor initialization or reset defaults failed");
    // Check neutral PWM: each output must have at least 900 high cycles.
    measure_pwm(l1, l2, r1, r2);
    if (l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Missing neutral PWM");
    // An invalid UART command must not power up the system.
    send_command("X");
    if (iDUT.pwr_up !== 1'b0)
        $fatal(1, "Invalid UART command powered up DUT");
    $display("PASS reset, sensors, neutral PWM and invalid command");

    // 4. BATTERY WARNING: Test activation and recovery at the threshold.
    test_battery();
    // 5. RIDER DETECTION: Apply weight to one side only.
    // Steering must remain disabled, and ADC load readings must match.
    ld_cell_lft = RIDER_LOAD;
    cycles(90000);
    if (iDUT.lft_ld !== RIDER_LOAD || iDUT.rght_ld !== 12'h000 ||
        iDUT.en_steer !== 1'b0)
        $fatal(1, "An unbalanced rider enabled steering or ADC load readings are wrong");
    // Apply equal weight to both sides. Steering should now be enabled.
    ld_cell_rght = RIDER_LOAD;
    cycles(90000);
    if (iDUT.rght_ld !== RIDER_LOAD || iDUT.en_steer !== 1'b1 ||
        iDUT.rider_off !== 1'b0)
        $fatal(1, "Balanced rider did not enable steering");
    // Send G through UART and check that pwr_up goes high.
    send_command(GO);
    if (iDUT.pwr_up !== 1'b1)
        $fatal(1, "G command did not enable power");
    // Let the powered-up system run before the balance tests.
    cycles(350000);
    $display("PASS balanced rider and UART start");

    // 6. SELF-BALANCING: Test positive and negative lean, including recovery.
    test_step(16'sh0FFF);
    test_step(-16'sh0FFF);
    // 7. STEERING: Check differential motor duty cycles in both directions.
    test_steering();
    // 8. SPEED WARNING: Inject and release a high PID demand.
    test_speed_warning();
    // 9. SAFE POWER-OFF: Send S while the rider is still on the platform.
    // The system should remain powered on until the rider steps off.
    send_command(STOP);
    if (iDUT.pwr_up !== 1'b1)
        $fatal(1, "S should defer power-off while rider is on");
    // Remove both loads and check that power and steering turn off.
    ld_cell_lft = 0;
    ld_cell_rght = 0;
    cycles(90000);
    if (iDUT.pwr_up !== 1'b0 || iDUT.rider_off !== 1'b1 ||
        iDUT.en_steer !== 1'b0)
        $fatal(1, "S did not power off after rider dismounted");
    $display("PASS UART stop defers until dismount");

    // 10. OVERCURRENT: Test fault handling and recovery after reset.
    test_overcurrent();
endtask

// 11. SIMULATION RESULTS: Start here when explaining the execution flow.
initial begin
    // Initialize inputs and reset, then run all system-level tests.
    init_system();
    test_system();
    // Any failed check calls $fatal; this final PASS is reached only if all checks pass.
    $display("PASS Segway_tb");
    $finish;
end

endmodule
