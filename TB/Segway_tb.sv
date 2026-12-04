`timescale 1ns/1ps

// ------------------------------------------------------------
// DEMO 1 - INTRODUCTION
// This is our system-level, self-checking testbench for the Segway. We test the full system
// instead of testing each module separately. We apply inputs through the sensor and
// communication models, then check both the internal control signals and the actual outputs.
// If any check fails, the testbench stops and reports the error.
// ------------------------------------------------------------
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
// ------------------------------------------------------------
// DEMO 2 - ARCHITECTURE
// The main thing about this setup is that it is a closed-loop system. The physical model
// receives the motor PWM outputs, simulates the platform movement, and sends inertial sensor
// data back to the DUT. We can then apply a rider lean and check whether the controller
// actually brings the platform back toward balance.
// ------------------------------------------------------------
SegwayModel iPHYS(.clk(clk),.RST_n(RST_n),.SS_n(SS_n),.SCLK(SCLK),
                  .MISO(MISO),.MOSI(MOSI),.INT(INT),.PWM1_lft(PWM1_lft),
				  .PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
				  .PWM2_rght(PWM2_rght),.rider_lean(rider_lean));

/////////////////////////////////////////////////////////
// Instantiate Model of A2D for load cell and battery //
///////////////////////////////////////////////////////
// ------------------------------------------------------------
// ADC INPUTS
// We also use an ADC model and a UART transmitter to provide sensor readings and commands
// through the same interfaces used by the design. This lets us test the communication paths
// along with the control logic, instead of directly setting every internal signal.
// ------------------------------------------------------------
ADC128S_FC iA2D(.clk(clk),.rst_n(RST_n),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
             .MISO(A2D_MISO),.MOSI(A2D_MOSI),.ld_cell_lft(ld_cell_lft),.ld_cell_rght(ld_cell_rght),
			 .steerPot(steerPot),.batt(batt));

//// Instantiate UART_tx (mimics command from BLE module) //////
UART_tx iTX(.clk(clk),.rst_n(rst_n),.TX(RX_TX),.trmt(send_cmd),.tx_data(cmd),.tx_done(cmd_sent));

/////////////////////////////////////
// Instantiate reset synchronizer //
///////////////////////////////////
rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));

// ------------------------------------------------------------
// TEST CONDITIONS
// We define common values for centered steering, normal battery, and rider weight, along with
// the start and stop commands. This gives us a consistent starting point for each test.
// ------------------------------------------------------------
localparam logic [11:0] CENTER_STEER = 12'h7FF;
localparam logic [11:0] NORMAL_BATT  = 12'hC00;
localparam logic [11:0] RIDER_LOAD   = 12'h300;
localparam logic [7:0]  GO           = "G";
localparam logic [7:0]  STOP         = "S";
localparam int PWM_PERIOD = 2048;

wire [3:0] motor_pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

// ------------------------------------------------------------
// CLOCK
// The clock toggles every 10 nanoseconds, so the system runs at 50 MHz.
// ------------------------------------------------------------
always #10 clk = ~clk;

// Sample on falling edges after the RTL and any gate delays have settled.
// ------------------------------------------------------------
// DEMO 3 - SUPPORTING TASKS
// We use the cycles task to wait for a specified number of clocks. We sample on the falling
// edge because the sequential logic normally updates on the rising edge. This gives the
// outputs time to settle and reduces the chance of a race condition.
// ------------------------------------------------------------
task automatic cycles(input int count);
    repeat (count) @(negedge clk);
endtask

// ------------------------------------------------------------
// DEMO 4 - RESET
// We start with no rider, centered steering, normal battery, and no overcurrent faults. We
// assert reset for eight cycles and check that all four motor outputs are low at the end of
// that interval. We want to make sure the motors are not being driven while reset is asserted.
// Then we release reset and allow the system to initialize.
// ------------------------------------------------------------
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

// ------------------------------------------------------------
// UART HELPER
// For the UART tests, we send a real serial command through the transmitter. We assert the
// transmit request for one clock and wait for the done signal. We also use a timeout of 60,000
// cycles so the simulation fails instead of getting stuck if transmission never completes. The
// extra 16 cycles give the DUT time to process the received command.
// ------------------------------------------------------------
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
// ------------------------------------------------------------
// PWM MEASUREMENT
// Instead of just looking at the PWM waveform, we count the high cycles of each output over a
// full 2048-cycle PWM period. We can use these counts to compare the duty cycles of the two
// motors. We also check for unknown values and make sure the two PWM outputs of the same motor
// are not high at the same sampled time. This helps us detect invalid motor drive conditions.
// ------------------------------------------------------------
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

// ------------------------------------------------------------
// ANGLE HELPER
// We use the absolute value of the angle so we can measure the size of a disturbance in either
// direction.
// ------------------------------------------------------------
function automatic int magnitude(input int value);
    return (value < 0) ? -value : value;
endfunction

// ------------------------------------------------------------
// WATCHDOG
// We also have a global watchdog at 160 milliseconds of simulation time. If the test sequence
// gets stuck, it reports a failure instead of running forever.
// ------------------------------------------------------------
initial begin
    #160_000_000;
    $fatal(1, "Segway testbench watchdog expired");
end

// ------------------------------------------------------------
// DUT
// This is the full Segway DUT. We enable fast simulation and connect the SPI, UART, PWM,
// buzzer, and overcurrent signals to the test environment.
// ------------------------------------------------------------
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

// ------------------------------------------------------------
// DEMO 7 - SELF-BALANCING
// For the balancing test, we apply a step input to rider lean and measure the platform angle.
// The physical model responds to the motor outputs and provides feedback to the controller. We
// run two phases: first with the lean applied, then with the lean removed. This tests how the
// system responds to a disturbance and how it recovers afterward.
// ------------------------------------------------------------
task automatic test_step(input logic signed [15:0] lean);
    int angle, peak, tail, directed_peak;
    rider_lean = lean;
    for (int phase = 0; phase < 2; phase++) begin
        peak = 0;
        tail = 0;
        directed_peak = 0;
        // ------------------------------------------------------------
        // MEASURING THE RESPONSE
        // In each phase, we sample the angle once per PWM frame for 488 frames. Peak is the maximum
        // absolute angle, and directed peak checks that the initial response is in the expected
        // direction. Tail is the maximum absolute angle during the last 38 frames, not just the last
        // sample. This helps us check that the platform remains near balance toward the end of the
        // test.
        // ------------------------------------------------------------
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
        // ------------------------------------------------------------
        // BALANCING PASS / FAIL
        // We require a peak of at least 128 counts in both phases, and a directed peak of at least 128
        // in the first phase. This avoids passing a test where the platform does not respond at all.
        // The tail must be no greater than 1536 counts and less than 25 percent of the peak. These are
        // our testbench criteria for a response that settles. We run this test with both positive and
        // negative leaning inputs. These limits are test criteria, not a proof of stability for every
        // possible input.
        // ------------------------------------------------------------
        if ((phase == 0 && directed_peak < 128) || peak < 128 ||
            tail > 1536 || tail * 4 >= peak)
            $fatal(1, "Lean %0d phase %0d: peak=%0d directed=%0d tail=%0d",
                   lean, phase, peak, directed_peak, tail);
        $display("PASS lean %0d phase %0d: peak=%0d, tail=%0d", lean, phase, peak, tail);
        rider_lean = 0;
    end
endtask

// ------------------------------------------------------------
// DEMO 8 - STEERING
// For steering, the key is the difference between the left and right motor drive. We move the
// steering potentiometer above its center value and give the ADC and controller time to
// update. Then we measure the PWM duty cycles over a full period. We expect left PWM1 and
// right PWM2 to have more high cycles than their counterparts, with a difference of at least
// 32 cycles each. This checks for a clear differential response rather than just a one-cycle
// difference.
// ------------------------------------------------------------
task automatic test_steering;
    int l1, l2, r1, r2;
    steerPot = 12'hA40;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    if (l1 - r1 < 32 || r2 - l2 < 32)
        $fatal(1, "High steering pot did not increase left vs right drive: %0d %0d", l1,r1);

    // ------------------------------------------------------------
    // OPPOSITE DIRECTION
    // Next, we move the potentiometer below center. We expect both PWM differences to reverse.
    // Testing both directions helps us catch a sign error or swapped motor control signals. After
    // the test, we return steering to center.
    // ------------------------------------------------------------
    steerPot = 12'h5C0;
    cycles(42000);
    measure_pwm(l1, l2, r1, r2);
    if (r1 - l1 < 32 || l2 - r2 < 32)
        $fatal(1, "Low steering pot did not increase right vs left drive: %0d %0d", l1,r1);
    steerPot = CENTER_STEER;
    $display("PASS steering in both directions");
endtask

// ------------------------------------------------------------
// DEMO 5 - BATTERY WARNING
// For this test, we want to check the exact battery threshold, not just a very low battery
// value. We use hex 7FF and 800, two adjacent values on either side of the low-battery
// decision. The ADC sends the reading to the DUT, and below the threshold we expect batt_low
// to go high.
// ------------------------------------------------------------
task automatic test_battery;
    bit seen_high, seen_low;
    batt = 12'h7FF;
    cycles(42000);
    if (iDUT.batt_low !== 1'b1)
        $fatal(1, "ADC battery reading below threshold did not raise batt_low");
    // ------------------------------------------------------------
    // CHECK THE BUZZER OUTPUT
    // Checking the warning flag alone is not enough. We also check that the two piezo outputs are
    // complementary and that the piezo actually switches between high and low. Otherwise, a stuck
    // output could still pass a flag-only test.
    // ------------------------------------------------------------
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
    // ------------------------------------------------------------
    // THRESHOLD RECOVERY
    // At hex 800, we expect the warning flag to clear and both piezo outputs to go low. This
    // checks the boundary condition and recovery. We restore the normal battery value before
    // moving to the next test.
    // ------------------------------------------------------------
    batt = 12'h800;
    cycles(42000);
    if (iDUT.batt_low !== 1'b0 || {piezo,piezo_n} !== 2'b00)
        $fatal(1, "Battery warning did not clear at threshold");
    batt = NORMAL_BATT;
    $display("PASS low battery warning and recovery");
endtask

// Inject a high PID demand to exercise the warning path deterministically.
// ------------------------------------------------------------
// DEMO 9 - SPEED WARNING
// To test the speed warning, we force the internal PID control signal to a high value. This is
// a white-box test: we can trigger the warning path directly without relying on the physical
// model to produce a high demand at a specific time. We check both the too_fast flag and the
// buzzer mode, so we know that the correct warning is selected.
// ------------------------------------------------------------
task automatic test_speed_warning;
    bit seen_high, seen_low;
    force iDUT.iBAL.PID_cntrl = 12'sh700;
    cycles(16);
    if (iDUT.too_fast !== 1'b1 || iDUT.iBUZZ.active_mode !== iDUT.iBUZZ.MODE_FAST)
        $fatal(1, "High PID demand did not select the speed warning");
    // ------------------------------------------------------------
    // OUTPUT AND RECOVERY
    // We also check that the piezo outputs are complementary and that the piezo toggles. Then we
    // release the forced PID value and check that too_fast clears. This verifies the warning logic
    // and its recovery after high PID demand, rather than measuring actual physical speed.
    // ------------------------------------------------------------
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

// ------------------------------------------------------------
// OVERCURRENT HELPER - TIMING
// We use the PWM counter to inject a fault at a specific point in a PWM frame. That lets us
// test the difference between a pulse inside and outside the blanking window.
// ------------------------------------------------------------
task automatic wait_pwm_count(input logic [10:0] target);
    for (int i = 0; i < PWM_PERIOD; i++) begin
        if (iDUT.iDRV.iPWM_lft.cnt === target)
            return;
        cycles(1);
    end
    $fatal(1, "Timed out waiting for PWM counter %0d", target);
endtask

// ------------------------------------------------------------
// OVERCURRENT HELPER - FAULT INJECTION
// This task generates an eight-cycle overcurrent pulse on either motor, then clears the fault
// and waits four more cycles before the next check.
// ------------------------------------------------------------
task automatic pulse_overcurrent(input bit right_motor);
    OVR_I_lft = !right_motor;
    OVR_I_rght = right_motor;
    cycles(8);
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    cycles(4);
endtask

// ------------------------------------------------------------
// DEMO 11 - OVERCURRENT PROTECTION
// This test checks how the motor driver handles faults at different points in the PWM cycle.
// First, we inject a pulse at count 100, inside the blanking window. The purpose of blanking
// is to avoid responding to short transients during the switching interval. We check that both
// PWM1 outputs are still high after this pulse.
// ------------------------------------------------------------
task automatic test_overcurrent;
    int l1, l2, r1, r2;
    wait_pwm_count(11'd100);
    pulse_overcurrent(0);
    if (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1)
        $fatal(1, "An overcurrent pulse in the blanking window cut PWM");

    // ------------------------------------------------------------
    // TEMPORARY SHUTDOWN AND RECOVERY
    // Next, we inject faults at count 512, outside the blanking window. We expect all four PWM
    // outputs to be low after the fault pulse. In the early frames we also check that PWM recovers
    // in the next frame. We alternate between the left and right motors for 34 frames to test
    // repeated faults on both sides.
    // ------------------------------------------------------------
    for (int frame = 0; frame < 34; frame++) begin
        wait_pwm_count(11'd512);
        if (frame < 2 && (PWM1_lft !== 1'b1 || PWM1_rght !== 1'b1))
            $fatal(1, "PWM did not recover in the next frame");
        pulse_overcurrent(frame[0]);
        if (motor_pwm !== 4'b0000)
            $fatal(1, "Overcurrent on motor %0d did not cut PWM", frame[0]);
    end
    // ------------------------------------------------------------
    // LATCHED SHUTDOWN
    // After repeated overcurrent events, we expect the shutdown flag to latch high. Even after the
    // fault signal is removed, the motors should stay off. We measure all four outputs over a full
    // PWM period and require zero high cycles. This checks that the system does not restart on its
    // own after a latched fault.
    // ------------------------------------------------------------
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b1)
        $fatal(1, "Repeated overcurrent did not latch shutdown");
    measure_pwm(l1, l2, r1, r2);
    if ((l1 + l2 + r1 + r2) != 0)
        $fatal(1, "PWM resumed without a reset after latched shutdown");

    // ------------------------------------------------------------
    // RESET RECOVERY
    // Finally, we reset the system and check that the shutdown flag clears and the PWM returns to
    // the expected neutral range. This completes the protection sequence: blanking, temporary
    // cutoff, recovery, latched shutdown, and reset recovery.
    // ------------------------------------------------------------
    RST_n = 0;
    cycles(8);
    RST_n = 1;
    cycles(3 * PWM_PERIOD);
    measure_pwm(l1, l2, r1, r2);
    if (iDUT.iDRV.OVR_I_shtdwn !== 1'b0 || l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Reset did not clear shutdown and restore neutral PWM");
    $display("PASS left/right overcurrent, blanking, latched shutdown and reset");
endtask

// ------------------------------------------------------------
// MAIN TEST SEQUENCE - START DEMO HERE AFTER ARCHITECTURE
// This task runs the tests in the order a user would operate the Segway, starting with
// initialization, then startup, normal operation, shutdown, and fault testing.
// ------------------------------------------------------------
task automatic test_system;
    int l1, l2, r1, r2;
    // ------------------------------------------------------------
    // DEMO 4 CONTINUED - SENSOR INITIALIZATION
    // After reset, we give the sensors time to initialize. We check that the inertial sensor setup
    // is complete, the ADC readings match our inputs, and the system starts powered off with
    // steering disabled. We then check neutral PWM by requiring at least 900 high cycles on each
    // output over one period.
    // ------------------------------------------------------------
    cycles(125000);
    if (iPHYS.NEMO_setup !== 1'b1 || iDUT.batt !== NORMAL_BATT ||
        iDUT.steer_pot !== CENTER_STEER || iDUT.rider_off !== 1'b1 ||
        iDUT.pwr_up !== 1'b0 || iDUT.en_steer !== 1'b0)
        $fatal(1, "Sensor initialization or reset defaults failed");
    measure_pwm(l1, l2, r1, r2);
    if (l1 < 900 || l2 < 900 || r1 < 900 || r2 < 900)
        $fatal(1, "Missing neutral PWM");
    // ------------------------------------------------------------
    // INVALID COMMAND
    // We also send an invalid command, X. The system must stay powered off. This checks that an
    // unrelated UART command does not start the Segway.
    // ------------------------------------------------------------
    send_command("X");
    if (iDUT.pwr_up !== 1'b0)
        $fatal(1, "Invalid UART command powered up DUT");
    $display("PASS reset, sensors, neutral PWM and invalid command");

    // ------------------------------------------------------------
    // DEMO 5 - BATTERY
    // Now we run the battery warning and threshold recovery test. [Jump to test_battery.]
    // ------------------------------------------------------------
    test_battery();
    // ------------------------------------------------------------
    // DEMO 6 - RIDER DETECTION
    // We simulate a rider stepping onto the platform one foot at a time. First, we set the left
    // load cell to hex 300 and leave the right side at zero. We verify that the ADC readings are
    // correct and that steering stays disabled. This checks the system does not enable steering
    // for an unbalanced rider.
    // ------------------------------------------------------------
    ld_cell_lft = RIDER_LOAD;
    cycles(90000);
    if (iDUT.lft_ld !== RIDER_LOAD || iDUT.rght_ld !== 12'h000 ||
        iDUT.en_steer !== 1'b0)
        $fatal(1, "An unbalanced rider enabled steering or ADC load readings are wrong");
    // ------------------------------------------------------------
    // BALANCED RIDER
    // Next, we apply the same load to the right side and wait for the control logic to update. We
    // expect en_steer to go high and rider_off to go low. This checks the transition from an
    // unbalanced rider to a balanced rider.
    // ------------------------------------------------------------
    ld_cell_rght = RIDER_LOAD;
    cycles(90000);
    if (iDUT.rght_ld !== RIDER_LOAD || iDUT.en_steer !== 1'b1 ||
        iDUT.rider_off !== 1'b0)
        $fatal(1, "Balanced rider did not enable steering");
    // ------------------------------------------------------------
    // VALID START COMMAND
    // Once the rider is on, we send G through the UART transmitter and check that pwr_up goes
    // high. Together, these tests check the ADC readings, rider detection, steering enable, and
    // UART control in the full system.
    // ------------------------------------------------------------
    send_command(GO);
    if (iDUT.pwr_up !== 1'b1)
        $fatal(1, "G command did not enable power");
    cycles(350000);
    $display("PASS balanced rider and UART start");

    // ------------------------------------------------------------
    // DEMOS 7-9 - NORMAL OPERATION
    // Now that the system is on, we test positive and negative leaning, steering in both
    // directions, and the high-PID warning. [Jump to test_step, test_steering, and
    // test_speed_warning.]
    // ------------------------------------------------------------
    test_step(16'sh0FFF);
    test_step(-16'sh0FFF);
    test_steering();
    test_speed_warning();
    // ------------------------------------------------------------
    // DEMO 10 - SAFE POWER-OFF
    // We send S while the rider is still on the Segway. Turning off the balance control while the
    // rider is standing on the platform would be unsafe, so we check that pwr_up stays high. Then
    // we remove the weight from both load cells and wait for the system to detect that the rider
    // has stepped off. Only then should power and steering turn off, with rider_off high. This
    // verifies that the stop command works together with rider detection.
    // ------------------------------------------------------------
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

    // ------------------------------------------------------------
    // DEMO 11 - FAULT PROTECTION
    // The last test checks the motor driver fault handling and reset recovery. [Jump to
    // test_overcurrent.]
    // ------------------------------------------------------------
    test_overcurrent();
endtask

// ------------------------------------------------------------
// DEMO 12 - RESULTS
// The main initial block calls init_system and test_system. Each test reports a failure
// through fatal if a condition is not met. If we reach PASS Segway_tb, every check in this
// test sequence has passed. This gives us repeatable results without having to manually
// inspect every waveform. It verifies the scenarios we defined, but it does not mean we have
// tested every possible input or timing condition.
// ------------------------------------------------------------
initial begin
    init_system();
    test_system();
    $display("PASS Segway_tb");
    $finish;
end

endmodule
