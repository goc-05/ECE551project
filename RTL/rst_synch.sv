// Reset synchronizer: asserts asynchronously, de-asserts on negative edge of clk
module rst_synch (
    input  logic clk,
    input  logic RST_n,   // raw push-button input (async, active low)
    output logic rst_n    // synchronized global reset
);
    logic q1;

    always_ff @(negedge clk or negedge RST_n) begin
        if (!RST_n) begin
            q1    <= 1'b0;
            rst_n <= 1'b0;
        end else begin
            q1    <= 1'b1;   // first flop D tied to 1'b1
            rst_n <= q1;     // second flop: double-flop for metastability
        end
    end
endmodule
