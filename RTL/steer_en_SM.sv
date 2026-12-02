module steer_en_SM(clk,rst_n,tmr_full,sum_gt_min,sum_lt_min,diff_gt_1_4,
                   diff_gt_15_16,clr_tmr,en_steer,rider_off);

  input clk;				// 50MHz clock
  input rst_n;				// Active low asynch reset
  input tmr_full;			// asserted when timer reaches 1.3 sec
  input sum_gt_min;			// asserted when left and right load cells together exceed min rider weight
  input sum_lt_min;			// asserted when left_and right load cells are less than min_rider_weight

  /////////////////////////////////////////////////////////////////////////////
  // HEY HOFFMAN...you are a moron.  sum_gt_min would simply be ~sum_lt_min. 
  // Why have both signals coming to this unit??  ANSWER: What if we had a rider
  // (a child) who's weigth was right at the threshold of MIN_RIDER_WEIGHT?
  // We would enable steering and then disable steering then enable it again,
  // ...  We would make that child crash(children are light and flexible and 
  // resilient so we don't care about them, but it might damage our Segway).
  // We can solve this issue by adding hysteresis.  So sum_gt_min is asserted
  // when the sum of the load cells exceeds MIN_RIDER_WEIGHT + HYSTERESIS and
  // sum_lt_min is asserted when the sum of the load cells is less than
  // MIN_RIDER_WEIGHT - HYSTERESIS.  Now we have noise rejection for a rider
  // who's weight is right at the threshold.  This hysteresis trick is as old
  // as the hills, but very handy...remember it.
  //////////////////////////////////////////////////////////////////////////// 

  input diff_gt_1_4;		// asserted if load cell difference exceeds 1/4 sum (rider not situated)
  input diff_gt_15_16;		// asserted if load cell difference is great (rider stepping off)
  output logic clr_tmr;		// clears the 1.3sec timer
  output logic en_steer;	// enables steering (goes to balance_cntrl)
  output logic rider_off;	// held high in intitial state when waiting for sum_gt_min
  
  ////////////////////////////////////////////////////////////
  // State encoding
  // IMPORTANT:
  // Keep IDLE = 2'b00 in case the testbench checks it.
  ////////////////////////////////////////////////////////////
  typedef enum logic [1:0] {
    IDLE         = 2'b00,
    WAIT_BALANCE = 2'b01,
    STEER_ENABLE = 2'b10
  } state_t;

  state_t state, nxt_state;
  
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      state <= IDLE;
    else
      state <= nxt_state;
  end
  
   ////////////////////////////////////////////////////////////
  // Next-state logic
  ////////////////////////////////////////////////////////////
  always_comb begin
    // default: stay where you are
    nxt_state = state;

    case (state)

      ////////////////////////////////////////////////////////
      // IDLE:
      // wait until total rider weight is definitely above threshold
      ////////////////////////////////////////////////////////
      IDLE: begin
        if (sum_gt_min)
          nxt_state = WAIT_BALANCE;
      end

      ////////////////////////////////////////////////////////
      // WAIT_BALANCE:
      // rider is on, now wait until balanced for 1.3 sec
      ////////////////////////////////////////////////////////
      WAIT_BALANCE: begin
        if (sum_lt_min)
          nxt_state = IDLE;                  // rider stepped off
        else if (diff_gt_1_4)
          nxt_state = WAIT_BALANCE;          // still unbalanced, keep waiting
        else if (tmr_full)
          nxt_state = STEER_ENABLE;          // balanced long enough
      end

      ////////////////////////////////////////////////////////
      // STEER_ENABLE:
      // steering is enabled
      ////////////////////////////////////////////////////////
      STEER_ENABLE: begin
        if (sum_lt_min)
          nxt_state = IDLE;                  // knocked off -> highest priority
        else if (diff_gt_15_16)
          nxt_state = WAIT_BALANCE;          // rider stepping off
      end

      default: begin
        nxt_state = IDLE;
      end

    endcase
  end

  ////////////////////////////////////////////////////////////
  // Output logic
  ////////////////////////////////////////////////////////////
  always_comb begin
    // defaults
    clr_tmr   = 1'b0;
    en_steer  = 1'b0;
    rider_off = 1'b0;

    case (state)

      ////////////////////////////////////////////////////////
      // IDLE outputs
      ////////////////////////////////////////////////////////
      IDLE: begin
        clr_tmr   = 1'b1;
        en_steer  = 1'b0;
        rider_off = 1'b1;
      end

      ////////////////////////////////////////////////////////
      // WAIT_BALANCE outputs
      ////////////////////////////////////////////////////////
      WAIT_BALANCE: begin
        en_steer = 1'b0;

        // if rider is unbalanced, clear timer
        if (diff_gt_1_4)
          clr_tmr = 1'b1;
        else
          clr_tmr = 1'b0;

        // if rider weight fell below threshold, report rider off
        if (sum_lt_min)
          rider_off = 1'b1;
        else
          rider_off = 1'b0;
      end

      ////////////////////////////////////////////////////////
      // STEER_ENABLE outputs
      ////////////////////////////////////////////////////////
      STEER_ENABLE: begin
        en_steer = 1'b1;

        // clear timer if rider is stepping off
        if (diff_gt_15_16)
          clr_tmr = 1'b1;
        else
          clr_tmr = 1'b0;

        // if rider is knocked off, report rider off
        if (sum_lt_min)
          rider_off = 1'b1;
        else
          rider_off = 1'b0;
      end

      default: begin
        clr_tmr   = 1'b1;
        en_steer  = 1'b0;
        rider_off = 1'b1;
      end

    endcase
  end

  
endmodule