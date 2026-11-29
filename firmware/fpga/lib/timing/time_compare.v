//
// Copyright 2011-2012 Ettus Research LLC
// Copyright 2018 Ettus Research, a National Instruments Company
//
// SPDX-License-Identifier: LGPL-3.0-or-later
//



// 64 bits worth of ticks
//
// Not concerned with clock wrapping, human race will likely have extermintated it's self by this time.
//

module time_compare
  #(
   // A trigger more than 2^TOO_EARLY_BITS ticks ahead (over 4 s at 61.44 MS/s) is too_early.
   parameter TOO_EARLY_BITS = 28
  )
  (
   input clk,
   input reset,
   input [63:0] time_now,
   input [63:0] trigger_time,
   output now,
   output early,
   output late,
   output too_early);

/*
   reg [63:0] time_diff;

   always @(posedge clk) begin
        if (reset) begin
            time_diff <= 64'b0;
            now <= 1'b0;
            late <= 1'b0;
            early <= 1'b0;
        end
        else begin
          time_diff <= trigger_time - time_now;
          now <= ~(|time_diff);
          late <= time_diff[63];
          early <= ~now & ~late;
       end
   end
   //assign now = ~(|time_diff);
   //assign late = time_diff[63];
   //assign early = ~now & ~late;
   assign too_early = 0; //not implemented
*/

    assign now = time_now == trigger_time;
    assign late = time_now > trigger_time;
    assign early = ~now & ~late;
    // A garbled timestamp is almost always far in the future; new_tx_control waited on one
    // forever, with no flow-control acks, until the radio was power-cycled.
    wire [63:0] ticks_ahead = trigger_time - time_now;
    assign too_early = early & (|ticks_ahead[63:TOO_EARLY_BITS]);

endmodule // time_compare
