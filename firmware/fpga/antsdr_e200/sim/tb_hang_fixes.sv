// Directed tests for three ways one bad word used to hang the TX path until a radio reset:
//   A. new_tx_control: a packet timestamped far in the future must error out, not wait forever.
//   B. stream_split: a packet for an unknown UDP port must be dropped, not block the input.
//   C. deep_fifo_to_radio: a header with length 0 must be skipped, not end framing for good.
// Each test then checks that the next good packet still gets through.
//
// Run (Vivado xsim):  ./run_hang_sim.sh
`timescale 1ns / 1ps

module tb_hang_fixes;
	reg clk = 0;
	always #5 clk = ~clk;
	reg reset = 1;
	integer errors = 0;

	task automatic check(input cond, input [8*64-1:0] what);
		if (!cond) begin errors = errors + 1; $display("FAIL: %0s", what); end
		else $display("ok:   %0s", what);
	endtask

	// ================= A. new_tx_control =================
	reg set_stb = 0; reg [7:0] set_addr = 0; reg [31:0] set_data = 0;
	reg [63:0] vita_time = 64'd1000;
	always @(posedge clk) vita_time <= vita_time + 1;
	reg [175:0] s_tdata = 0; reg s_tvalid = 0; wire s_tready;
	wire ack_or_error, packet_consumed; wire [63:0] error_code;
	new_tx_control #(.BASE(0)) txc (
		.clk(clk), .reset(reset), .clear(1'b0),
		.set_stb(set_stb), .set_addr(set_addr), .set_data(set_data),
		.vita_time(vita_time), .ack_or_error(ack_or_error), .packet_consumed(packet_consumed),
		.seqnum(), .error_code(error_code), .sid(),
		.sample_tdata(s_tdata), .sample_tvalid(s_tvalid), .sample_tready(s_tready),
		.sample(), .run(), .strobe(1'b1), .debug());
	// {odd, send_at, eob, eop, seqnum, sid, time, sample0, sample1}
	function [175:0] tx_word(input send_at, input eop, input [11:0] seq, input [63:0] t);
		tx_word = {1'b1, send_at, 1'b0, eop, seq, 32'h50, t, 32'h1111, 32'h2222};
	endfunction

	integer n; reg got_time_error; integer consumed;
	always @(posedge clk) if (ack_or_error && error_code[63:32] == 32'd8) got_time_error <= 1;
	always @(posedge clk) if (packet_consumed) consumed = consumed + 1;

	// ================= B. stream_split =================
	reg [63:0] ss_tdata = 0; reg [15:0] ss_tuser = 0; reg ss_tlast = 0, ss_tvalid = 0; wire ss_tready;
	wire [63:0] o0_tdata, o1_tdata; wire o0_tlast, o0_tvalid, o1_tlast, o1_tvalid;
	stream_split #(.BUFFER(0)) ss (
		.clk(clk), .reset(reset), .clear(1'b0),
		.i_tdata(ss_tdata), .i_tuser(ss_tuser), .i_tlast(ss_tlast), .i_tvalid(ss_tvalid), .i_tready(ss_tready),
		.o0_tdata(o0_tdata), .o0_tlast(o0_tlast), .o0_tvalid(o0_tvalid), .o0_tready(1'b1),
		.o1_tdata(o1_tdata), .o1_tlast(o1_tlast), .o1_tvalid(o1_tvalid), .o1_tready(1'b1));
	integer o1_last_seen; reg ss_done;
	always @(posedge clk) if (o1_tvalid && o1_tlast) o1_last_seen = o1_last_seen + 1;

	task automatic ss_send(input [15:0] port, input integer words);
		integer w;
		for (w = 0; w < words; w = w + 1) begin
			ss_tdata <= w; ss_tuser <= port; ss_tlast <= (w == words - 1); ss_tvalid <= 1;
			@(posedge clk); while (!ss_tready) @(posedge clk);
		end
		ss_tvalid <= 0; ss_tlast <= 0;
	endtask

	// ================= C. deep_fifo_to_radio =================
	reg [63:0] df_q [0:63]; integer df_wp = 0, df_rp = 0;
	wire df_tvalid = df_rp < df_wp;
	wire df_tready;
	wire [63:0] tx_tdata; wire tx_tlast, tx_tvalid;
	deep_fifo_to_radio d2r (
		.clk(clk), .rst(reset),
		.h2c_fifo_post_tdata(df_tvalid ? df_q[df_rp] : 64'd0), .h2c_fifo_post_tvalid(df_tvalid),
		.h2c_fifo_post_tready(df_tready), .h2c_fifo_post_rd_count(9'd0), .h2c_fifo_pre_wr_count(9'd0),
		.tx_tdata(tx_tdata), .tx_tlast(tx_tlast), .tx_tvalid(tx_tvalid), .tx_tready(1'b1));
	always @(posedge clk) if (df_tvalid && df_tready) df_rp <= df_rp + 1;
	integer tx_last_seen; reg [63:0] tx_last_word;
	always @(posedge clk) if (tx_tvalid && tx_tlast) begin tx_last_seen = tx_last_seen + 1; tx_last_word = tx_tdata; end
	// CHDR data header: type 00 (data), has_time 0, seq, length in bytes, SID 0x50
	function [63:0] chdr_hdr(input [11:0] seq, input [15:0] len);
		chdr_hdr = {4'b0000, seq, len, 32'h50};
	endfunction

	initial begin
		repeat (5) @(posedge clk);
		reset <= 0;
		@(posedge clk);
		set_stb <= 1; set_addr <= 0; set_data <= 32'd2; // error policy: next_packet
		@(posedge clk); set_stb <= 0;
		repeat (3) @(posedge clk);

		// ---- A ---- (only a burst's first packet is time-checked, so this runs from idle)
		got_time_error = 0; consumed = 0;
		s_tdata <= tx_word(1'b1, 1'b1, 12'd0, vita_time + 64'd1000000); s_tvalid <= 1; // 1M ticks ahead
		repeat (50) @(posedge clk);
		check(consumed == 0 && !s_tready && !got_time_error, "A: packet 1M ticks ahead still waits for its time");
		s_tvalid <= 0;
		@(posedge clk);
		s_tdata <= tx_word(1'b1, 1'b1, 12'd0, 64'hFFFF_0000_0000_0000); s_tvalid <= 1; // far future
		for (n = 0; n < 50 && !packet_consumed; n = n + 1) @(posedge clk);
		s_tvalid <= 0;
		@(posedge clk);
		check(got_time_error, "A: far-future packet reports a time error");
		check(consumed == 1, "A: far-future packet is consumed (acks keep flowing)");
		s_tdata <= tx_word(1'b1, 1'b1, 12'd1, vita_time + 64'd20); s_tvalid <= 1; // 20 ticks ahead: legit
		for (n = 0; n < 100 && consumed < 2; n = n + 1) @(posedge clk);
		s_tvalid <= 0;
		check(consumed == 2, "A: near-future packet then plays out");

		// ---- B ----
		o1_last_seen = 0;
		ss_done = 0;
		fork
			begin ss_send(16'd12345, 4); ss_done = 1; end // unknown port
			begin repeat (100) @(posedge clk); end
		join_any
		disable fork;
		ss_tvalid <= 0;
		check(ss_done, "B: unknown-port packet is drained");
		ss_send(16'd49202, 3); // TX data port
		repeat (3) @(posedge clk);
		check(o1_last_seen == 1, "B: next TX data packet reaches the data output");

		// ---- C ----
		tx_last_seen = 0;
		df_q[0] = chdr_hdr(12'd7, 16'd0);              // garbled: data header, length 0
		df_q[1] = 64'h0123_4567_89ab_cdef;            // junk
		df_q[2] = chdr_hdr(12'd8, 16'd24);            // good: header + 2 words
		df_q[3] = 64'hAAAA; df_q[4] = 64'hBBBB;
		df_q[5] = chdr_hdr(12'd9, 16'd16);            // good: header + 1 word
		df_q[6] = 64'hCCCC;
		df_wp = 7;
		repeat (40) @(posedge clk);
		check(tx_last_seen == 2, "C: both good packets after a length-0 header end with tlast");
		check(tx_last_word == 64'hCCCC, "C: framing is on the real packet boundary");

		$display("%0s errors=%0d", errors == 0 ? "PASS" : "FAIL", errors);
		// $fatal makes xsim exit non-zero, so the launcher's status reflects the result
		if (errors != 0)
			$fatal(1, "%0d check(s) failed", errors);
		$finish;
	end
endmodule
