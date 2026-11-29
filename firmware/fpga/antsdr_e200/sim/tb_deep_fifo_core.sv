// Testbench for deep_fifo_core: a counting word stream goes in, a stalling consumer takes it out,
// and every word must come out once, in order. Stalls long enough to push the core into its DDR
// mode. The AXI slave accepts beats with random delays and only stores a burst when it returns the
// write response, as the Zynq HP port may. Plain behavioural FIFOs stand in for the xpm FIFOs.
//
// Run (Vivado xsim):  ./run_sim.sh [core.v] [seed ...]   (seeds go to xsim -sv_seed)
`timescale 1ns / 1ps

module tb_deep_fifo_core;
	localparam BURST = 256;
	localparam DW = 64;
	localparam CW = 10;          // FIFO count width, as deepfifo_module sets it
	localparam DEPTH = 512;
	localparam MEM_WORDS = 1 << 20; // 8 MB: more than the test can queue
	localparam N_WORDS = 400000; // words to push through

	reg clk = 0;
	always #5 clk = ~clk;
	reg rstn = 0;

	integer seed;
	integer errors = 0;
	integer ddr_cycles = 0;

	// ---------------- pre fifo (fwft) ----------------
	reg [DW-1:0] pre_mem [0:DEPTH-1];
	integer pre_wp = 0, pre_rp = 0;
	wire [CW-1:0] pre_count = pre_wp - pre_rp;
	wire pre_empty = (pre_wp == pre_rp);
	wire pre_full = (pre_wp - pre_rp) == DEPTH;
	wire [DW-1:0] pre_dout = pre_mem[pre_rp % DEPTH]; // stale word when empty, as hardware gives
	wire pre_rd_en;

	// ---------------- post fifo (fwft) ----------------
	reg [DW-1:0] post_mem [0:DEPTH-1];
	integer post_wp = 0, post_rp = 0;
	wire [CW-1:0] post_count = post_wp - post_rp;
	wire post_full = (post_wp - post_rp) == DEPTH;
	wire post_wr_en;
	wire [DW-1:0] post_din;

	// ---------------- AXI ----------------
	wire [3:0] awid, arid;
	wire [31:0] awaddr, araddr;
	wire [7:0] awlen, arlen;
	wire [2:0] awsize, arsize, awprot, arprot;
	wire [1:0] awburst, arburst;
	wire awlock, arlock;
	wire [3:0] awcache, arcache, awqos, arqos;
	wire [3:0] awuser, aruser, wuser;
	wire awvalid, wvalid, wlast, bready, arvalid, rready;
	wire [DW-1:0] wdata;
	wire [7:0] wstrb;
	reg awready = 0, wready = 0, bvalid = 0, arready = 0, rvalid = 0, rlast = 0;
	reg [DW-1:0] rdata = 0;

	deep_fifo_core #(
		.log2_ram_size_addr(26),
		.FIFO_POST_WR_DATA_COUNT_WIDTH(CW),
		.fifo_pre_threshold(128),
		.fifo_post_threshold(128),
		.C_M_AXI_TARGET_SLAVE_BASE_ADDR(32'h18000000),
		.C_M_AXI_BURST_LEN(BURST),
		.C_M_AXI_ID_WIDTH(4),
		.C_M_AXI_DATA_WIDTH(DW),
		.C_M_AXI_AWUSER_WIDTH(4), .C_M_AXI_ARUSER_WIDTH(4), .C_M_AXI_WUSER_WIDTH(4),
		.C_M_AXI_RUSER_WIDTH(4), .C_M_AXI_BUSER_WIDTH(4)
	) dut (
		.fifo_pre_rd_en(pre_rd_en), .fifo_pre_empty(pre_empty), .fifo_pre_dout(pre_dout),
		.fifo_pre_rd_count(pre_count),
		.fifo_post_wr_en(post_wr_en), .fifo_post_full(post_full), .fifo_post_din(post_din),
		.fifo_post_wr_count(post_count),
		.M_AXI_ACLK(clk), .M_AXI_ARESETN(rstn),
		.M_AXI_AWID(awid), .M_AXI_AWADDR(awaddr), .M_AXI_AWLEN(awlen), .M_AXI_AWSIZE(awsize),
		.M_AXI_AWBURST(awburst), .M_AXI_AWLOCK(awlock), .M_AXI_AWCACHE(awcache), .M_AXI_AWPROT(awprot),
		.M_AXI_AWQOS(awqos), .M_AXI_AWUSER(awuser), .M_AXI_AWVALID(awvalid), .M_AXI_AWREADY(awready),
		.M_AXI_WDATA(wdata), .M_AXI_WSTRB(wstrb), .M_AXI_WLAST(wlast), .M_AXI_WUSER(wuser),
		.M_AXI_WVALID(wvalid), .M_AXI_WREADY(wready),
		.M_AXI_BID(4'd0), .M_AXI_BRESP(2'b00), .M_AXI_BUSER(4'd0), .M_AXI_BVALID(bvalid), .M_AXI_BREADY(bready),
		.M_AXI_ARID(arid), .M_AXI_ARADDR(araddr), .M_AXI_ARLEN(arlen), .M_AXI_ARSIZE(arsize),
		.M_AXI_ARBURST(arburst), .M_AXI_ARLOCK(arlock), .M_AXI_ARCACHE(arcache), .M_AXI_ARPROT(arprot),
		.M_AXI_ARQOS(arqos), .M_AXI_ARUSER(aruser), .M_AXI_ARVALID(arvalid), .M_AXI_ARREADY(arready),
		.M_AXI_RID(4'd0), .M_AXI_RDATA(rdata), .M_AXI_RRESP(2'b00), .M_AXI_RLAST(rlast), .M_AXI_RUSER(4'd0),
		.M_AXI_RVALID(rvalid), .M_AXI_RREADY(rready)
	);

	// ---------------- producer: host packets arrive in bursts with gaps ----------------
	reg [DW-1:0] next_in = 64'h1;
	integer gap = 0;
	always @(posedge clk) if (rstn) begin
		if (gap > 0) gap <= gap - 1;
		else if (!pre_full && next_in <= N_WORDS && ($urandom % 10) < 7) begin
			pre_mem[pre_wp % DEPTH] <= next_in;
			pre_wp <= pre_wp + 1;
			next_in <= next_in + 1;
			if (($urandom % 64) == 0) gap <= $urandom % 300;
		end
	end
	always @(posedge clk) if (rstn && pre_rd_en && !pre_empty) pre_rp <= pre_rp + 1;

	// ---------------- consumer: radio, with long stalls ----------------
	reg [DW-1:0] expect_out = 64'h1;
	integer stall = 0;
	always @(posedge clk) if (rstn) begin
		if (post_wr_en) begin
			if (post_full) begin errors = errors + 1; $display("%t post fifo overflow", $time); end
			post_mem[post_wp % DEPTH] <= post_din;
			post_wp <= post_wp + 1;
		end
		if (stall > 0) stall <= stall - 1;
		else if (post_wp != post_rp && ($urandom % 4) != 0) begin
			if (post_mem[post_rp % DEPTH] !== expect_out) begin
				errors = errors + 1;
				if (errors <= 10) $display("%t got %0d expected %0d", $time, post_mem[post_rp % DEPTH], expect_out);
				expect_out <= post_mem[post_rp % DEPTH] + 1; // resync on the stream
			end else
				expect_out <= expect_out + 1;
			post_rp <= post_rp + 1;
			if (($urandom % 2000) == 0) stall <= 2000 + $urandom % 20000;
		end
	end
	always @(posedge clk) if (!dut.bypass_mode) ddr_cycles = ddr_cycles + 1;

	// ---------------- AXI slave ----------------
	reg [DW-1:0] mem [0:MEM_WORDS-1];
	integer i;
	initial for (i = 0; i < MEM_WORDS; i = i + 1) mem[i] = 64'hDEAD_0000_0000_0000 | i;
	function integer widx(input [31:0] a); widx = ((a - 32'h18000000) >> 3) % MEM_WORDS; endfunction

	// write address and data: up to 8 accepted bursts waiting for their response
	reg [31:0] aw_q [0:7]; integer aw_n = 0;
	reg [DW-1:0] wbuf [0:8*BURST-1]; integer w_beats = 0, w_bursts = 0;
	integer b_delay [0:7]; integer b_n = 0;
	integer k;
	always @(posedge clk) if (rstn) begin
		awready <= ($urandom % 3) == 0;
		if (awvalid && awready) begin aw_q[aw_n] = awaddr; aw_n = aw_n + 1; end
		wready <= ($urandom % 3) != 0;
		if (wvalid && wready) begin
			wbuf[w_bursts * BURST + w_beats] = wdata;
			w_beats = w_beats + 1;
			if (wlast !== (w_beats == BURST)) begin errors = errors + 1; $display("%t bad WLAST", $time); end
			if (w_beats == BURST) begin
				w_beats = 0; w_bursts = w_bursts + 1;
				b_delay[b_n] = $urandom % 200; b_n = b_n + 1;
			end
		end
		// responses in order; the burst reaches memory when its response is sent
		if (bvalid && bready) begin
			for (k = 0; k < BURST; k = k + 1) mem[widx(aw_q[0]) + k] = wbuf[k];
			for (k = 0; k < 7; k = k + 1) aw_q[k] = aw_q[k + 1];
			for (k = 0; k < 7 * BURST; k = k + 1) wbuf[k] = wbuf[k + BURST];
			aw_n = aw_n - 1; w_bursts = w_bursts - 1;
			for (k = 0; k < 7; k = k + 1) b_delay[k] = b_delay[k + 1];
			b_n = b_n - 1;
			bvalid <= 0;
		end else if (!bvalid && b_n > 0 && aw_n > 0) begin
			if (b_delay[0] == 0) bvalid <= 1; else b_delay[0] = b_delay[0] - 1;
		end
	end

	// read: one burst at a time, data taken from memory as each beat is sent
	reg [31:0] r_addr; integer r_beat = 0; reg r_busy = 0; integer r_lat = 0;
	always @(posedge clk) if (rstn) begin
		arready <= !r_busy && (($urandom % 3) == 0);
		if (arvalid && arready && !r_busy) begin
			r_busy <= 1; r_addr <= araddr; r_beat = 0; r_lat = 5 + $urandom % 20;
		end
		if (rvalid && rready) begin
			r_beat = r_beat + 1;
			rvalid <= 0; rlast <= 0;
			if (r_beat == BURST) r_busy <= 0;
		end else if (r_busy && !rvalid) begin
			if (r_lat > 0) r_lat = r_lat - 1;
			else if (($urandom % 4) != 0) begin
				rvalid <= 1; rdata <= mem[widx(r_addr) + r_beat]; rlast <= (r_beat == BURST - 1);
			end
		end
	end

	// ---------------- run ----------------
	integer t;
	initial begin
		if (!$value$plusargs("seed=%d", seed)) seed = 1;
		repeat (10) @(posedge clk);
		rstn = 1;
		for (t = 0; t < 20_000_000 && expect_out <= N_WORDS && errors < 1000; t = t + 1) @(posedge clk);
		$display("seed=%0d words_out=%0d errors=%0d ddr_mode_cycles=%0d %s", seed, expect_out - 1, errors,
			ddr_cycles, (errors == 0 && expect_out > N_WORDS) ? "PASS" : "FAIL");
		// $fatal makes xsim exit non-zero, so the launcher's status reflects the result
		if (errors != 0)
			$fatal(1, "seed=%0d: %0d stream errors", seed, errors);
		if (expect_out <= N_WORDS)
			$fatal(1, "seed=%0d: timed out after %0d of %0d words", seed, expect_out - 1, N_WORDS);
		$finish;
	end
endmodule
