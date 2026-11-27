`include "axi_defines.sv"

module axi_mem_slave #(
	parameter logic [`AXI_ADDR_WIDTH-1:0] BASE_ADDR      = `AXI_DEFAULT_BASE_ADDR,
	parameter int unsigned                MEM_BYTES      = `AXI_DEFAULT_MEM_BYTES,
	parameter int unsigned                RD_LATENCY     = 0,
	parameter int unsigned                WR_RESP_LATENCY= 0,
	parameter bit                         CHECK_ADDR     = 1
)(
	input  logic                          ACLK,
	input  logic                          ARESETn,

	input  logic [`AXI_ID_WIDTH-1:0]      AWID,
	input  logic [`AXI_ADDR_WIDTH-1:0]    AWADDR,
	input  logic [7:0]                    AWLEN,
	input  logic [2:0]                    AWSIZE,
	input  axi_burst_e                    AWBURST,
	input  logic                          AWLOCK,
	input  logic [3:0]                    AWCACHE,
	input  logic [2:0]                    AWPROT,
	input  logic [3:0]                    AWQOS,
	input  logic [3:0]                    AWREGION,
	input  logic                          AWVALID,
	output logic                          AWREADY,

	input  logic [`AXI_DATA_WIDTH-1:0]    WDATA,
	input  logic [`AXI_STRB_WIDTH-1:0]    WSTRB,
	input  logic                          WLAST,
	input  logic                          WVALID,
	output logic                          WREADY,

	output logic [`AXI_ID_WIDTH-1:0]      BID,
	output axi_resp_e                     BRESP,
	output logic                          BVALID,
	input  logic                          BREADY,

	input  logic [`AXI_ID_WIDTH-1:0]      ARID,
	input  logic [`AXI_ADDR_WIDTH-1:0]    ARADDR,
	input  logic [7:0]                    ARLEN,
	input  logic [2:0]                    ARSIZE,
	input  axi_burst_e                    ARBURST,
	input  logic                          ARLOCK,
	input  logic [3:0]                    ARCACHE,
	input  logic [2:0]                    ARPROT,
	input  logic [3:0]                    ARQOS,
	input  logic [3:0]                    ARREGION,
	input  logic                          ARVALID,
	output logic                          ARREADY,

	output logic [`AXI_ID_WIDTH-1:0]      RID,
	output logic [`AXI_DATA_WIDTH-1:0]    RDATA,
	output axi_resp_e                     RRESP,
	output logic                          RLAST,
	output logic                          RVALID,
	input  logic                          RREADY
);

	logic [7:0] mem [0:MEM_BYTES-1];

	function automatic int unsigned bytes_per_beat(input logic [2:0] size);
		return (1 << int'(size));
	endfunction

	function automatic bit addr_in_range(input logic [`AXI_ADDR_WIDTH-1:0] a);
		longint unsigned a_ext;
		longint unsigned base_ext;
		a_ext    = a;
		base_ext = BASE_ADDR;
		return (a_ext >= base_ext) && (a_ext < (base_ext + MEM_BYTES));
	endfunction

	function automatic int unsigned mem_index(input logic [`AXI_ADDR_WIDTH-1:0] a);
		return int'(a - BASE_ADDR);
	endfunction

	function automatic logic [`AXI_ADDR_WIDTH-1:0] burst_address(
		input logic [`AXI_ADDR_WIDTH-1:0] start_addr,
		input logic [7:0] len,
		input logic [2:0] size,
		input axi_burst_e burst,
		input int unsigned beat_idx
	);
		longint unsigned nbytes;
		longint unsigned nbeats;
		longint unsigned start_ext;
		longint unsigned wrap_bytes;
		longint unsigned wrap_base;
		longint unsigned calc_addr;
		logic [`AXI_ADDR_WIDTH-1:0] result_addr;

		nbytes  = 1 << int'(size);
		nbeats  = int'(len) + 1;
		start_ext = start_addr;
		calc_addr = start_ext;

		case (burst)
			AXI_BURST_FIXED: calc_addr = start_addr;
			AXI_BURST_INCR:  calc_addr = start_ext + (beat_idx * nbytes);
			AXI_BURST_WRAP: begin
				wrap_bytes = nbeats * nbytes;
				if (wrap_bytes != 0) begin
					wrap_base = (start_ext / wrap_bytes) * wrap_bytes;
					calc_addr = wrap_base + ((start_ext - wrap_base + (beat_idx * nbytes)) % wrap_bytes);
				end
			end
			default: calc_addr = start_addr;
		endcase

		result_addr = calc_addr;
		return result_addr;
	endfunction

	function automatic axi_resp_e burst_attribute_resp(
		input logic [`AXI_ADDR_WIDTH-1:0] start_addr,
		input logic [7:0] len,
		input logic [2:0] size,
		input axi_burst_e burst
	);
		int unsigned nbytes;
		int unsigned nbeats;
		logic [`AXI_ADDR_WIDTH-1:0] beat_addr;
		longint unsigned last_byte;
		longint unsigned start_ext;

		nbytes = bytes_per_beat(size);
		nbeats = int'(len) + 1;
		start_ext = start_addr;

		if (burst == AXI_BURST_RSVD) return AXI_RESP_SLVERR;
		if (!(burst inside {AXI_BURST_FIXED, AXI_BURST_INCR, AXI_BURST_WRAP})) return AXI_RESP_SLVERR;
		if (nbytes > `AXI_STRB_WIDTH) return AXI_RESP_SLVERR;
		if ((burst == AXI_BURST_FIXED) && (nbeats > 16)) return AXI_RESP_SLVERR;
		if ((start_ext % nbytes) != 0) return AXI_RESP_SLVERR;

		if (burst == AXI_BURST_WRAP) begin
			if (!(nbeats inside {2, 4, 8, 16})) return AXI_RESP_SLVERR;
		end

		for (int unsigned i = 0; i < nbeats; i++) begin
			beat_addr = burst_address(start_addr, len, size, burst, i);
			last_byte = beat_addr;
			last_byte = last_byte + nbytes - 1;
			if ((start_ext >> 12) != (last_byte >> 12)) return AXI_RESP_SLVERR;
		end

		return AXI_RESP_OKAY;
	endfunction

	function automatic axi_resp_e burst_range_resp(
		input logic [`AXI_ADDR_WIDTH-1:0] start_addr,
		input logic [7:0] len,
		input logic [2:0] size,
		input axi_burst_e burst
	);
		int unsigned nbytes;
		int unsigned nbeats;
		logic [`AXI_ADDR_WIDTH-1:0] beat_addr;

		if (!CHECK_ADDR) return AXI_RESP_OKAY;
		nbytes = bytes_per_beat(size);
		nbeats = int'(len) + 1;
		if (nbytes > `AXI_STRB_WIDTH) return AXI_RESP_OKAY;

		for (int unsigned i = 0; i < nbeats; i++) begin
			beat_addr = burst_address(start_addr, len, size, burst, i);
			for (int unsigned j = 0; j < nbytes; j++) begin
				if (!addr_in_range(beat_addr + j)) return AXI_RESP_DECERR;
			end
		end
		return AXI_RESP_OKAY;
	endfunction

	function automatic logic [`AXI_DATA_WIDTH-1:0] read_beat(
		input logic [`AXI_ADDR_WIDTH-1:0] addr,
		input int unsigned nbytes
	);
		logic [`AXI_DATA_WIDTH-1:0] tmp;
		int unsigned lane;
		tmp = '0;
		for (int unsigned i = 0; i < nbytes; i++) begin
			lane = int'(addr % `AXI_STRB_WIDTH) + i;
			if ((lane < `AXI_STRB_WIDTH) && addr_in_range(addr + i))
				tmp[lane*8 +: 8] = mem[mem_index(addr + i)];
		end
		return tmp;
	endfunction

	task automatic write_beat(
		input logic [`AXI_ADDR_WIDTH-1:0] addr,
		input logic [`AXI_DATA_WIDTH-1:0] data,
		input logic [`AXI_STRB_WIDTH-1:0] strb,
		input int unsigned nbytes
	);
		int unsigned lane;
		for (int unsigned i = 0; i < nbytes; i++) begin
			lane = int'(addr % `AXI_STRB_WIDTH) + i;
			if ((lane < `AXI_STRB_WIDTH) && strb[lane] && addr_in_range(addr + i))
				mem[mem_index(addr + i)] = data[lane*8 +: 8];
		end
	endtask

	typedef struct packed {
		logic [`AXI_ID_WIDTH-1:0]       id;
		logic [`AXI_ADDR_WIDTH-1:0]     addr;
		logic [7:0]                     len;
		logic [2:0]                     size;
		axi_burst_e                     burst;
		logic [15:0]                    bytes;
		axi_resp_e                      base_resp;
		axi_resp_e                      range_resp;
	} req_t;

	req_t aw_fifo[$];
	req_t b_pool[$];

	typedef enum logic [1:0] {W_IDLE, W_DATA, W_RESP} w_state_e;
	w_state_e w_state;

	req_t        w_cur;
	int unsigned w_beat_idx;
	int unsigned w_resp_cnt;

	req_t ar_pool[$];

	typedef enum logic [1:0] {R_IDLE, R_WAIT, R_SEND} r_state_e;
	r_state_e r_state;

	req_t        r_cur;
	int unsigned r_beats_total;
	int unsigned r_beat_idx;
	int unsigned r_lat_cnt;

	assign AWREADY = (aw_fifo.size() < 16);
	assign WREADY  = (w_state == W_DATA);
	assign ARREADY = (ar_pool.size() < 16);

	always_ff @(posedge ACLK or negedge ARESETn) begin
		if (!ARESETn) begin
			for (int i = 0; i < MEM_BYTES; i++) mem[i] <= 8'h00;
			w_state <= W_IDLE;
			w_beat_idx <= 0; w_resp_cnt <= 0;
			aw_fifo.delete();
			b_pool.delete();
			BID <= '0; BRESP <= AXI_RESP_OKAY; BVALID <= 1'b0;

			r_state <= R_IDLE;
			r_beat_idx <= 0; r_lat_cnt <= 0;
			ar_pool.delete();
			RID <= '0; RDATA <= '0; RRESP <= AXI_RESP_OKAY; RLAST <= 1'b0; RVALID <= 1'b0;
		end else begin

			if (AWVALID && AWREADY) begin
				req_t tmp;
				tmp.id = AWID; tmp.addr = AWADDR; tmp.len = AWLEN; tmp.size = AWSIZE; tmp.burst = AWBURST;
				tmp.bytes = bytes_per_beat(AWSIZE);
				tmp.base_resp = burst_attribute_resp(AWADDR, AWLEN, AWSIZE, AWBURST);
				tmp.range_resp= burst_range_resp(AWADDR, AWLEN, AWSIZE, AWBURST);
				aw_fifo.push_back(tmp);
			end

			case (w_state)
				W_IDLE: begin
					BVALID <= 1'b0;
					if (aw_fifo.size() > 0) begin
						w_cur = aw_fifo.pop_front();
						w_beat_idx <= 0;
						w_state    <= W_DATA;
					end
					else if (b_pool.size() > 0 && !BVALID) begin
						 w_state <= W_RESP;
					end
				end

				W_DATA: begin
					if (WVALID && WREADY) begin
						logic [`AXI_ADDR_WIDTH-1:0] beat_addr;
						beat_addr = burst_address(w_cur.addr, w_cur.len, w_cur.size, w_cur.burst, w_beat_idx);
						if ((w_cur.base_resp == AXI_RESP_OKAY) && (w_cur.range_resp == AXI_RESP_OKAY))
							write_beat(beat_addr, WDATA, WSTRB, w_cur.bytes); 

						if (w_beat_idx + 1 >= (int'(w_cur.len) + 1)) begin
							b_pool.push_back(w_cur);
							w_state <= W_IDLE;
						end else begin
							w_beat_idx <= w_beat_idx + 1;
						end
					end
				end

				W_RESP: begin
					 if (!BVALID) begin
							int idx;
							req_t b_item;
							logic [`AXI_ID_WIDTH-1:0] target_id;

							idx = $urandom_range(0, b_pool.size()-1);
							target_id = b_pool[idx].id;

							foreach(b_pool[i]) begin
								 if (b_pool[i].id == target_id) begin
										idx = i;
										break;
								 end
							end

							b_item = b_pool[idx];
							b_pool.delete(idx);

							BID   <= b_item.id;
             
							if (b_item.base_resp != AXI_RESP_OKAY) BRESP <= b_item.base_resp;
							else                                    BRESP <= b_item.range_resp;
							BVALID <= 1'b1;
					 end
					 else if (BVALID && BREADY) begin
							BVALID <= 1'b0;
							w_state <= W_IDLE;
					 end
				end
				default: w_state <= W_IDLE;
			endcase

			if (ARVALID && ARREADY) begin
				req_t tmp;
				tmp.id = ARID; tmp.addr = ARADDR; tmp.len = ARLEN; tmp.size = ARSIZE; tmp.burst = ARBURST;
				tmp.bytes = bytes_per_beat(ARSIZE);
				tmp.base_resp = burst_attribute_resp(ARADDR, ARLEN, ARSIZE, ARBURST); // [ADDED]
				tmp.range_resp= burst_range_resp(ARADDR, ARLEN, ARSIZE, ARBURST); // [ADDED]
				ar_pool.push_back(tmp);
			end

			case (r_state)
				R_IDLE: begin
					RVALID <= 1'b0; RLAST <= 1'b0;

					if (ar_pool.size() > 0) begin
						 int idx;
						 logic [`AXI_ID_WIDTH-1:0] target_id;

						 idx = $urandom_range(0, ar_pool.size()-1);
						 target_id = ar_pool[idx].id;

						 foreach(ar_pool[i]) begin
								if (ar_pool[i].id == target_id) begin
									 idx = i;
									 break;
								end
						 end

						 r_cur = ar_pool[idx];
						 ar_pool.delete(idx);

						 r_beats_total <= int'(r_cur.len) + 1;
						 r_beat_idx    <= 0;
						 r_lat_cnt     <= 0;
						 r_state       <= (RD_LATENCY == 0) ? R_SEND : R_WAIT;
					end
				end

				R_WAIT: begin
					if (r_lat_cnt + 1 >= RD_LATENCY) r_state <= R_SEND;
					else r_lat_cnt <= r_lat_cnt + 1;
				end

				R_SEND: begin
					bit beat_hs;
					int unsigned next_idx;
					logic [`AXI_ADDR_WIDTH-1:0] beat_addr;
					bit is_last_val;

					beat_hs = RVALID && RREADY;

					if (beat_hs && (r_beat_idx == r_beats_total - 1)) begin
						 RVALID  <= 1'b0;
						 RLAST   <= 1'b0;
						 r_state <= R_IDLE;
					end
					else if (!RVALID || beat_hs) begin
						 next_idx = (RVALID) ? (r_beat_idx + 1) : r_beat_idx;
						 beat_addr   = burst_address(r_cur.addr, r_cur.len, r_cur.size, r_cur.burst, next_idx);
						 is_last_val = (next_idx == r_beats_total - 1);

						 RID   <= r_cur.id;
						 if ((r_cur.base_resp != AXI_RESP_OKAY) || (r_cur.range_resp != AXI_RESP_OKAY))
							 RDATA <= '0; 
						 else
							 RDATA <= read_beat(beat_addr, r_cur.bytes);

						 if (r_cur.base_resp != AXI_RESP_OKAY) RRESP <= r_cur.base_resp;
						 else                                  RRESP <= r_cur.range_resp;

						 RLAST <= is_last_val;
						 RVALID<= 1'b1;

						 if (beat_hs) r_beat_idx <= r_beat_idx + 1;
					end
				end
				default: r_state <= R_IDLE;
			endcase
		end
	end

endmodule
