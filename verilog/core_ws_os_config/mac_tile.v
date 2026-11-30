module mac_tile (clk, out_s, in_w, out_e, in_n, inst_w, inst_e, reset, mode);

parameter bw = 4;
parameter psum_bw = 16;

output [psum_bw-1:0] out_s;
input  [bw-1:0] in_w;
output [bw-1:0] out_e;
input  [1:0] inst_w;
output [1:0] inst_e;
input  [psum_bw-1:0] in_n;
input  clk;
input  reset;
input  mode; // 0 = Weight Stationary (WS), 1 = Output Stationary (OS)

reg  [1:0] inst_q;
reg  [bw-1:0] a_q;
reg  [bw-1:0] b_q;
reg  [psum_bw-1:0] c_q;
reg  load_ready_q;
wire [psum_bw-1:0] mac_out;

assign out_e  = a_q;
assign inst_e = inst_q;

// WS: output mac_out
// OS: pass zero-extended b_q south during execute (inst_q[1]==1),
//     and expose accumulated c_q on out_s once execution finishes for draining
assign out_s = (mode == 1'b0) ? mac_out :
               (inst_q[1]     ? {{(psum_bw-bw){1'b0}}, b_q} : c_q);

mac #(.bw(bw), .psum_bw(psum_bw)) mac_instance (
    .a(a_q),
    .b(b_q),
    .c(c_q),
    .out(mac_out)
);

always @(posedge clk) begin
    if (reset) begin
        inst_q       <= 2'b00;
        load_ready_q <= 1'b1;
        a_q          <= {bw{1'b0}};
        b_q          <= {bw{1'b0}};
        c_q          <= {psum_bw{1'b0}};
    end
    else begin
        inst_q[1] <= inst_w[1];

        if (inst_w[0] | inst_w[1])
            a_q <= in_w;

        if (mode == 1'b0) begin
            //  Weight Stationary (WS)
            c_q <= in_n;
            if (inst_w[0] & load_ready_q) begin
                b_q          <= in_w;
                load_ready_q <= 1'b0;
            end
            if (load_ready_q == 1'b0)
                inst_q[0] <= inst_w[0];
        end
        else begin
            // Output Stationary (OS)
            // Latch weights streaming North -> South during execute
            if (inst_w[1])
                b_q <= in_n[bw-1:0];

            // Accumulate mac_out into c_q on the cycle a_q & b_q are valid
            if (inst_q[1])
                c_q <= mac_out;

            // Pass inst_w[0] straight through (no WS load_ready_q gating)
            inst_q[0] <= inst_w[0];
        end
    end
end

endmodule