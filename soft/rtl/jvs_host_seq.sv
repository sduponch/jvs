// jvs_host_seq: drives jvs_host for a core without a CPU to run the JVS runtime (jvs_soft): one I/O board, two players'
// switches and, with ANALOG, the node's first analog channels (no identity, no feature check, no coin, no output,
// no profile).
//
// It writes jvs_host's registers as the runtime would:
//   reset F0 D9 (broadcast, no answer), RESET_MS, reset again, ADDR_MS, SETADDR F1 01 (broadcast), then
//   SWINP 20 02 02 (with ANALOG: and ANLINP 22 ANALOG) to node 1, resent by jvs_host every POLL_MS (CTRL.POLL),
// and takes the answers from jvs_host's answer tap (ans_*), not from its buffer:
//   00 len STATUS 01, REPORT 01, the system byte, P1 byte 1, P1 byte 2, P2 byte 1, P2 byte 2,
//   (with ANALOG: REPORT 01, then each channel MSB, LSB), sum.
// A SETADDR without a good answer starts again from the reset; WATCHDOG_MS without a good poll answer too (the switches
// are released). While `enable` is low the JVS is off (CTRL 0: the pins are released) and the switches read 0.
//
// p1 / p2: the switches in the Pocket key layout, as jvs_ctrl's playerN_input_switch:
//   [3:0] up down left right, [4] push 1 .. [7] push 4, [8] push 5 .. [13] push 10, [14] service, [15] start
`default_nettype none
module jvs_host_seq #(
    parameter int CLK_HZ      = 62_500_000,
    parameter int RESET_MS    = 1000,       // from enable to the first reset, and between the two resets
    parameter int ADDR_MS     = 3000,       // from the second reset to SETADDR (a Sega 838-13683B ignores it 100 ms after)
    parameter int POLL_MS     = 16,         // a poll's start to the next one (>= 10 ms between an answer and the next poll)
    parameter int WATCHDOG_MS = 500,        // no good poll answer for so long: the init again (all ms parameters < 4096)
    parameter int ANALOG      = 0           // analog channels read with the switches (0..8): an[16c +: 16], as the board sends them
) (
    input  wire         clk, rst,
    input  wire         enable,             // the JVS is selected (level in clk)
    // jvs_host's register port
    output reg          sel_wr = 1'b0,
    output wire         sel_rd,
    output reg   [3:0]  a = 4'd0,
    output reg   [31:0] wd = 32'd0,
    input  wire  [31:0] rd,
    // jvs_host's answer tap
    input  wire         ans_stb,
    input  wire  [6:0]  ans_k,
    input  wire  [7:0]  ans_d,
    input  wire         ans_good,
    input  wire         ms_tick,            // jvs_host's millisecond (one clock a ms)
    // the players
    output reg   [15:0] p1 = 16'd0,
    output reg   [15:0] p2 = 16'd0,
    output reg          online = 1'b0,      // the board answers the polls
    output reg   [(ANALOG > 0 ? 16 * ANALOG : 16)-1:0] an = '0   // channel c in [16c +: 16], 0 while offline (unused when ANALOG is 0)
);
assign sel_rd = 1'b0;
localparam int AW = ANALOG > 0 ? 16 * ANALOG : 16;

localparam [3:0] R_CTRL = 4'd1, R_XFER = 4'd3, R_PTR = 4'd4, R_DATA = 4'd5;
localparam [1:0] F_RESET = 2'd0, F_ADDR = 2'd1, F_POLL = 2'd2;

wire tick = ms_tick;

// ---------------------------------------------------------------- the frames (node, then the data; jvs_host adds the rest)
reg  [1:0]  frame;
reg  [2:0]  idx;
wire [2:0]  flen = frame == F_POLL ? (ANALOG > 0 ? 3'd6 : 3'd4) : 3'd3;
reg  [7:0]  fbyte;
always @* begin
    case ({frame, idx})
    {F_RESET, 3'd0}, {F_ADDR, 3'd0}: fbyte = 8'hFF;
    {F_RESET, 3'd1}:                 fbyte = 8'hF0;
    {F_RESET, 3'd2}:                 fbyte = 8'hD9;
    {F_ADDR, 3'd1}:                  fbyte = 8'hF1;
    {F_ADDR, 3'd2}:                  fbyte = 8'h01;
    {F_POLL, 3'd0}:                  fbyte = 8'h01;
    {F_POLL, 3'd1}:                  fbyte = 8'h20;
    {F_POLL, 3'd4}:                  fbyte = 8'h22;   // ANLINP
    {F_POLL, 3'd5}:                  fbyte = 8'(ANALOG);
    default:                         fbyte = 8'h02;   // {F_POLL, 2, 3}: 2 players, 2 bytes each
    endcase
end

// ---------------------------------------------------------------- the switches: JVS bytes to the Pocket key layout
function automatic [15:0] keys(input [7:0] b1, input [7:0] b2);
    keys = {b1[7], b1[6], b2[0], b2[1], b2[2], b2[3], b2[4], b2[5], b2[6], b2[7], b1[0], b1[1], b1[2], b1[3], b1[4], b1[5]};
endfunction

// ---------------------------------------------------------------- the sequence
typedef enum logic [3:0] { S_OFF, S_WAIT, S_PTR, S_DATA, S_CTRL, S_XFER, S_BUSY0, S_BUSY, S_NEXT, S_RUN, S_STOP } st_t;
st_t         st = S_OFF;
reg  [1:0]   step;                          // 0 the first reset, 1 the second, 2 SETADDR, 3 the polls
reg  [11:0]  wait_ms;                       // S_WAIT: ms to wait; S_RUN: ms left without a good answer (the watchdog)
reg          got;                           // SETADDR: a good answer came
reg          ok;                            // this answer's STATUS and first REPORT are 01
reg  [7:0]   b11, b12, b21, b22;
reg  [AW-1:0] an_s = '0;                   // the analog channels of the answer coming

task automatic write(input [3:0] ad, input [31:0] v); sel_wr <= 1'b1; a <= ad; wd <= v; endtask
task automatic go(input [1:0] s, input [11:0] ms);
    step <= s; wait_ms <= ms; st <= S_WAIT;
    frame <= s == 2'd3 ? F_POLL : s == 2'd2 ? F_ADDR : F_RESET;
endtask

always @(posedge clk) begin
    sel_wr <= 1'b0;
    if (ans_stb) case (ans_k)
        7'd2: ok <= ans_d == 8'h01;
        7'd3: ok <= ok && ans_d == 8'h01;
        7'd5: b11 <= ans_d;
        7'd6: b12 <= ans_d;
        7'd7: b21 <= ans_d;
        7'd8: b22 <= ans_d;
        7'd9: if (ANALOG > 0) ok <= ok && ans_d == 8'h01;               // ANLINP's REPORT
        default: ;
    endcase
    for (int c = 0; c < ANALOG; c++) if (ans_stb) begin             // channel c: MSB at byte 10 + 2c, LSB at 11 + 2c
        if (ans_k == 7'(10 + 2 * c)) an_s[16 * c + 8 +: 8] <= ans_d;
        if (ans_k == 7'(11 + 2 * c)) an_s[16 * c +: 8] <= ans_d;
    end
    if (ans_good && step == 2'd2) got <= 1'b1;

    if (rst) begin
        st <= S_OFF; p1 <= '0; p2 <= '0; online <= 1'b0; an <= '0;
    end else if (!enable && st != S_OFF && st != S_STOP) begin
        st <= S_STOP;
    end else case (st)
    S_OFF: if (enable) begin
        write(R_CTRL, 32'd1 | 32'(POLL_MS) << 8);                       // ON, POLL off
        go(2'd0, 12'(RESET_MS));
    end
    S_WAIT: if (wait_ms == '0) st <= S_PTR; else if (tick) wait_ms <= wait_ms - 1'b1;
    S_PTR: begin write(R_PTR, 32'd0); idx <= '0; st <= S_DATA; end
    S_DATA: begin
        write(R_DATA, {24'd0, fbyte}); idx <= idx + 1'b1;
        if ({1'b0, idx} == flen - 3'd1) st <= S_CTRL;
    end
    S_CTRL: begin write(R_CTRL, 32'd1 | {30'd0, step == 2'd3, 1'b0} | 32'(POLL_MS) << 8); st <= S_XFER; end
    S_XFER: begin write(R_XFER, {29'd0, flen}); got <= 1'b0; wait_ms <= 12'(WATCHDOG_MS); st <= step == 2'd3 ? S_RUN : S_BUSY0; end
    S_BUSY0: st <= S_BUSY;                                                // (XFER's BUSY shows the clock after the write)
    S_BUSY: begin a <= R_XFER; if (!rd[31]) st <= S_NEXT; end
    S_NEXT: case (step)
        2'd0: go(2'd1, 12'(RESET_MS));
        2'd1: go(2'd2, 12'(ADDR_MS));
        default: if (got) go(2'd3, 12'd0); else go(2'd0, 12'(RESET_MS));
    endcase
    S_RUN: begin
        if (ans_good) begin
            wait_ms <= 12'(WATCHDOG_MS);
            if (ok) begin p1 <= keys(b11, b12); p2 <= keys(b21, b22); online <= 1'b1; if (ANALOG > 0) an <= an_s; end
        end else if (tick) begin
            if (wait_ms == '0) begin
                p1 <= '0; p2 <= '0; online <= 1'b0; an <= '0;
                write(R_CTRL, 32'd1 | 32'(POLL_MS) << 8);                   // POLL off
                go(2'd0, 12'(RESET_MS));
            end else wait_ms <= wait_ms - 1'b1;
        end
    end
    S_STOP: begin write(R_CTRL, 32'd0); p1 <= '0; p2 <= '0; online <= 1'b0; an <= '0; st <= S_OFF; end
    default: st <= S_OFF;
    endcase
end
endmodule
`default_nettype wire
