// Bench of jvs_host_seq driving jvs_host on an RS485 bus with one board (jvs_dev.sv): the init (two resets, SETADDR), the polls,
// the switches in the Pocket key layout, a board that stops answering (the watchdog, then the init again), and enable off.
// Prints ALL PASS or SOME FAILED. ./run_tests.sh tb_seq
`timescale 1ns/1ps
`default_nettype none
module tb_seq;
localparam int CLK_HZ = 62_500_000;
parameter int ANA = 4;                          // analog channels read (0: switches only)
reg          clk = 0, rst = 1, enable = 0;
always #8 clk = ~clk;                           // 62.5 MHz

wire         sel_wr, sel_rd, en, tx, dir, rx, sense;
wire [3:0]   a;
wire [31:0]  wd, rd;
wire         ans_stb, ans_good;
wire [6:0]   ans_k;
wire [7:0]   ans_d;
wire [15:0]  p1, p2;
wire         online, ms_tick;
wire [(ANA > 0 ? 16 * ANA : 16)-1:0] an;
jvs_host #(.CLK_HZ(CLK_HZ), .ERRORS(0)) host (.clk, .rst, .sel_wr, .sel_rd, .a, .wd, .rd, .own(1'b1), .en, .tx, .dir, .rx, .sense,
    .div(11'd0), .ans_stb, .ans_k, .ans_d, .ans_good, .ms_tick);
jvs_host_seq #(.CLK_HZ(CLK_HZ), .RESET_MS(3), .ADDR_MS(5), .POLL_MS(16), .WATCHDOG_MS(100), .ANALOG(ANA)) seq (.clk, .rst, .enable,
    .sel_wr, .sel_rd, .a, .wd, .rd, .ans_stb, .ans_k, .ans_d, .ans_good, .ms_tick, .p1, .p2, .online, .an);

wire         de, dtx;
wire         bus = dir ? tx : de ? dtx : 1'b1;
assign rx = dir ? 1'b1 : bus;
reg  [7:0]   d_mode = 0;
reg  [63:0]  d_sw = 64'h0;
reg  [127:0] d_an = 128'h0;
wire [31:0]  d_frames, d_bad, d_ans;
wire [7:0]   d_addr, d_nout;
wire [7:0]   d_out [0:7];
jvs_dev dev (.clk, .rst, .bus, .de, .txd(dtx), .sense, .div(16'(CLK_HZ / 115200)), .delay_us(16'd40), .mode(d_mode), .sw(d_sw),
             .an(d_an), .n_frames(d_frames), .n_bad(d_bad), .n_ans(d_ans), .addr(d_addr), .last_out(d_out), .n_out(d_nout));

integer      fails = 0, checks = 0;
task automatic check(input bit c, input string what);
    checks = checks + 1;
    if (!c) begin fails = fails + 1; $display("FAIL: %s", what); end
endtask
task automatic ms(input integer n); repeat (n) #(1ms); endtask

// switches: system byte, P1 byte 1, P1 byte 2, P2 byte 1, P2 byte 2 (d_sw byte 0 first)
function automatic [63:0] sw(input [7:0] s, input [7:0] a1, input [7:0] a2, input [7:0] b1, input [7:0] b2);
    sw = {24'd0, b2, b1, a2, a1, s};
endfunction

integer dir_seen = 0;
always @(posedge clk) if (dir && !enable) dir_seen = dir_seen + 1;

initial begin
    repeat (10) @(posedge clk); rst = 0;
    ms(20);
    check(dir_seen == 0 && !en && d_frames == 0, "enable off: the bus is left alone");
    check(p1 == 0 && p2 == 0 && !online, "enable off: no switch");

    // P1: start + up (byte 1 80 | 20), push 3 (byte 2 80); P2: push 1 (byte 1 02), push 10 (byte 2 01)
    d_sw = sw(8'h00, 8'hA0, 8'h80, 8'h02, 8'h01);
    enable = 1;
    ms(60);
    check(d_addr == 8'd1, $sformatf("the board is addressed (addr %0d)", d_addr));
    check(online, "the board answers the polls");
    check(p1 == 16'h8041, $sformatf("P1 start, up, push 3: %04h", p1));
    check(p2 == 16'h2010, $sformatf("P2 push 1, push 10: %04h", p2));
    if (ANA > 0) begin
        d_an = {64'h0, 16'hFFC0, 16'h0040, 16'hA55A, 16'h8000};   // channels 3..0
        ms(40);
        check(an[15:0] == 16'h8000 && an[31:16] == 16'hA55A, $sformatf("analog channels 0, 1: %04h %04h", an[15:0], an[31:16]));
        if (ANA >= 4) check(an[47:32] == 16'h0040 && an[63:48] == 16'hFFC0, $sformatf("analog channels 2, 3: %04h %04h", an[47:32], an[63:48]));
        check(p1 == 16'h8041, $sformatf("P1 unchanged with the analog read: %04h", p1));
    end

    // P1: service, down, left, right, push 1, push 2 (byte 1 5F); push 4..9 (byte 2 7E)
    d_sw = sw(8'h00, 8'h5F, 8'h7E, 8'h00, 8'h00);
    ms(40);
    check(p1 == 16'h5FBE, $sformatf("P1 service, down, left, right, push 1, 2, 4..9: %04h", p1));
    check(p2 == 16'h0000, $sformatf("P2 released: %04h", p2));
    begin : polls
        integer f0;
        f0 = d_frames; ms(100);
        check(d_frames - f0 >= 5 && d_frames - f0 <= 7, $sformatf("a poll every 16 ms: %0d in 100 ms", d_frames - f0));
    end

    // the board stops answering: the watchdog releases the switches, then the init starts again once it is back
    d_mode = 8'h01;
    ms(130);
    check(!online && p1 == 0 && p2 == 0, "no answer: the switches are released");
    if (ANA > 0) check(an == '0, "no answer: the analog channels read 0");
    d_mode = 8'h00;
    ms(60);
    check(online && p1 == 16'h5FBE, $sformatf("the board back: the init again, P1 %04h", p1));

    // a broken answer (wrong sum) is not taken: the switches stay as they were
    d_sw = sw(8'h00, 8'h80, 8'h00, 8'h00, 8'h00);
    d_mode = 8'h02;
    ms(50);
    check(p1 == 16'h5FBE, $sformatf("wrong sums: P1 unchanged %04h", p1));
    d_mode = 8'h00;
    ms(40);
    check(p1 == 16'h8000, $sformatf("good sums again: P1 start %04h", p1));

    // enable off: the pins are released and the switches read 0
    enable = 0;
    ms(30);
    check(!en && !online && p1 == 0 && p2 == 0, "enable off again: released");

    $display("%0d checks, %0d failed", checks, fails);
    if (fails == 0) $display("ALL PASS"); else $display("SOME FAILED");
    $finish;
end
initial begin #(900ms); $display("FAIL: the bench timed out"); $display("SOME FAILED"); $finish; end
endmodule
`default_nettype wire
