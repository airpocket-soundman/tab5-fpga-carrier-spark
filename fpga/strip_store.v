// 640x32 colour and depth store: forty BSRAM, each 512 x 32 bit with one write and one read port.
// One word is {depth, colour} of one pixel, the two are always written together. Four neighbouring pixels
// (one group) lie in four memories with a write enable each; block column x[9:7], row {y,x[6:2]}.
// No byte enables: with 32 bit words the enable of the upper half acts one clock late in the device,
// which neither the vendor's model nor the timing analysis shows (circuit 6550, ../half1-6551/STATUS.md).
// Nothing reads the group that is written in the same clock.
module strip_store(input wire clk,
    input wire clear,write,              // clear writes both halves of all blocks at clear_address
    input wire [8:0] clear_address,
    input wire [3:0] lanes,              // pixels x+3..x of the group that are written
    input wire [14:0] color_address,     // {y[4:0],x[9:0]}: every write; x[1:0] also selects color_q
    input wire [63:0] color_data,output wire [15:0] color_q,
    input wire [12:0] read_address,      // group {y,x[9:2]}, colour and depth
    input wire [63:0] depth_data,output wire [63:0] depth_q,
    input wire raw_enable,               // the reply reads: both planes take raw_address
    input wire [14:0] raw_address,       // {y[4:0],x[9:0]}
    output wire [63:0] raw_quad,         // colours of x+3 .. x
    output wire [31:0] raw_pair);        // depths of x+1, x (x even)
    // {block column, row in the block} of a group {y[4:0],x[9:2]}
    function [12:0] place;input [12:0] group;
        place={group[7:5],group[12:8],group[4:0]};
    endfunction
    wire [12:0] write_place=place(color_address[14:2]);
    wire [9:0] write_row=clear?{1'b0,clear_address}:write_place[9:0];
    wire [12:0] read_place=place(raw_enable?raw_address[14:2]:read_address);
    wire [63:0] color_group[0:4],depth_group[0:4];
    genvar i,j;
    generate for(i=0;i<5;i=i+1) begin: column
        for(j=0;j<4;j=j+1) begin: lane
            strip_ram ram(clk,clear,write && (clear || (lanes[j] && write_place[12:10]==i)),write_row,{depth_data[16*j+:16],color_data[16*j+:16]},
                read_place[9:0],{depth_group[i][16*j+:16],color_group[i][16*j+:16]});
        end
    end endgenerate
    reg [2:0] read_column;
    reg [1:0] color_lane;reg pair;
    always @(posedge clk) begin
        read_column<=read_place[12:10];color_lane<=color_address[1:0];pair<=raw_address[1];
    end
    assign raw_quad=color_group[read_column];
    assign depth_q=depth_group[read_column];
    assign color_q=raw_quad[16*color_lane+:16];
    assign raw_pair=pair?depth_q[63:32]:depth_q[31:0];
endmodule
// 1024 x 32 bit, one write and one read port, read data one clock later. both writes the two halves at once.
module strip_ram(input wire clk,both,write,input wire [9:0] write_row,input wire [31:0] data,
    input wire [9:0] read_row,output wire [31:0] q);
`ifdef SIMULATION_RAM
    reg [31:0] m[0:1023];reg [31:0] out;
    assign q=out;
    always @(posedge clk) begin
        if(write) begin m[write_row]<=data;if(both) m[write_row^10'd512]<=data;end
        // A read of the row being written is not defined in the device.
        out<=write && (both?write_row[8:0]==read_row[8:0]:write_row==read_row)?32'hx:m[read_row];
    end
`else
    wire [31:0] half_q[0:1];reg upper;
    always @(posedge clk) upper<=read_row[9];
    assign q=half_q[upper];
    genvar h;
    generate for(h=0;h<2;h=h+1) begin: half
        SDPB #(.BIT_WIDTH_0(32),.BIT_WIDTH_1(32),.READ_MODE(1'b0),.BLK_SEL_0(3'b000),.BLK_SEL_1(3'b000),.RESET_MODE("ASYNC")) memory(
            .DO(half_q[h]),.DI(data),.BLKSELA(3'b000),.BLKSELB(3'b000),
            .ADA({write_row[8:0],5'b01111}),.ADB({read_row[8:0],5'b0}),
            .CLKA(clk),.CLKB(clk),.CEA(write && (both || write_row[9]==h)),.CEB(1'b1),.OCE(1'b1),.RESETA(1'b0),.RESETB(1'b0));
    end endgenerate
`endif
endmodule
