// Command list for one 640x32 strip. The list is stored and executed while it
// arrives: a record starts once it is complete. The CRC-32 is verified at the end, and without it there is no
// reply with pixels (status 1); the strip has then been drawn from a wrong list and must be sent again, clear first. Words are little endian 16 bit.
//   1ccc: clear     word0[4:0]=last visible row, word1=colour (depth 0)
//   2xxx: triangle  word0[9:0]=x0, word1[9:0]=x1, words 2..11 = ax ay bx by cx cy za zb zc colour
//             word1[15:14] = 0 opaque, 1 alpha, 2 add; word1[13:10] = weight-1 of the triangle's colour (1..16 of 16)
//             A blended triangle is tested against the depth and leaves it as it is (strip_pipe.v).
//   3n00: commands  word0[7:0]=first opcode, word0[11:8]=count, one value word per opcode
//   40tt: tile      word0[4:0]=column 0..19 used by the following tile commands
//   F0rr: end       word0[5:0]=rows returned (1..32); the reply carries the pixels
//   F1rr: end       the same, pixels as tokens (link_strip_feed.v)
// Coordinates are Q12.4 relative to the strip origin.
module strip_list(input wire clk,reset_n,abort,start,
    input wire [15:0] count,input wire [7:0] sequence_id,
    input wire byte_valid,input wire [7:0] byte_data,
    output wire receiving,busy,output reg done,output reg [7:0] status,
    output reg pixels,compressed,output reg [5:0] rows,output reg [15:0] cycles,
    // Tile engine commands (same handshake as the other command stores).
    output reg cmd_start,output reg [7:0] cmd_opcode,output reg [15:0] cmd_value,
    input wire cmd_done,input wire [7:0] cmd_status,
    output reg [4:0] tile_column,
    // Triangles.
    output reg triangle_mode,output wire triangle_start,input wire triangle_ready,triangle_idle,initialized,
    output reg [159:0] triangle,output reg [5:0] triangle_blend,output reg [9:0] triangle_x0,triangle_x1,output reg [4:0] triangle_y0,triangle_y1);
    localparam IDLE=0,FETCH=4,DECODE=5,CLEAR=6,LOAD=7,BOUNDS=8,ISSUE=9,SETTLE=10,VALUE=11,WAIT_CMD=12,HOLD=13,TILE=14;
    localparam LIMIT=3072;
    reg [3:0] state;
    reg [15:0] bank0[0:1023],bank1[0:1023],bank2[0:1023];
    reg [15:0] q0,q1,q2;
    reg [11:0] address,total;
    reg [1:0] bank;
    reg half,captured_valid;reg [7:0] captured,low;
    reg [31:0] crc,expected;reg [1:0] crc_index;
    reg [4:0] last_row;
    reg [3:0] field;
    reg [3:0] left;reg [7:0] opcode;
    reg [9:0] head;                      // field of a record head kept while waiting
    reg [21:0] clock_count;
    // The receiver runs beside the executing state machine.
    localparam LONGEST=16;               // words of the longest record: 3n00 with 15 values
    reg taking,taking_crc,checked,bad;   // words, the four CRC bytes, CRC compared, CRC wrong
    reg [11:0] arrived;                  // words in the store
    wire complete=!taking;
    // Compared one clock late: the word written last can be read then.
    reg enough;
    always @(posedge clk) enough<=complete || arrived>=address+LONGEST;
    reg settled;                         // enough belongs to this address
    assign receiving=taking || taking_crc;
    assign busy=state!=IDLE;
    wire [15:0] word=bank==0?q0:bank==1?q1:q2;
    wire store=taking && captured_valid && half;
    wire [15:0] store_word={captured,low};
    // word is the entry that address pointed at in the previous clock.
    always @(posedge clk) begin
        if(store && arrived[11:10]==0) bank0[arrived[9:0]]<=store_word;
        q0<=bank0[address[9:0]];
        if(store && arrived[11:10]==1) bank1[arrived[9:0]]<=store_word;
        q1<=bank1[address[9:0]];
        if(store && arrived[11:10]==2) bank2[arrived[9:0]]<=store_word;
        q2<=bank2[address[9:0]];
        bank<=address[11:10];
    end
    function [31:0] crc_byte;
        input [31:0] c;input [7:0] b;reg [31:0] v;integer k;
        begin v=c^{24'b0,b};for(k=0;k<8;k=k+1)v=v[0]?(v>>1)^32'hedb88320:v>>1;crc_byte=v;end
    endfunction
    function signed [15:0] least;input signed [15:0] a,b,c;
        begin least=(a<b)?((a<c)?a:c):((b<c)?b:c);end endfunction
    function signed [15:0] most;input signed [15:0] a,b,c;
        begin most=(a>b)?((a>c)?a:c):((b>c)?b:c);end endfunction
    // Triangle words are shifted in; ax ends at [15:0], colour at [159:144].
    wire signed [15:0] ya=triangle[31:16],yb=triangle[63:48],yc=triangle[95:80];
    wire signed [15:0] top=least(ya,yb,yc)>>>4,bottom=most(ya,yb,yc)>>>4;
    reg offer;
    assign triangle_start=offer && triangle_ready;
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin
            state<=IDLE;done<=0;status<=0;pixels<=0;compressed<=0;rows<=0;cycles<=0;cmd_start<=0;cmd_opcode<=0;cmd_value<=0;tile_column<=0;
            triangle_mode<=0;offer<=0;address<=0;total<=0;taking<=0;taking_crc<=0;checked<=0;bad<=0;arrived<=0;settled<=0;half<=0;captured_valid<=0;captured<=0;low<=0;crc<=0;expected<=0;crc_index<=0;
            last_row<=31;field<=0;left<=0;opcode<=0;head<=0;clock_count<=0;triangle_blend<=0;triangle_x0<=0;triangle_x1<=0;triangle_y0<=0;triangle_y1<=0;
        end else begin
            done<=0;cmd_start<=0;
            captured_valid<=byte_valid;if(byte_valid) captured<=byte_data;
            if(state!=IDLE && state!=FETCH || clock_count!=0) if(!(&clock_count)) clock_count<=clock_count+1'b1;
            if(triangle_start) offer<=0;
            if(abort) begin state<=IDLE;triangle_mode<=0;offer<=0;tile_column<=0;captured_valid<=0;half<=0;taking<=0;taking_crc<=0;end
            else begin
            settled<=state==FETCH;
            if(taking && captured_valid) begin
                crc<=crc_byte(crc,captured);half<=!half;
                if(!half) low<=captured;
                else begin
                    arrived<=arrived+1'b1;
                    if(arrived+1'b1==total) begin taking<=0;taking_crc<=1;end
                end
            end
            if(taking_crc && captured_valid) begin
                expected<={captured,expected[31:8]};crc_index<=crc_index+1'b1;
                if(crc_index==3) taking_crc<=0;
            end
            if(state!=IDLE && !receiving && !checked) begin checked<=1;bad<=expected!=~crc;end
            case(state)
                IDLE: begin
                    tile_column<=0;
                    if(start) begin
                        status<=0;pixels<=0;rows<=0;cycles<=0;address<=0;half<=0;crc_index<=0;last_row<=31;clock_count<=0;captured_valid<=0;
                        crc<=crc_byte(32'hffffffff,sequence_id);total<=count[11:0];
                        if(count==0 || count>LIMIT) begin status<=3;done<=1;end
                        else begin state<=FETCH;taking<=1;arrived<=0;checked<=0;bad<=0;settled<=0;end
                    end
                end
                // address points at the record head; in DECODE word is the head, address the next word.
                FETCH: if(address==total) state<=SETTLE;   // a list without END only changes the strip
                    else if(settled && enough) begin address<=address+1'b1;state<=DECODE;end
                DECODE: begin
                    field<=0;head<=word[9:0];
                    case(word[15:12])
                        4'h1: begin last_row<=word[4:0];state<=address==total?SETTLE:CLEAR;if(address==total) status<=6;end
                        4'h2: begin
                            if(total-address<11) begin status<=6;state<=SETTLE;end
                            else if(!initialized) begin status<=5;state<=SETTLE;end
                            else state<=HOLD;
                        end
                        4'h3: begin
                            opcode<=word[7:0];left<=word[11:8];
                            if(word[11:8]==0 || total-address<word[11:8] || word[7:0]>=8'h80) begin status<=6;state<=SETTLE;end
                            else state<=VALUE;
                        end
                        4'h4: begin
                            if(word[4:0]>19) begin status<=6;state<=SETTLE;end
                            else state<=TILE;
                        end
                        4'hf: begin
                            if(word[5:0]==0 || word[5:0]>32 || address!=total) begin status<=6;state<=SETTLE;end
                            else begin rows<=word[5:0];compressed<=word[8];pixels<=1;state<=SETTLE;end
                        end
                        default: begin status<=6;state<=SETTLE;end
                    endcase
                end
                CLEAR: if(!offer && triangle_idle) begin
                    triangle_mode<=0;cmd_opcode<=8'he1;cmd_value<=word;cmd_start<=1;left<=1;address<=address+1'b1;state<=WAIT_CMD;
                end
                TILE: if(!offer && triangle_idle) begin tile_column<=head[4:0];state<=FETCH;end
                HOLD: if(!offer) begin       // the previous triangle has been taken
                    triangle_x0<=head;address<=address+1'b1;state<=LOAD;
                end
                LOAD: begin
                    // field 0 is x1, fields 1..10 are the triangle words.
                    if(field==0) {triangle_blend,triangle_x1}<=word;else triangle<={word,triangle[159:16]};
                    field<=field+1'b1;
                    if(field==10) state<=BOUNDS;
                    else address<=address+1'b1;
                end
                BOUNDS: begin
                    triangle_y0<=top<0?5'd0:top[4:0];
                    triangle_y1<=bottom>$signed({11'b0,last_row})?last_row:bottom[4:0];
                    if(triangle_blend[5:4]==3) begin status<=6;state<=SETTLE;end
                    else if(triangle_x1>639 || triangle_x0>triangle_x1) begin status<=3;state<=SETTLE;end
                    else if(bottom<0 || top>$signed({11'b0,last_row})) state<=FETCH;
                    else begin triangle_mode<=1;offer<=1;state<=FETCH;end
                end
                VALUE: if(!offer && triangle_idle) begin
                    triangle_mode<=0;address<=address+1'b1;
                    cmd_opcode<=opcode;cmd_value<=word;cmd_start<=1;state<=WAIT_CMD;
                end
                WAIT_CMD: if(cmd_done) begin
                    opcode<=opcode+1'b1;left<=left-1'b1;
                    if(cmd_status!=0) begin status<=cmd_status;state<=SETTLE;end
                    else state<=left==1?FETCH:VALUE;
                end
                // Everything drawn (or an error): the engine must be quiet before the reply.
                // An error in the middle waits for the rest of the list, and a wrong CRC is the reason for any other.
                SETTLE: if(!offer && triangle_idle && checked) begin
                    triangle_mode<=0;if(bad) status<=1;if(status!=0 || bad) pixels<=0;
                    cycles<=clock_count[21:6];done<=1;state<=IDLE;
                end
                default: state<=IDLE;
            endcase
            end
        end
    end
endmodule
