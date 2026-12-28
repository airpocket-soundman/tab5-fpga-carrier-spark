// Reply pixels, SYS clock side. Reads the colour store four pixels per clock and
// writes reply bytes into a 128 byte LUT RAM FIFO that link_reply_raw empties.
//   rle=0: the pixels as they are (strip, or a 32x32 tile of colour or depth)
//   rle=1: tokens. table is 64 colours, all 0 at the start of a strip, index(c)=c[5:0]^c[10:5]^c[15:10]
//     00iiiiii n          run of n+1 pixels of table[i]
//     01nnnnnn lo hi      run of n+1 pixels of a new colour c; table[index(c)]=c
//     10iiiiii            one pixel of table[i]
//     110nnnnn (lo hi)..  n+1 (1..31) pixels as they are; each colour enters the table
//     11111111            nothing (sent by link_reply_raw between tokens while the FIFO is empty)
// The byte with bit 8 set is the last one. A token becomes visible to the reader only as
// a whole, and then one byte per SYS clock, which is faster than any reply clock.
module link_strip_feed(
    input wire clk,reset_n,
    input wire run,                      // level: a reply with FIFO payload is being prepared or sent
    input wire strip,rle,depth_plane,
    input wire [5:0] rows,               // strip rows, 1..32
    output wire ram_enable,
    output reg [14:0] ram_address,       // {y,x}, x a multiple of 4 (depth: 2)
    input wire [63:0] ram_quad,          // four colours, one clock after ram_enable
    input wire [31:0] ram_pair,          // two depths
    output reg primed,                   // enough bytes for an uncompressed reply to start
    // Reply clock side.
    input wire [6:0] read_address,output wire [8:0] read_data,
    input wire [7:0] read_gray,output reg [7:0] write_gray);
    // Scan: at most 14 quads are on their way or waiting.
    reg scanning;
    reg [3:0] credit;
    reg credit_ok;
    reg [1:0] flight_valid,flight_last;
    wire quad_taken;
    wire [9:0] last_x=strip?10'd636:depth_plane?10'd30:10'd28;
    wire row_end=ram_address[9:0]==last_x;
    wire [4:0] last_y=strip?rows[4:0]-1'b1:5'd31;
    wire scan_end=row_end && ram_address[14:10]==last_y;
    assign ram_enable=scanning && credit_ok;
    reg started;
    // Quad queue.
    reg [63:0] arrived;
    (* syn_ramstyle="distributed_ram" *) reg [64:0] queue[0:15];
    reg [3:0] queue_write,queue_read;
    wire queue_some=queue_write!=queue_read;
    wire [64:0] head=queue[queue_read];
    always @(posedge clk) begin
        arrived<=depth_plane?{32'b0,ram_pair}:ram_quad;
        if(flight_valid[1]) queue[queue_write]<={flight_last[1],arrived};
    end
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin
            started<=0;scanning<=0;credit<=0;credit_ok<=0;flight_valid<=0;flight_last<=0;ram_address<=0;queue_write<=0;queue_read<=0;
        end else if(!run) begin
            started<=0;scanning<=0;credit<=0;credit_ok<=0;flight_valid<=0;flight_last<=0;ram_address<=0;queue_write<=0;queue_read<=0;
        end else begin
            started<=1;
            if(!started) scanning<=1;
            credit<=credit+ram_enable-quad_taken;
            credit_ok<=credit<13;            // one more may start before credit shows it
            flight_valid<={flight_valid[0],ram_enable};
            flight_last<={flight_last[0],scan_end};
            if(ram_enable) begin
                if(scan_end) scanning<=0;
                if(row_end) ram_address<={ram_address[14:10]+1'b1,10'b0};
                else ram_address[9:0]<=ram_address[9:0]+(depth_plane?10'd2:10'd4);
            end
            if(flight_valid[1]) queue_write<=queue_write+1'b1;
            if(quad_taken) queue_read<=queue_read+1'b1;
        end
    end
    // Current quad. same[k]: pixel k has the colour of the pixel before it.
    reg quad_valid,quad_last;
    reg [15:0] p0,p1,p2,p3;
    reg [3:0] same;
    reg quad_done;                       // combinational: the quad is used up in this clock
    reg fresh;                           // no quad of this strip has been taken yet
    assign quad_taken=queue_some && (!quad_valid || quad_done);
    always @(posedge clk) if(quad_taken) begin
        {quad_last,p3,p2,p1,p0}<=head;
        same<={head[63:48]==head[47:32],head[47:32]==head[31:16],head[31:16]==head[15:0],head[15:0]==p3 && !fresh};
    end
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin quad_valid<=0;fresh<=1;end
        else if(!run) begin quad_valid<=0;fresh<=1;end
        else if(quad_taken) begin quad_valid<=1;fresh<=0;end
        else if(quad_done) quad_valid<=0;
    end
    // Runs: one run piece of the quad per clock.
    reg [1:0] at;
    reg [2:0] next;
    always @* casez({at,same[3:1]})
        5'b00_??0,5'b11_???: next=at==0?3'd1:3'd4;
        5'b00_?01: next=2;
        5'b00_011: next=3;
        5'b00_111: next=4;
        5'b01_?0?: next=2;
        5'b01_01?: next=3;
        5'b01_11?: next=4;
        5'b10_0??: next=3;
        default: next=4;
    endcase
    wire [2:0] piece=next-{1'b0,at};
    wire [15:0] colour_here=at[1]?(at[0]?p3:p2):(at[0]?p1:p0);
    reg run_valid,flush;
    reg [15:0] run_colour;reg [14:0] run_length;
    // Record 1 waits for the table, record 2 is written out.
    reg one_valid,one_last;reg [15:0] one_colour;reg [14:0] one_length;reg [5:0] one_index;
    reg two_valid,two_last,two_hit,two_single;reg [15:0] two_colour;reg [14:0] two_length;reg [5:0] two_index;
    reg two_done;                        // combinational
    reg table_ready;
    wire two_load=one_valid && table_ready && (!two_valid || two_done);
    wire one_free=!one_valid || two_load;
    wire begins=!same[at];
    wire step=rle && quad_valid && !flush && (!begins || !run_valid || one_free);
    wire give=(step && begins && run_valid) || (flush && one_free);
    // Uncompressed: one byte per clock.
    reg [2:0] raw_at;
    reg room;
    wire raw_step=!rle && quad_valid && room;
    wire raw_end=raw_at==(depth_plane?3'd3:3'd7);
    wire [63:0] quad_bits={p3,p2,p1,p0};
    always @* quad_done=rle?step && next==4:raw_step && raw_end;
    always @(posedge clk) begin
        if(step) begin
            if(begins) begin run_colour<=colour_here;run_length<={12'b0,piece};end
            else run_length<=run_length+piece;
        end
        if(give) begin
            one_colour<=run_colour;one_length<=run_length;one_last<=flush;
            one_index<=run_colour[5:0]^run_colour[10:5]^run_colour[15:10];
        end
    end
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin at<=0;run_valid<=0;flush<=0;one_valid<=0;raw_at<=0;end
        else if(!run) begin at<=0;run_valid<=0;flush<=0;one_valid<=0;raw_at<=0;end
        else begin
            if(step) begin
                at<=next[1:0];run_valid<=1;
                if(next==4 && quad_last) flush<=1;
            end
            if(flush && one_free) begin flush<=0;run_valid<=0;end
            if(give) one_valid<=1;else if(two_load) one_valid<=0;
            if(raw_step) raw_at<=raw_end?3'd0:raw_at+1'b1;
        end
    end
    // Colour table: cleared at the start of a strip. A new colour is entered with its first
    // byte in record 2, at least one clock before the next record is compared.
    (* syn_ramstyle="distributed_ram" *) reg [15:0] colours[0:63];
    reg [6:0] clear_count;
    reg enter;                           // combinational
    always @(posedge clk) if(!table_ready || enter) colours[table_ready?two_index:clear_count[5:0]]<=table_ready?two_colour:16'b0;
    wire [15:0] candidate=colours[one_index];
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin clear_count<=0;table_ready<=0;end
        else if(!run) begin clear_count<=0;table_ready<=0;end
        else if(!table_ready) begin clear_count<=clear_count+1'b1;table_ready<=&clear_count[5:0];end
    end
    // Token writer. fill is the next free byte; commit is the end of the last whole token.
    reg [7:0] fill,commit,published,header;
    reg ending;                          // the last record has been written
    reg open;reg [4:0] literals;         // an open block of literal pixels and its size
    reg [2:0] phase;
    wire literal=!two_hit && two_single;
    reg put;reg [6:0] put_address;reg [8:0] put_data;
    reg put_now,put_header,put_commit;reg [8:0] put_byte;
    reg [2:0] phase_next;
    reg reserve,cut256,cut64,pixel_end;
    wire more256=two_length>256,more64=two_length>64;
    always @* begin
        put_now=0;put_header=0;put_commit=0;put_byte=0;phase_next=phase;reserve=0;cut256=0;cut64=0;pixel_end=0;two_done=0;enter=0;
        if(!rle) begin
            put_now=raw_step;put_commit=raw_step;
            put_byte={quad_last && raw_end,quad_bits[8*raw_at+:8]};
        end else if(room && two_valid) case(phase)
            0: if(open && (!literal || literals==31)) begin put_now=1;put_header=1;end
               else if(literal) begin
                    if(!open) reserve=1;
                    else begin put_now=1;put_byte={1'b0,two_colour[7:0]};enter=1;phase_next=1;end
               end else if(two_hit && two_single) begin
                    put_now=1;put_commit=1;put_byte={two_last,2'b10,two_index};two_done=1;
               end else begin
                    put_now=1;put_byte=two_hit?{3'b000,two_index}:{3'b001,more64?6'd63:two_length[5:0]-6'd1};
                    enter=!two_hit;phase_next=two_hit?2:3;
               end
            1: begin put_now=1;put_byte={two_last,two_colour[15:8]};pixel_end=1;two_done=1;phase_next=0;end
            2: begin put_now=1;put_commit=1;put_byte={two_last && !more256,more256?8'd255:two_length[7:0]-8'd1};
                    phase_next=0;if(more256) cut256=1;else two_done=1;end
            3: begin put_now=1;put_byte={1'b0,two_colour[7:0]};phase_next=4;end
            default: begin put_now=1;put_commit=1;put_byte={two_last && !more64,two_colour[15:8]};
                    phase_next=0;if(more64) cut64=1;else two_done=1;end
        endcase else if(room && open && ending) begin put_now=1;put_header=1;end
    end
    always @(posedge clk) begin
        put_address<=put_header?header[6:0]:fill[6:0];
        put_data<=put_header?{4'b0110,literals-5'd1}:put_byte;
        if(two_load) begin
            two_colour<=one_colour;two_index<=one_index;two_last<=one_last;two_length<=one_length;
            two_single<=one_length==1;two_hit<=candidate==one_colour;
        end else if(cut256) begin two_length<=two_length-15'd256;two_single<=two_length==257;end
        else if(cut64) begin two_length<=two_length-15'd64;two_single<=two_length==65;two_hit<=1;end
        if(reserve) header<=fill;
    end
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin fill<=0;commit<=0;open<=0;literals<=0;phase<=0;put<=0;two_valid<=0;ending<=0;primed<=0;end
        else if(!run) begin fill<=0;commit<=0;open<=0;literals<=0;phase<=0;put<=0;two_valid<=0;ending<=0;primed<=0;end
        else begin
            put<=put_now;phase<=phase_next;
            if(reserve || (put_now && !put_header)) fill<=fill+1'b1;
            if(put_header) commit<=fill;else if(put_commit) commit<=fill+1'b1;
            if(reserve) begin open<=1;literals<=0;end else if(put_header) open<=0;
            if(pixel_end) literals<=literals+1'b1;
            if(two_load) two_valid<=1;else if(two_done) two_valid<=0;
            if(two_done && two_last) ending<=1;
            if(commit[7:5]!=0) primed<=1;
        end
    end
    // FIFO memory and pointers.
    (* syn_ramstyle="distributed_ram" *) reg [8:0] memory[0:127];
    always @(posedge clk) if(put) memory[put_address]<=put_data;
    assign read_data=memory[read_address];
    (* ASYNC_REG="TRUE" *) reg [7:0] gray_meta,gray_sync;
    reg [7:0] read_count;
    wire [7:0] read_binary;
    genvar g;
    generate for(g=0;g<8;g=g+1) begin: unpack assign read_binary[g]=^gray_sync[7:g];end endgenerate
    wire [7:0] used=fill-read_count;
    wire [7:0] published_next=published+(published!=commit);
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin gray_meta<=0;gray_sync<=0;read_count<=0;room<=0;published<=0;write_gray<=0;end
        else begin
            gray_meta<=read_gray;gray_sync<=gray_meta;read_count<=read_binary;
            room<=run && used<124;       // up to two bytes are added before this shows them
            published<=run?published_next:8'd0;
            write_gray<=run?published_next^(published_next>>1):8'd0;
        end
    end
endmodule
