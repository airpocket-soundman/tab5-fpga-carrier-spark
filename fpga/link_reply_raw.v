// Experimental tagged response serializer. Bus master samples OLD data at
// posedge bus_clk; this domain prepares the NEXT byte after that same edge.
// Metadata is immutable from SYS offer until the four-phase done acknowledgement.
module link_reply_raw #(parameter REGISTER_OUTPUT=0)(
    input wire bus_clk, reset_n, arm, dir, offer,
    input wire [51:0] metadata,
    input wire [7:0] row_byte,
    output reg [7:0] data_o,
    output wire [7:0] next_byte,         // what registered_byte takes at the next bus_clk
    output reg done,started,error,progress,
    output wire [5:0] row_index,
    // Strip and tile payload: a FIFO filled by link_strip_feed. Bit 8 marks the last byte.
    output wire [6:0] fifo_address,input wire [8:0] fifo_data,
    output reg [7:0] fifo_read_gray,input wire [7:0] fifo_write_gray
);
    wire active_reset_n=reset_n && arm;
    (* ASYNC_REG="TRUE" *) reg [51:0] metadata_meta,metadata_bus;
    reg [6:0] index;                     // header 0..15, row payload 16..79
    reg body,tail;                       // FIFO payload, then the CRC after any payload
    reg [1:0] tail_index;
    reg [3:0] beat;
    reg [31:0] crc32;
    reg [15:0] crc;
    // fifo_byte is loaded ahead from the FIFO.
    reg [8:0] fifo_byte;reg fifo_valid;
    reg [7:0] read_count;
    (* ASYNC_REG="TRUE" *) reg [7:0] write_meta,write_sync;
    wire [7:0] read_next=read_count+1'b1;
    wire fifo_some=write_sync!=fifo_read_gray;
    assign fifo_address=read_count[6:0];
    reg [7:0] selected_byte,registered_byte;
    reg retiring;
    // CRC observes the internal byte before the optional output pipeline.
    // REGISTER_OUTPUT adds one stage; index1 is skipped during the prefix,
    // and the final CRC byte receives its own retirement sampling edge.
    wire bulk=metadata_bus[48],tile=metadata_bus[49];
    // Strip: CRC-32 (zlib) over the 6 header bytes and every payload byte.
    wire strip=metadata_bus[50],tokens=metadata_bus[51];
    wire header=index>=8 && index<14;
    wire row=index[6:4]!=0 && !body && !tail;
    // Header and row bytes are chosen one clock ahead: ahead_byte belongs to index.
    wire [6:0] ahead=index+1'b1;
    reg [7:0] ahead_byte;
    assign row_index=ahead[6:4]==0?6'd0:ahead[5:0]-6'd16;
    function [15:0] crc_byte;
        input [15:0] c;input [7:0] b;
        reg [15:0] v;integer k;
        begin v=c^{b,8'h00};for(k=0;k<8;k=k+1)v=v[15]?(v<<1)^16'h1021:v<<1;crc_byte=v;end
    endfunction
    function [31:0] crc32_byte;
        input [31:0] c;input [7:0] b;
        reg [31:0] v;integer k;
        begin v=c^{24'b0,b};for(k=0;k<8;k=k+1)v=v[0]?(v>>1)^32'hedb88320:v>>1;crc32_byte=v;end
    endfunction
    always @* begin
        if(tail) selected_byte=strip?~crc32[8*tail_index+:8]:tail_index[0]?crc[15:8]:crc[7:0];
        else if(body) selected_byte=fifo_valid?fifo_byte[7:0]:8'hff;   // ff: a token that does nothing
        else if(index==14) selected_byte=crc[7:0];
        else if(index==15) selected_byte=crc[15:8];
        else selected_byte=ahead_byte;
    end
    // Pixels sent as they are cannot wait: the FIFO must never be empty.
    wire tag_error=body && !fifo_valid && !tokens;
    // Not held after done: the output enable is already off then.
    assign next_byte=offer && dir && (retiring || !tag_error) ? selected_byte : 8'hc3;
    always @* data_o=REGISTER_OUTPUT ? registered_byte : selected_byte;
    always @(posedge bus_clk or negedge active_reset_n) begin
        if(!active_reset_n) begin
            metadata_meta<=0;metadata_bus<=0;index<=0;body<=0;tail<=0;tail_index<=0;beat<=0;crc<=16'hffff;crc32<=32'hffffffff;
            done<=0;started<=0;error<=0;progress<=0;ahead_byte<=8'hc3;
            fifo_byte<=0;fifo_valid<=0;read_count<=0;fifo_read_gray<=0;write_meta<=0;write_sync<=0;registered_byte<=8'hc3;retiring<=0;
        end else begin
            metadata_meta<=metadata;metadata_bus<=metadata_meta;
            write_meta<=fifo_write_gray;write_sync<=write_meta;
            if(!offer) begin
                index<=0;body<=0;tail<=0;tail_index<=0;beat<=0;crc<=16'hffff;crc32<=32'hffffffff;done<=0;started<=0;error<=0;ahead_byte<=8'hc3;
                fifo_valid<=0;read_count<=0;fifo_read_gray<=0;write_meta<=0;write_sync<=0;registered_byte<=8'hc3;retiring<=0;
            end else if(!dir) begin
                registered_byte<=8'hc3;retiring<=0;
                // DIR may be LOW while READY is offered, before the first byte.
                // Once started, its falling edge cancels via the SYS handshake;
                // a clock arriving in that phase also latches a local abort.
                if(started && !done) begin done<=1;error<=1;end
            end else if(!done) begin
                if(REGISTER_OUTPUT) registered_byte<=selected_byte;
                if(REGISTER_OUTPUT && retiring) begin
                    // The master samples the registered CRC_HI on this edge.
                    // Do not process CRC/progress/prefetch a second time.
                    done<=1;retiring<=0;
                end else begin
                started<=1;
                beat<=beat+1'b1;
                if(ahead[6:4]!=0) ahead_byte<=row_byte;
                else if(ahead>=8 && ahead<14) ahead_byte<=metadata_bus[8*ahead[2:0]+:8];
                else ahead_byte<=8'hc3;
                if(beat==15) progress<=~progress;
                if(!fifo_valid || body) begin
                    fifo_valid<=fifo_some;
                    if(fifo_some) begin fifo_byte<=fifo_data;read_count<=read_next;fifo_read_gray<=read_next^(read_next>>1);end
                end
                if(tag_error) begin
                    error<=1;done<=1;retiring<=0;
                    if(REGISTER_OUTPUT) registered_byte<=8'hc3;
                end else begin
                    if(header || row || (body && !strip)) crc<=crc_byte(crc,selected_byte);
                    if(header || body) crc32<=crc32_byte(crc32,selected_byte);
                    if(tail ? tail_index==(strip?2'd3:2'd1) : !body && index==15 && !bulk) begin
                        if(REGISTER_OUTPUT) retiring<=1;
                        else done<=1;
                    end else if(tail) tail_index<=tail_index+1'b1;
                    else if(body) begin
                        if(fifo_valid && fifo_byte[8]) begin body<=0;tail<=1;end
                    end else if(index==15 && tile) body<=1;
                    else if(index==79) tail<=1;
                    else if(REGISTER_OUTPUT && index==0) index<=2;
                    else index<=index+1'b1;
                end
                end
            end
        end
    end
endmodule
