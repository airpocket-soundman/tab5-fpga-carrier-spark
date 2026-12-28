// Isolated copy of9c314f3 link_bringup; only reply-domain clock/OE fault gate differs.
// Portable link-test core only. No package pins or DDR3 controller assumed.
// DIR=0: host writes on rising bus_clk. DIR=1: host samples then pulses.
module link_bringup_filtered #(
    parameter TIMEOUT_CYCLES = 2700000,
    parameter GFX_ENABLE = 0,
    parameter ALL_SCENES_ENABLE = 0,
    parameter FRAME_TIMING_ENABLE = 0,
    parameter REPLY_RAW_BYPASS = 0,
    parameter FAST_FILTER_SYNC = 0,
    parameter REPLY_REGISTER_OUTPUT = 0,
    parameter REQUEST_DATA_PIPELINE = 0,
    parameter REQUEST_DATA_FF = 0,
    parameter REQUEST_CAPTURE_FIFO = 0,
    parameter REQUEST_FIFO_PIPELINED_READ = 0,
    parameter REPLY_ACTIVE_PIPELINE = 0,
    parameter CORE_CLOCK_MHZ = 27,
    parameter CLOCK_QUERY_ENABLE = 0,
    parameter FAST_REPLY_ENABLE = 0,
    parameter REPLY_PAD_REGISTER = 1     // data_o comes from filter_clk registers beside the pads
)(input wire sys_clk, input wire reset_n, input wire arm,
  input wire bus_clk, input wire dir, input wire [7:0] data_i,
  output wire [7:0] data_o, output wire data_oe, output wire ready, input wire filter_clk,filter_reset_async_n);
    localparam PAD_REGISTER=REPLY_PAD_REGISTER && FAST_REPLY_ENABLE && REPLY_REGISTER_OUTPUT && !REPLY_RAW_BYPASS;
    wire clean_reply_rise;
    wire [7:0] raw_next;
    (* keep *) wire clean_reply_clk;
    wire clock_filter_fault,filtered_clock_fault;
    // Independent candidate: retain the request pipeline and lifecycle, but
    // clock BOTH serializer and tile RAM port B directly from the bus pin.
    // No asynchronous runtime mux: the choice is a synthesis-time parameter.
    assign clock_filter_fault=REPLY_RAW_BYPASS ? 1'b0 : filtered_clock_fault;
    reg [2:0] clk_sync;
    reg [1:0] dir_sync;
    wire rise = clk_sync[1] & ~clk_sync[2];
    // Opt-in bundled request-data alignment. The byte and CLK first-stage
    // samples are taken at the same SYS edge; the delayed rise consumes that
    // same byte through the second data stage. This is a timing candidate,
    // not a guarantee of analog setup/hold or a replacement for packet CRC.
    wire [7:0] request_data;
    wire capture_overflow,capture_valid,capture_ready;
    wire request_event=REQUEST_CAPTURE_FIFO ? capture_valid && capture_ready : rise;
    generate if(REQUEST_CAPTURE_FIFO) begin: request_fifo
        request_capture_fifo #(.PHYSICAL_FF(1),.PIPELINED_READ(REQUEST_FIFO_PIPELINED_READ)) capture(filter_clk,sys_clk,reset_n,arm,dir,bus_clk,data_i,capture_ready,capture_valid,request_data,capture_overflow);
    end else if(REQUEST_DATA_PIPELINE) begin: request_pipe
        if(REQUEST_DATA_FF) begin: physical_ff
            wire [7:0] meta,sampled;
            genvar bit_index;
            for(bit_index=0;bit_index<8;bit_index=bit_index+1) begin: lane
                DFFC meta_ff(.Q(meta[bit_index]),.D(data_i[bit_index]),.CLK(sys_clk),.CLEAR(!reset_n));
                DFFC sampled_ff(.Q(sampled[bit_index]),.D(meta[bit_index]),.CLK(sys_clk),.CLEAR(!reset_n));
            end
            assign request_data=sampled;
        end else begin: inferred
        reg [7:0] request_meta,request_sampled;
        always @(posedge sys_clk or negedge reset_n) begin
            if(!reset_n) begin request_meta<=0;request_sampled<=0;end
            else begin request_meta<=data_i;request_sampled<=request_meta;end
        end
        assign request_data=request_sampled;
        end
    end else begin: request_direct
        assign request_data=data_i;
    end
    if(!REQUEST_CAPTURE_FIFO) begin: no_request_fifo
        assign capture_valid=0;assign capture_overflow=0;
    end endgenerate
    reg [7:0] req[0:6];
    reg [7:0] reply[0:5];
    reg [2:0] rx_index;
    reg [11:0] tx_index;
    reg valid;
    reg bulk_mode,prefixed,tile_mode,strip_mode;
    wire [7:0] logical_opcode={1'b0,req[1][6:0]};
    wire in_prefix=prefixed && tx_index<8;
    wire [11:0] logical_tx_index=tx_index-(prefixed?12'd8:12'd0);
    wire [11:0] payload_end=tile_mode ? 12'd2056 : 12'd72;
    reg [15:0] stream_crc;
    reg [15:0] rx_crc;
    reg [31:0] idle_count;
    reg [15:0] reply_crc;
    reg gfx_start, gfx_pending;
    reg batch_start,batch_pending,batch_is_2d,batch_is_upload,batch_is_list;
    reg [15:0] batch_header_crc;
    wire batch_receiving,batch_busy,batch_done,batch_cmd_start;
    wire [7:0] batch_status,batch_cmd_opcode,batch_cmd_a,batch_cmd_b;
    assign capture_ready=!capture_overflow && !dir && !dir_sync[1] && !valid && !gfx_pending &&
                         (!batch_pending || batch_receiving) && !batch_start;
    wire batch_abort=capture_overflow || !arm || idle_count>=TIMEOUT_CYCLES-1 || (batch_receiving && dir_sync[1]);
    wire batch_byte_valid=request_event && !dir && !dir_sync[1] && batch_receiving;
    wire [7:0] renderer_opcode=batch_pending?batch_cmd_opcode:logical_opcode;
    wire [7:0] renderer_a=batch_pending?batch_cmd_a:req[4];
    wire [7:0] renderer_b=batch_pending?batch_cmd_b:req[5];
    wire gfx_done;
    wire [7:0] gfx_status;
    wire [15:0] gfx_result;
    wire [7:0] row_byte;
    wire [7:0] raw_data;
    wire raw_done,raw_started,raw_error,raw_progress,raw_ram_enable;
    wire [5:0] raw_row_index;
    wire [14:0] raw_ram_address;
    wire [63:0] raw_ram_quad;wire [31:0] raw_ram_pair;
    wire [6:0] fifo_address;wire [8:0] fifo_data;wire [7:0] fifo_read_gray,fifo_write_gray;
    wire feed_primed;
    reg fast_inflight,fast_offer;
    wire serializer_offer;
    wire strip_progress;                 // a triangle entered the engine
    (* ASYNC_REG="TRUE" *) reg [1:0]filter_reset_release=0;
    always @(posedge filter_clk or negedge filter_reset_async_n)
        if(!filter_reset_async_n)filter_reset_release<=0;
        else filter_reset_release<={filter_reset_release[0],1'b1};
    wire filter_running=filter_reset_async_n && filter_reset_release[1];
    reply_clock_filter #(.ACTIVE_PIPELINE(REPLY_ACTIVE_PIPELINE),.FAST_FILTER_SYNC(FAST_FILTER_SYNC)) clock_conditioner(filter_clk,filter_running,bus_clk,fast_offer && dir,clean_reply_clk,clean_reply_rise,filtered_clock_fault);
    reg [1:0] fast_prepare;
    reg [51:0] fast_metadata;            // tokens, strip, tile, bulk, 6 header bytes
    wire list_pixels,list_compressed;wire [5:0] list_rows;wire [15:0] list_cycles;
    (* ASYNC_REG="TRUE" *) reg [1:0] raw_done_sync,raw_started_sync,raw_progress_sync;
    reg raw_progress_last;
    wire use_raw=FAST_REPLY_ENABLE && prefixed;
    wire raw_valid=fast_offer && !raw_done && (!raw_started || dir);
    generate if(FAST_REPLY_ENABLE) begin: fast_serializer
        // The reply clock may rise together with a SYS edge, so the serializer sees the
        // offer half a SYS cycle later (hold margin). READY is raised by fast_offer and the
        // first reply clock follows it much later; fast_offer keeps the immediate OE kill.
        reg late_offer;
        always @(negedge sys_clk or negedge reset_n) if(!reset_n)late_offer<=0;else late_offer<=fast_offer;
        assign serializer_offer=late_offer;
        link_reply_raw #(.REGISTER_OUTPUT(REPLY_REGISTER_OUTPUT)) serializer(REPLY_RAW_BYPASS ? bus_clk : clean_reply_clk,reset_n,arm,dir,serializer_offer,fast_metadata,
            row_byte,raw_data,raw_next,raw_done,raw_started,raw_error,raw_progress,
            raw_row_index,fifo_address,fifo_data,fifo_read_gray,fifo_write_gray);
        // The pixels of a strip or tile reply. tile_mode and the list results are constant while fast_inflight.
        link_strip_feed feed(.clk(sys_clk),.reset_n(reset_n),.run(fast_inflight && tile_mode),.strip(strip_mode),.rle(strip_mode && list_compressed),
            .depth_plane(!strip_mode && reply[5][0]),.rows(list_rows),.ram_enable(raw_ram_enable),.ram_address(raw_ram_address),.ram_quad(raw_ram_quad),.ram_pair(raw_ram_pair),
            .primed(feed_primed),.read_address(fifo_address),.read_data(fifo_data),.read_gray(fifo_read_gray),.write_gray(fifo_write_gray));
    end else begin: no_fast_serializer
        assign serializer_offer=0;assign raw_data=0;assign raw_next=0;assign raw_done=0;assign raw_started=0;assign raw_error=0;assign raw_progress=0;
        assign raw_row_index=0;assign raw_ram_address=0;assign raw_ram_enable=0;assign feed_primed=0;
        assign fifo_address=0;assign fifo_data=0;assign fifo_read_gray=0;assign fifo_write_gray=0;
    end endgenerate
    // Clamp preamble/CRC to valid endpoints so the tile prefetcher sees
    // only real payload word advances, never unsigned header underflow.
    wire [10:0] legacy_row_index = in_prefix || logical_tx_index<8 ? 11'd0 :
                            logical_tx_index>=payload_end ? (tile_mode?11'd2047:11'd63) :
                            logical_tx_index-12'd8;
    wire [10:0] row_index=use_raw ? (tile_mode?11'd0:{5'b0,raw_row_index}):legacy_row_index;
    generate if(GFX_ENABLE==2) begin: triangle
        wire renderer_abort = capture_overflow || ((gfx_pending || batch_pending) && idle_count >= TIMEOUT_CYCLES-1);
        wire tri_receiving,tri_busy,tri_done,tri_cmd_start;
        wire [7:0] tri_status,tri_opcode,tri_a,tri_b;
        wire d2_receiving,d2_busy,d2_done,d2_cmd_start;
        wire up_receiving,up_busy,up_done,up_cmd_start;
        wire [7:0] up_status,up_opcode,up_a,up_b;
        wire [7:0] d2_status,d2_opcode,d2_a,d2_b;
        wire list_receiving,list_busy,list_done,list_cmd_start,strip_mode_on,strip_start,strip_ready,strip_idle,strip_initialized;
        wire [7:0] list_status,list_opcode;wire [15:0] list_value;
        wire [4:0] list_column,strip_y0,strip_y1;wire [159:0] strip_triangle;wire [5:0] strip_blend;wire [9:0] strip_x0,strip_x1;
        strip_list command_list(.clk(sys_clk),.reset_n(reset_n),.abort(batch_abort),.start(batch_start && batch_is_list),
            .count({req[5],req[4]}),.sequence_id(req[2]),.byte_valid(batch_byte_valid && batch_is_list),.byte_data(request_data),
            .receiving(list_receiving),.busy(list_busy),.done(list_done),.status(list_status),
            .pixels(list_pixels),.compressed(list_compressed),.rows(list_rows),.cycles(list_cycles),
            .cmd_start(list_cmd_start),.cmd_opcode(list_opcode),.cmd_value(list_value),.cmd_done(gfx_done),.cmd_status(gfx_status),
            .tile_column(list_column),.triangle_mode(strip_mode_on),.triangle_start(strip_start),.triangle_ready(strip_ready),.triangle_idle(strip_idle),
            .initialized(strip_initialized),.triangle(strip_triangle),.triangle_blend(strip_blend),.triangle_x0(strip_x0),.triangle_x1(strip_x1),.triangle_y0(strip_y0),.triangle_y1(strip_y1));
        triangle_batch staging(sys_clk,reset_n,batch_abort,batch_start && !batch_is_2d && !batch_is_upload && !batch_is_list,{1'b0,req[4][5:0]}+(req[4]==64?7'd64:7'd0),
            batch_header_crc,batch_byte_valid,request_data,tri_receiving,tri_busy,tri_done,tri_status,
            tri_cmd_start,tri_opcode,tri_a,tri_b,gfx_done,gfx_status);
        if(ALL_SCENES_ENABLE) begin: scenes_batch
            triangle_batch #(.BASE_OP(8'h61),.DRAW_OP(8'h6b),.REGISTER_INPUT(1)) staging2d(sys_clk,reset_n,batch_abort,batch_start && batch_is_2d,{1'b0,req[4][5:0]}+(req[4]==64?7'd64:7'd0),
                batch_header_crc,batch_byte_valid,request_data,d2_receiving,d2_busy,d2_done,d2_status,
                d2_cmd_start,d2_opcode,d2_a,d2_b,gfx_done,gfx_status);
            triangle_batch #(.BASE_OP(8'h6c),.DRAW_OP(8'h5e),.UPLOAD_MODE(1),.REGISTER_INPUT(1)) upload_staging(sys_clk,reset_n,batch_abort,batch_start && batch_is_upload,{1'b0,req[4][5:0]}+(req[4]==64?7'd64:7'd0),
                batch_header_crc,batch_byte_valid,request_data,up_receiving,up_busy,up_done,up_status,
                up_cmd_start,up_opcode,up_a,up_b,gfx_done,gfx_status);
        end else begin: no_scenes_batch
            assign d2_receiving=0;assign d2_busy=0;assign d2_done=0;assign d2_status=0;
            assign d2_cmd_start=0;assign d2_opcode=0;assign d2_a=0;assign d2_b=0;
            assign up_receiving=0;assign up_busy=0;assign up_done=0;assign up_status=0;
            assign up_cmd_start=0;assign up_opcode=0;assign up_a=0;assign up_b=0;
        end
        assign strip_progress=strip_start;
        assign batch_receiving=batch_is_list?list_receiving:batch_is_upload?up_receiving:(batch_is_2d?d2_receiving:tri_receiving);
        assign batch_busy=batch_is_list?list_busy:batch_is_upload?up_busy:(batch_is_2d?d2_busy:tri_busy);
        assign batch_done=batch_is_list?list_done:batch_is_upload?up_done:(batch_is_2d?d2_done:tri_done);
        assign batch_status=batch_is_list?list_status:batch_is_upload?up_status:(batch_is_2d?d2_status:tri_status);
        assign batch_cmd_start=batch_is_list?list_cmd_start:batch_is_upload?up_cmd_start:(batch_is_2d?d2_cmd_start:tri_cmd_start);
        assign batch_cmd_opcode=batch_is_list?list_opcode:batch_is_upload?up_opcode:(batch_is_2d?d2_opcode:tri_opcode);
        assign batch_cmd_a=batch_is_list?list_value[7:0]:batch_is_upload?up_a:(batch_is_2d?d2_a:tri_a);
        assign batch_cmd_b=batch_is_list?list_value[15:8]:batch_is_upload?up_b:(batch_is_2d?d2_b:tri_b);
        triangle_tile #(.ALL_SCENES_ENABLE(ALL_SCENES_ENABLE),.FRAME_TIMING_ENABLE(FRAME_TIMING_ENABLE),.CORE_CLOCK_MHZ(CORE_CLOCK_MHZ),.CLOCK_QUERY_ENABLE(CLOCK_QUERY_ENABLE),.RAW_READ_ENABLE(FAST_REPLY_ENABLE)) renderer(sys_clk, reset_n && arm, renderer_abort, gfx_start || batch_cmd_start,
                              renderer_opcode, renderer_a, renderer_b, gfx_done, gfx_status, gfx_result,
                              row_index, row_byte,sys_clk,raw_ram_enable,raw_ram_address,raw_ram_quad,raw_ram_pair,
                              list_column,1'b0,strip_mode_on,strip_start,strip_ready,strip_idle,strip_initialized,strip_triangle,strip_blend,strip_x0,strip_x1,strip_y0,strip_y1);
    end else if(GFX_ENABLE) begin: gfx
        assign batch_receiving=0;assign batch_busy=0;assign batch_done=0;assign batch_status=0;
        assign batch_cmd_start=0;assign batch_cmd_opcode=0;assign batch_cmd_a=0;assign batch_cmd_b=0;
        // A timed-out operation must not keep mutating RAM or consume a later start.
        wire renderer_reset_n = reset_n && arm;
        wire renderer_abort = capture_overflow || ((gfx_pending || batch_pending) && idle_count >= TIMEOUT_CYCLES-1);
        gfx_bench renderer(sys_clk, renderer_reset_n, renderer_abort, gfx_start,
                           logical_opcode, req[4], req[5], gfx_done, gfx_status, gfx_result);
        assign strip_progress=0;assign list_pixels=0;assign list_compressed=0;assign list_rows=0;assign list_cycles=0;
        assign row_byte=8'h00;assign raw_ram_quad=0;assign raw_ram_pair=0;
    end else begin: no_gfx
        assign batch_receiving=0;assign batch_busy=0;assign batch_done=0;assign batch_status=0;
        assign batch_cmd_start=0;assign batch_cmd_opcode=0;assign batch_cmd_a=0;assign batch_cmd_b=0;
        assign gfx_done=1'b0;
        assign gfx_status=8'h02;
        assign gfx_result=16'h0000;
        assign strip_progress=0;assign list_pixels=0;assign list_compressed=0;assign list_rows=0;assign list_cycles=0;
        assign row_byte=8'h00;assign raw_ram_quad=0;assign raw_ram_pair=0;
    end endgenerate
    integer j;
    function [15:0] crc_byte;
        input [15:0] c;
        input [7:0] b;
        reg [15:0] v;
        integer k;
        begin
            v=c ^ {b,8'h00};
            for(k=0;k<8;k=k+1) v=v[15] ? (v<<1)^16'h1021 : v<<1;
            crc_byte=v;
        end
    endfunction
    // raw DIR/reset/arm immediately remove output; synchronized DIR enables it.
    assign data_oe=!capture_overflow && !clock_filter_fault && reset_n && arm && dir && dir_sync[1] && valid && (!use_raw || raw_valid);
    assign ready=!capture_overflow && !clock_filter_fault && reset_n && arm && valid && (!use_raw || raw_valid);
    reg [7:0] legacy_o;
    wire [7:0] legacy_sent;
    generate if(PAD_REGISTER) begin: pad_out
        // The pad registers run on filter_clk and take the next reply byte at the very edge
        // that raises clean_reply_clk, so clock-to-pad has no clean_reply_clk route and no LUT.
        // raw_next has at least five filter clocks (the filter's minimum spacing) to settle.
        // Outside an offered prefixed reply the registers are open and follow open_byte.
        // The offer switches the source at least 13 ns before the registers close; both
        // sources are 8'hc3 (the preamble) then, long before the first reply clock.
        reg [7:0] open_byte;
        reg open_request;
        always @(posedge sys_clk) open_byte<=use_raw ? 8'hc3 : legacy_o;
        always @(posedge sys_clk or negedge reset_n)
            if(!reset_n) open_request<=1; else open_request<=!(use_raw && fast_offer);
        (* ASYNC_REG="TRUE" *) reg [1:0] pad_open;
        always @(posedge filter_clk or negedge reset_n)
            if(!reset_n) pad_open<=2'b11; else pad_open<={pad_open[0],open_request};
        wire pad_load=pad_open[1] || clean_reply_rise;
        (* syn_preserve=1 *) reg [7:0] pad_byte;
        always @(posedge filter_clk) if(pad_load) pad_byte<=serializer_offer ? raw_next : open_byte;
        assign data_o=pad_byte;
        // Reply clocks are at least two SYS clocks apart, so open_byte already follows tx_index.
        assign legacy_sent=open_byte;
    end else begin: direct_out
        assign data_o=use_raw ? raw_data : legacy_o;
        assign legacy_sent=legacy_o;
    end endgenerate
    always @* begin
        reply_crc=16'hffff;
        for(j=0;j<6;j=j+1) reply_crc=crc_byte(reply_crc,reply[j]);
        if(in_prefix) legacy_o=8'hc3;
        else if(logical_tx_index<6) legacy_o=reply[logical_tx_index];
        else if(logical_tx_index==6) legacy_o=reply_crc[7:0];
        else if(logical_tx_index==7) legacy_o=reply_crc[15:8];
        else if(bulk_mode && logical_tx_index<payload_end) legacy_o=row_byte;
        else if(bulk_mode && logical_tx_index==payload_end) legacy_o=stream_crc[7:0];
        else if(bulk_mode && logical_tx_index==payload_end+1'b1) legacy_o=stream_crc[15:8];
        else legacy_o=8'h00;
    end
    always @(posedge sys_clk or negedge reset_n) begin
        if(!reset_n) begin
            clk_sync<=0; dir_sync<=0; rx_index<=0; tx_index<=0;
            fast_inflight<=0;fast_offer<=0;fast_prepare<=0;fast_metadata<=0;
            raw_done_sync<=0;raw_started_sync<=0;raw_progress_sync<=0;raw_progress_last<=0;
            valid<=0; rx_crc<=16'hffff; idle_count<=0;
            gfx_start<=0; gfx_pending<=0;batch_start<=0;batch_pending<=0;batch_is_2d<=0;batch_is_upload<=0;batch_is_list<=0;strip_mode<=0;
            bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0; stream_crc<=16'hffff;
        end else begin
            gfx_start<=0;batch_start<=0;
            raw_done_sync<={raw_done_sync[0],raw_done};
            raw_started_sync<={raw_started_sync[0],raw_started};
            raw_progress_sync<={raw_progress_sync[0],raw_progress};
            raw_progress_last<=raw_progress_sync[1];
            clk_sync<={clk_sync[1:0],bus_clk}; dir_sync<={dir_sync[0],dir};
            if(!arm || capture_overflow) begin
                valid<=0; rx_index<=0; tx_index<=0; rx_crc<=16'hffff; idle_count<=0;
                gfx_pending<=0;batch_pending<=0;fast_offer<=0;fast_inflight<=0;fast_prepare<=0;
                bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0; stream_crc<=16'hffff;
            end else if(idle_count>=TIMEOUT_CYCLES-1) begin
                valid<=0; rx_index<=0; tx_index<=0; rx_crc<=16'hffff; idle_count<=0;
                gfx_pending<=0;batch_pending<=0;fast_offer<=0;fast_inflight<=0;fast_prepare<=0;
                bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0; stream_crc<=16'hffff;
            end else begin
                idle_count<=idle_count+1;
                if(FAST_REPLY_ENABLE && fast_inflight && raw_progress_sync[1]!=raw_progress_last) idle_count<=0;
                // Four-phase bundled-data handshake. Snapshot metadata before
                // raising offer; source stays frozen until RAW done or abort.
                if(FAST_REPLY_ENABLE && valid && prefixed && !fast_inflight) begin
                    fast_inflight<=1;fast_prepare<=2;
                end else if(fast_inflight) begin
                    if(fast_prepare==2) begin
                        fast_metadata<={strip_mode && list_compressed,strip_mode,tile_mode,bulk_mode,reply[5],reply[4],reply[3],reply[2],reply[1],reply[0]};
                        fast_prepare<=1;
                    end else if(fast_prepare==1 && !raw_done_sync[1] && (feed_primed || !tile_mode || (strip_mode && list_compressed))) begin
                        fast_offer<=1;fast_prepare<=0;
                    end else if(fast_offer && (raw_done_sync[1] || (raw_started_sync[1] && !dir && !dir_sync[1]))) begin
                        valid<=0;fast_offer<=0;fast_inflight<=0;fast_prepare<=0;
                        bulk_mode<=0;tile_mode<=0;strip_mode<=0;prefixed<=0;tx_index<=0;idle_count<=0;
                    end
                end
                if(batch_pending && (gfx_done || strip_progress)) idle_count<=0;
                if(batch_pending && batch_done) begin
                    // A strip is only offered to the prefixed (DMA) reply path.
                    reply[1]<=batch_is_list && list_pixels && !prefixed ? 8'd3:batch_status;
                    reply[4]<=batch_is_list?list_cycles[7:0]:req[4];reply[5]<=batch_is_list?list_cycles[15:8]:8'd1;
                    if(batch_is_list && list_pixels && prefixed) begin bulk_mode<=1;tile_mode<=1;strip_mode<=1;end
                    valid<=1;batch_pending<=0;
                end
                if(batch_pending && batch_receiving && dir_sync[1]) begin
                    batch_pending<=0;rx_index<=0;rx_crc<=16'hffff;
                end
                if(gfx_pending && gfx_done) begin
                    reply[1]<=gfx_status; reply[4]<=gfx_result[7:0]; reply[5]<=gfx_result[15:8];
                    valid<=1; gfx_pending<=0;
                    bulk_mode<=GFX_ENABLE==2 && (logical_opcode==8'h2f || logical_opcode==8'h3b) && gfx_status==0;
                    tile_mode<=logical_opcode==8'h3b && gfx_status==0;
                end
                if(dir_sync[1] && rx_index!=0) begin rx_index<=0; rx_crc<=16'hffff; end
                if(request_event || (rise && dir_sync[1] && dir)) begin
                    idle_count<=0;
                    if(!dir_sync[1] && !dir && !valid && !gfx_pending && !batch_pending) begin
                        if(rx_index==0) begin bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0; stream_crc<=16'hffff; end
                        if(rx_index<7) req[rx_index]<=request_data;
                        if(rx_index<6) rx_crc<=crc_byte(rx_crc,request_data);
                        if(rx_index==7) begin
                            rx_index<=0; rx_crc<=16'hffff;
                            reply[0]<=8'h5a; reply[2]<=req[2]; reply[3]<=2;
                            reply[4]<=0; reply[5]<=0; tx_index<=0; valid<=1;
                            bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0; stream_crc<=16'hffff;
                            prefixed<=req[1][7] && req[0]==8'ha5 && req[3]==2 &&
                                      req[6]==rx_crc[7:0] && request_data==rx_crc[15:8];
                            if(req[0]!=8'ha5 || req[3]!=2 || req[6]!=rx_crc[7:0] || request_data!=rx_crc[15:8]) reply[1]<=1;
                            else case(logical_opcode)
                                8'h40: if(GFX_ENABLE==2) begin
                                    if(req[4]!=0 || req[5]!=0) reply[1]<=3;
                                    else begin reply[1]<=0;reply[4]<=64;reply[5]<=1;end
                                end else reply[1]<=2;
                                // Strip command list: CAPS, then LIST with a 16-bit word count.
                                8'h43: if(GFX_ENABLE==2 && ALL_SCENES_ENABLE) begin
                                    // Value 0: list size, version (1: strips of 32 rows). Value 1: features, bit 0 = replies as tokens (F1rr), bit 1 = translucent triangles.
                                    if(req[4]>1 || req[5]!=0) reply[1]<=3;
                                    else begin reply[1]<=0;reply[4]<=req[4][0]?8'h03:8'h0c;reply[5]<=req[4][0]?8'd0:8'd1;end
                                end else reply[1]<=2;
                                8'h42: if(GFX_ENABLE==2 && ALL_SCENES_ENABLE) begin
                                    valid<=0;batch_pending<=1;batch_is_list<=1;batch_is_2d<=0;batch_is_upload<=0;batch_start<=1;
                                end else reply[1]<=2;
                                8'h41,8'h5f,8'h6e: if(GFX_ENABLE==2 && (logical_opcode==8'h41 || ALL_SCENES_ENABLE)) begin
                                    if(req[4]<1 || req[4]>64 || req[5]!=1) reply[1]<=3;
                                    else begin valid<=0;batch_pending<=1;batch_is_list<=0;batch_is_2d<=logical_opcode==8'h6e;batch_is_upload<=logical_opcode==8'h5f;batch_start<=1;batch_header_crc<=rx_crc;end
                                end else reply[1]<=2;
                                1: begin reply[1]<=0; reply[4]<=8'h54; reply[5]<=8'h50; end
                                2: begin reply[1]<=0; reply[4]<=req[4]; reply[5]<=req[5]; end
                                3: begin reply[1]<=0; reply[4]<=~req[4]; reply[5]<=~req[5]; end
                                4: begin reply[1]<=0; reply[4]<=8; reply[5]<=1; end
                                8'h10,8'h11,8'h12,8'h13,8'h14,8'h15,8'h16:
                                    if(GFX_ENABLE==1) begin
                                        valid<=0; gfx_pending<=1; gfx_start<=1;
                                    end else reply[1]<=2;
                                8'h20,8'h21,8'h22,8'h23,8'h24,8'h25,8'h26,8'h27,
                                8'h28,8'h29,8'h2a,8'h2b,8'h2c,8'h2d,8'h2e,8'h2f,
                                8'h30,8'h31,8'h32,8'h33,8'h34,8'h35,8'h36,8'h37,8'h38,8'h39,8'h3a,8'h3b,8'h3c,8'h3d:
                                    if(GFX_ENABLE==2) begin
                                        valid<=0; gfx_pending<=1; gfx_start<=1;
                                    end else reply[1]<=2;
                                8'h79,8'h7a,8'h7b,8'h7c:
                                    if(GFX_ENABLE==2) begin
                                        valid<=0;gfx_pending<=1;gfx_start<=1;
                                    end else reply[1]<=2;
                                8'h5e,8'h60,8'h61,8'h62,8'h63,8'h64,8'h65,8'h66,8'h67,
                                8'h68,8'h69,8'h6a,8'h6b,8'h6c,8'h6d,8'h6f,
                                8'h70,8'h71,8'h72,8'h73,8'h74,8'h75,8'h76,8'h77,8'h78:
                                    if(GFX_ENABLE==2 && ALL_SCENES_ENABLE) begin
                                        valid<=0;gfx_pending<=1;gfx_start<=1;
                                    end else reply[1]<=2;
                                default: reply[1]<=2;
                            endcase
                        end else rx_index<=rx_index+1'b1;
                    end else if(dir_sync[1] && dir && valid && !use_raw) begin
                        if(bulk_mode && !in_prefix && (logical_tx_index<6 || (logical_tx_index>=8 && logical_tx_index<payload_end)))
                            stream_crc<=crc_byte(stream_crc,legacy_sent);
                        if(!in_prefix && ((!bulk_mode && logical_tx_index==7) || (bulk_mode && logical_tx_index==payload_end+1'b1))) begin
                            valid<=0; tx_index<=0; bulk_mode<=0; tile_mode<=0; strip_mode<=0; prefixed<=0;
                        end
                        else tx_index<=tx_index+1'b1;
                    end
                end
            end
        end
    end
endmodule
