// Triangle engine for a 640x32 strip: four pixels (one group) per clock. Three triangles
// are in flight: one in the coverage/product unit, one in the dividers, one being drawn.
// Results are bit-exact with triangle_fragment (floor(N/area), strict Z greater).
//  * Edge values are kept as v = floor((w - !top)/16): a pixel is inside when all v>=0.
//  * The walk is a serpentine. Row y is left where row y and row y+1 are both finished in
//    the current direction, so row y+1 can start there and run the other way.
//  * The depth numerator N is linear in x/y and is kept as N = q*area + r, 0<=r<area;
//    q is modulo 2^16, exact wherever the true depth is in range (every covered pixel).
module strip_pipe(
    input wire clk,reset_n,abort,start,
    output wire ready,                   // a start is accepted in this clock
    input wire signed [15:0] ax,ay,bx,by,cx,cy,
    input wire [15:0] za,zb,zc,color,
    input wire [5:0] blend,              // [5:4] 0 opaque, 1 alpha, 2 add; [3:0] weight-1 of color
    input wire [9:0] x0,x1,
    input wire [4:0] y0,y1,
    // Every step of the walk changes the group and a write follows its read by three clocks:
    // they never meet in one group.
    output wire [12:0] read_address,     // {y,x[9:2]}
    input wire [63:0] read_depth,        // one clock later, pixel x[1:0]=0 in the low word
    input wire [63:0] read_color,        // the same pixels
    output reg [3:0] write_valid,
    output reg [12:0] write_address,
    output reg [63:0] write_depth,write_color,
    output reg [15:0] written,           // pixels since the last start of an idle engine
    output reg done,                     // one pulse per accepted triangle
    output wire idle
);
    localparam STEP=2'd0,FIRST=2'd1,ROW=2'd2;                   // products and divisions
    localparam C_FIRST=2'd0,C_ROW=2'd1,C_RIGHT=2'd2,C_LEFT=2'd3;   // steps of q,r
    integer i;genvar g;
    // ---- 1: coverage at the first group, then nine products ----
    reg cover_busy,issue_busy;
    reg [1:0] vertex,kind;
    reg [15:0] s_z[0:2],s_color;reg [5:0] s_blend;
    reg [9:0] s_x0,s_x1;reg [4:0] s_y0,s_y1;
    wire cov_valid,cov_covered,cov_degenerate,cov_swapped;
    wire signed [63:0] cov_area,cov_wa,cov_wb,cov_wc;
    wire signed [16:0] ex0,ey0,ex1,ey1,ex2,ey2;   // edges b->c, c->a, a->b
    wire [2:0] cov_top;
    assign ready=!cover_busy && !issue_busy;
    triangle_coverage setup(.clk(clk),.reset_n(reset_n),.in_valid(start && ready),
        .ax(ax),.ay(ay),.bx(bx),.by(by),.cx(cx),.cy(cy),
        .pixel_x({x0[9:2],2'b00}),.pixel_y({4'b0,y0}),.out_valid(cov_valid),
        .covered(cov_covered),.degenerate(cov_degenerate),.winding_swapped(cov_swapped),
        .area(cov_area),.weight_a(cov_wa),.weight_b(cov_wb),.weight_c(cov_wc),
        .edge_x0(ex0),.edge_y0(ey0),.edge_x1(ex1),.edge_y1(ey1),.edge_x2(ex2),.edge_y2(ey2),.edge_top(cov_top));
    // The flags of the coverage unit belong to its last stage; keep them with the weights.
    reg [2:0] top_kept;
    wire signed [34:0] cw[0:2];
    wire signed [17:0] cgx[0:2],cgy[0:2];
    assign cw[0]=cov_wa[34:0];assign cw[1]=cov_wb[34:0];assign cw[2]=cov_wc[34:0];
    assign cgx[0]=cov_swapped?ey0:-ey0;assign cgx[1]=cov_swapped?ey1:-ey1;assign cgx[2]=cov_swapped?ey2:-ey2;
    assign cgy[0]=cov_swapped?-ex0:ex0;assign cgy[1]=cov_swapped?-ex1:ex1;assign cgy[2]=cov_swapped?-ex2:ex2;
    // One 35x17 multiplier and one accumulator. Everything waits while the sum of the first
    // kind has no divider to go to.
    reg valid1,valid2,sum_valid;
    reg [1:0] vertex1,vertex2,kind1,kind2,sum_kind;
    reg signed [34:0] mul_a;
    reg signed [16:0] mul_b;
    reg signed [51:0] product;
    reg signed [53:0] acc;
    reg divide_busy;
    wire load;
    wire capture=sum_valid && sum_kind==STEP && (!divide_busy || load);
    wire run=!(sum_valid && sum_kind==STEP) || capture;
    always @(posedge clk) if(run) begin
        mul_a<=kind==FIRST?cw[vertex]:kind==STEP?{{17{cgx[vertex][17]}},cgx[vertex]}:{{17{cgy[vertex][17]}},cgy[vertex]};
        mul_b<={1'b0,s_z[vertex]};
        product<=mul_a*mul_b;
        acc<=(vertex2==0?54'sd0:acc)+product;
        vertex1<=vertex;vertex2<=vertex1;kind1<=kind;kind2<=kind1;sum_kind<=kind2;
    end
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin cover_busy<=0;issue_busy<=0;valid1<=0;valid2<=0;sum_valid<=0;vertex<=0;kind<=STEP;end
        else if(abort) begin cover_busy<=0;issue_busy<=0;valid1<=0;valid2<=0;sum_valid<=0;vertex<=0;kind<=STEP;end
        else begin
            if(start && ready) cover_busy<=1;
            if(cover_busy && cov_valid) begin cover_busy<=0;issue_busy<=!cov_degenerate;end
            if(run) begin
                valid1<=issue_busy;valid2<=valid1;sum_valid<=valid2 && vertex2==2;
                if(issue_busy) begin
                    vertex<=vertex==2?2'd0:vertex+1'b1;
                    if(vertex==2) begin kind<=kind==ROW?STEP:kind+1'b1;if(kind==ROW) issue_busy<=0;end
                end
            end
        end
    end
    always @(posedge clk) begin
        if(ready) begin s_z[0]<=za;s_z[1]<=zb;s_z[2]<=zc;s_color<=color;s_blend<=blend;s_x0<=x0;s_x1<=x1;s_y0<=y0;s_y1<=y1;end
        if(cov_valid) top_kept<=cov_top;
    end
    // ---- 2: three dividers, two bits per clock ----
    // |N|<2^50. Steps are below 2^33 and are scaled by 16. clock counts from the capture.
    reg [4:0] clock;
    reg [32:0] area;
    reg signed [17:0] f_gx[0:2],f_gy[0:2];
    reg signed [29:0] f_v[0:2];
    reg [15:0] f_color;reg [5:0] f_blend;reg [7:0] f_left,f_right;reg [4:0] f_y0,f_y1;reg [3:0] f_mask_left,f_mask_right;
    wire [53:0] magnitude=acc[53]?-acc:acc;
    wire [15:0] quo[0:2];wire [32:0] rem[0:2];wire [2:0] negative;
    // Quotients are complete in clock 20 (step, kept until 24), 29 (first) and 26 (row).
    strip_divider #(38) div_step(clk,capture,clock<20,acc[53],{magnitude[33:0],4'b0},area,quo[0],rem[0],negative[0]);
    strip_divider #(50) div_first(clk,sum_valid && sum_kind==FIRST,clock<29,acc[53],magnitude[49:0],area,quo[1],rem[1],negative[1]);
    strip_divider #(38) div_row(clk,sum_valid && sum_kind==ROW,clock<26,acc[53],{magnitude[33:0],4'b0},area,quo[2],rem[2],negative[2]);
    // One result a clock becomes floor(+-M/area); multiples of the x step are added up.
    wire [1:0] pick=clock==29?FIRST:clock==26?ROW:STEP;
    wire [15:0] raw_q=quo[pick];
    wire [32:0] raw_r=rem[pick];
    wire invert=negative[pick]^(clock==24);
    wire whole=raw_r==0;
    wire [15:0] res_q=(raw_q^{16{invert}})+(invert && whole);
    wire [32:0] res_r=!invert?raw_r:whole?33'd0:area-raw_r;
    reg [15:0] one_q,sum_q;reg [32:0] one_r,sum_r;
    wire [33:0] more={1'b0,sum_r}+{1'b0,one_r};
    wire [34:0] more_less={1'b0,more}-{2'b0,area};
    wire [33:0] sum_less={1'b0,sum_r}-{1'b0,area};
    reg [49:0] f_lane[1:3];              // {q, r-area} of 1, 2 and 3 pixels
    reg [48:0] steps[0:7];               // {q, r} of a move, for the drawn and the next triangle
    reg side;                            // half of steps written here
    wire write_sum=clock==24 || clock==28,write_res=clock==26 || clock==29;
    always @(posedge clk) begin
        if(write_sum || write_res) steps[{side,clock==24?C_RIGHT:clock==28?C_LEFT:clock==26?C_ROW:C_FIRST}]<=write_sum?{sum_q,sum_r}:{res_q,res_r};
        if(clock==20 || clock==24) begin one_q<=res_q;one_r<=res_r;sum_q<=res_q;sum_r<=res_r;end
        else begin sum_q<=sum_q+one_q+!more_less[34];sum_r<=more_less[34]?more[32:0]:more_less[32:0];end
        for(i=1;i<4;i=i+1) if(clock==20+i) f_lane[i]<={sum_q,sum_less};
        if(capture) begin
            area<=cov_area[32:0];
            for(i=0;i<3;i=i+1) begin
                f_gx[i]<=cgx[i];f_gy[i]<=cgy[i];
                f_v[i]<=$signed(cw[i][33:4])-$signed({29'b0,cw[i][3:0]==0 && !top_kept[i]});
            end
            f_color<=s_color;f_blend<=s_blend;f_left<=s_x0[9:2];f_right<=s_x1[9:2];f_y0<=s_y0;f_y1<=s_y1;
            f_mask_left<=4'b1111<<s_x0[1:0];f_mask_right<=4'b1111>>(2'd3-s_x1[1:0]);
        end
    end
    wire prepared=divide_busy && clock==30;
    // ---- 3: the walk ----
    localparam W_IDLE=0,W_LOADED=1,W_ENTER=2,W_RUN=3;
    reg [1:0] walk;
    assign load=prepared && walk==W_IDLE;
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin divide_busy<=0;clock<=0;side<=0;end
        else if(abort) begin divide_busy<=0;clock<=0;end
        else begin
            if(load) begin divide_busy<=0;side<=!side;end
            if(capture) begin divide_busy<=1;clock<=1;end
            else if(divide_busy && clock!=30) clock<=clock+1'b1;
        end
    end
    reg signed [17:0] gx[0:2],gy[0:2];
    reg signed [19:0] gx3[0:2];
    reg signed [29:0] v[0:2],u[0:2];     // first pixel of the group, in this row and in the next
    reg [2:0] rising,falling;            // sign of gx
    reg [7:0] group,left,right;reg [4:0] y,bottom;
    reg [3:0] mask_left,mask_right;
    reg rightward,last_row;
    wire signed [29:0] v_next[0:2],u_next[0:2];
    wire [2:0] v_out,u_out;              // nothing of the row is left in this direction
    generate for(g=0;g<3;g=g+1) begin: edges
        wire signed [29:0] stride={{10{gx[g][17]}},gx[g],2'b00};
        assign v_next[g]=rightward?v[g]+stride:v[g]-stride;
        assign u_next[g]=rightward?u[g]+stride:u[g]-stride;
        assign v_out[g]=rightward?!rising[g] && v_next[g][29]:!falling[g] && v[g][29];
        assign u_out[g]=rightward?!rising[g] && u_next[g][29]:!falling[g] && u[g][29];
    end endgenerate
    wire at_left=group==left,at_right=group==right;
    wire row_end=(rightward?at_right:at_left) || (|v_out && (|u_out || last_row));
    wire running=walk==W_RUN;
    wire finish=running && row_end && last_row;
    wire next_row=!running || row_end;
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) walk<=W_IDLE;
        else if(abort) walk<=W_IDLE;
        else case(walk)
            W_IDLE: if(prepared) walk<=W_LOADED;
            W_LOADED: walk<=W_ENTER;
            W_ENTER: walk<=W_RUN;
            W_RUN: if(finish) walk<=W_IDLE;
        endcase
    end
    reg [32:0] area_now;
    reg [49:0] lane[1:3];
    reg [15:0] color_now,color_late;
    // Blending, per channel: (old*keep + colour*weight + 8)/16, keep = 16-weight (alpha) or 16 (add, saturated).
    // colour*weight+8 and keep are ready one clock after color_now, with color_late.
    // Products in logic: as '*' they take the DSP lanes that the fire and the depth need.
    function [10:0] times;input [5:0] c;input [4:0] k;   // k = 0..16
        times=k[4]?{1'b0,c,4'b0}:({5'b0,c&{6{k[0]}}}+{4'b0,c&{6{k[1]}},1'b0})+({3'b0,c&{6{k[2]}},2'b0}+{2'b0,c&{6{k[3]}},3'b0});
    endfunction
    reg [5:0] blend_now;reg blended;reg [4:0] keep;
    reg [9:0] part_r,part_b;reg [10:0] part_g;
    wire [4:0] weight={1'b0,blend_now[3:0]}+5'd1;
    reg side_now;
    always @(posedge clk) begin
        if(load) begin
            for(i=0;i<3;i=i+1) begin gx[i]<=f_gx[i];gy[i]<=f_gy[i];rising[i]<=f_gx[i]>0;falling[i]<=f_gx[i][17];end
            for(i=1;i<4;i=i+1) lane[i]<=f_lane[i];
            group<=f_left;left<=f_left;right<=f_right;y<=f_y0;bottom<=f_y1;last_row<=f_y0==f_y1;rightward<=1;
            mask_left<=f_mask_left;mask_right<=f_mask_right;color_now<=f_color;blend_now<=f_blend;area_now<=area;side_now<=side;
        end else if(running) begin
            if(row_end) begin y<=y+1'b1;last_row<=y+1'b1==bottom;rightward<=!rightward;end
            else group<=rightward?group+1'b1:group-1'b1;
        end
        color_late<=color_now;blended<=blend_now[5:4]!=0;keep<=blend_now[5]?5'd16:5'd16-weight;
        part_r<=times({1'b0,color_now[15:11]},weight)+11'd8;part_g<=times(color_now[10:5],weight)+11'd8;part_b<=times({1'b0,color_now[4:0]},weight)+11'd8;
        for(i=0;i<3;i=i+1) begin
            gx3[i]<=gx[i]+$signed({gx[i],1'b0});
            if(load) u[i]<=f_v[i];
            else if(walk[1]) u[i]<=next_row?u[i]+gy[i]:u_next[i];
            if(walk[1]) v[i]<=next_row?u[i]:v_next[i];
        end
    end
    assign read_address={y,group};
    // ---- 4: coverage of the four pixels, their depths, compare, write ----
    // |3*gx|<2^18: far from the edge all four pixels have the sign of the first one.
    reg [3:0] outside[0:2];
    generate for(g=0;g<3;g=g+1) begin: lanes
        wire near=&v[g][29:19] || ~|v[g][29:19];
        wire signed [20:0] base={v[g][19],v[g][19:0]};
        wire signed [20:0] v1=base+gx[g],v2=base+$signed({gx[g],1'b0}),v3=base+gx3[g];
        always @(posedge clk) outside[g]<=near?{v3[20],v2[20],v1[20],v[g][29]}:{4{v[g][29]}};
    end endgenerate
    reg seen1;reg [3:0] allowed,hit;
    reg [1:0] move;
    reg [15:0] q;reg [32:0] r;
    wire [48:0] now=steps[{side_now,move}];
    wire [33:0] r_more={1'b0,r}+{1'b0,now[32:0]};
    wire [34:0] r_less={1'b0,r_more}-{2'b0,area_now};
    reg [12:0] address1,address2;
    reg [15:0] depth[0:3],old_depth[0:3],old_color[0:3];
    wire [3:0] pass;
    wire [49:0] ahead[0:3];
    assign ahead[0]={q,34'b0};
    generate for(g=0;g<4;g=g+1) begin: pixel
        assign pass[g]=hit[g] && depth[g]>old_depth[g];
        if(g!=0) assign ahead[g]={q,1'b0,r}+lane[g];   // carry of r+(step-area) goes into q
        always @(posedge clk) begin old_depth[g]<=read_depth[16*g+:16];old_color[g]<=read_color[16*g+:16];depth[g]<=ahead[g][49:34];end
        wire [10:0] sum_r=times({1'b0,old_color[g][15:11]},keep)+part_r,sum_b=times({1'b0,old_color[g][4:0]},keep)+part_b;
        wire [11:0] sum_g=times(old_color[g][10:5],keep)+part_g;
        wire [15:0] mixed={sum_r[8:4]|{5{|sum_r[10:9]}},sum_g[9:4]|{6{|sum_g[11:10]}},sum_b[8:4]|{5{|sum_b[10:9]}}};
        always @(posedge clk) begin
            write_color[16*g+:16]<=blended?mixed:color_late;
            write_depth[16*g+:16]<=blended?old_depth[g]:depth[g];
        end
    end endgenerate
    always @(posedge clk) begin
        move<=!running?C_FIRST:row_end?C_ROW:rightward?C_RIGHT:C_LEFT;
        if(walk==W_ENTER) begin q<=0;r<=0;end
        else begin q<=q+now[48:33]+!r_less[34];r<=r_less[34]?r_more[32:0]:r_less[32:0];end
        allowed<=(at_left?mask_left:4'hf)&(at_right?mask_right:4'hf);
        hit<=~(outside[0]|outside[1]|outside[2])&allowed&{4{seen1}};
        address1<=read_address;address2<=address1;
        write_address<=address2;
    end
    reg [3:0] flight;                    // clocks since the last group of a triangle
    assign idle=ready && !divide_busy && walk==W_IDLE && flight==0;
    always @(posedge clk or negedge reset_n) begin
        if(!reset_n) begin seen1<=0;write_valid<=0;flight<=0;done<=0;written<=0;end
        else if(abort) begin seen1<=0;write_valid<=0;flight<=0;done<=0;written<=0;end
        else begin
            seen1<=running;write_valid<=pass;
            flight<={flight[2:0],finish};
            done<=flight[3] || (cover_busy && cov_valid && cov_degenerate);
            if(start && idle) written<=0;
            else written<=written+write_valid[0]+write_valid[1]+write_valid[2]+write_valid[3];
        end
    end
endmodule
// Restoring division, two bits per clock. The quotient enters at the low end of num.
module strip_divider #(parameter BITS=50)(input wire clk,start,run,negative_in,
    input wire [BITS-1:0] num_in,input wire [32:0] area,
    output wire [15:0] quo,output reg [32:0] rem,output reg negative);
    reg [BITS-1:0] num;
    wire [33:0] shift1={rem,num[BITS-1]};
    wire [34:0] trial1={1'b0,shift1}-{2'b0,area};
    wire [32:0] rem1=trial1[34]?shift1[32:0]:trial1[32:0];
    wire [33:0] shift2={rem1,num[BITS-2]};
    wire [34:0] trial2={1'b0,shift2}-{2'b0,area};
    assign quo=num[15:0];
    always @(posedge clk)
        if(start) begin num<=num_in;rem<=0;negative<=negative_in;end
        else if(run) begin num<={num[BITS-3:0],!trial1[34],!trial2[34]};rem<=trial2[34]?shift2[32:0]:trial2[32:0];end
endmodule
