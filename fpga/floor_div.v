// floor(signed/area), one bit per clock. num is aligned to the top bit.
module floor_div(input wire clk,reset_n,abort,start,negative_in,
    input wire [53:0] num_in,input wire [5:0] bits_in,input wire [32:0] area,
    output reg [15:0] quo,output reg [32:0] rem,output reg busy);
    reg [53:0] num;reg [5:0] count;reg negative;
    wire [33:0] shifted={rem,num[53]};
    wire [34:0] trial={1'b0,shifted}-{2'b0,area};
    always @(posedge clk or negedge reset_n)
        if(!reset_n) busy<=0;
        else if(abort) busy<=0;
        else if(start) busy<=1;
        else if(count==0) busy<=0;
    always @(posedge clk) begin
        if(start) begin num<=num_in;count<=bits_in;negative<=negative_in;rem<=0;quo<=0;end
        else if(busy) begin
            if(count!=0) begin
                count<=count-1'b1;num<={num[52:0],1'b0};
                rem<=trial[34]?shifted[32:0]:trial[32:0];quo<={quo[14:0],!trial[34]};
            end else if(negative) begin
                // floor(-M/area) from M = quo*area + rem
                rem<=rem==0?33'd0:area-rem;quo<=rem==0?-quo:~quo;
            end
        end
    end
endmodule
