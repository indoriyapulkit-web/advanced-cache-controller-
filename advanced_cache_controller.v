module advanced_cache_controller#(parameter addr_width=32,line_width=256,req_id_width= 4,mem_id_width= 4,way_width=2,wb_ind_width=4,mem_buf_width = 1 + 1 + 1 + addr_width +req_id_width + wb_ind_width,wb_buf_width = 1 + 1 + addr_width + line_width + 1,num_sets=128,num_ways=(1<<way_width),num_lines=num_sets*num_ways,offset_width=$clog2(line_width/8),index_width=$clog2(num_sets),tag_width=addr_width-index_width-offset_width,plru_width=num_ways-1,line_idx_width=$clog2(num_lines),mem_buf_depth=(1<<mem_id_width),wb_buf_depth=(1<<wb_ind_width),mem_addr_lsb=req_id_width+wb_ind_width,mem_addr_msb=mem_addr_lsb+addr_width-1)(
    input clk,rst,
    //procc request
    input cpu_req_valid,cpu_req_write,
    output cpu_req_ready,
    input [req_id_width-1:0] cpu_req_id,
    input [addr_width-1:0] cpu_req_addr,
    input [line_width-1:0] cpu_req_wdata,
    //procc response
    output reg cpu_resp_valid,
    output reg [req_id_width-1:0] cpu_resp_id,
    output reg [line_width-1:0] cpu_resp_rdata,
    output reg cpu_resp_error,
    //mem command
    output reg mem_cmd_valid,
    output reg [mem_id_width-1:0] mem_cmd_id,
    output reg [addr_width-1:0] mem_cmd_addr,
    output reg [line_width-1:0] mem_req_wdata,
    output reg mem_req_write,
    //mem response
    input mem_resp_valid,
    input [mem_id_width-1:0] mem_resp_id,
    input [line_width-1:0] mem_resp_rdata,
    input mem_resp_error,
    //maintenance 
    input maint_req_valid,
    input [2:0]maint_req_op,
    input [addr_width-1:0] maint_req_addr,
    output reg maint_resp_valid,
    output reg maint_resp_error 
    );
    reg [line_width-1:0] cache_data [0:num_lines-1];
    reg [tag_width-1:0] tag_array [0:num_lines-1];
    reg valid_array [0:num_lines-1];
    reg dirty_array [0:num_lines-1];
    
    wire [tag_width-1:0] req_tag;
    wire [index_width-1:0] req_idx;
    assign req_tag=cpu_req_addr[addr_width-1:index_width+offset_width];
    assign req_idx=cpu_req_addr[index_width+offset_width-1:offset_width];
    
    wire [tag_width-1:0] mem_req_tag;
    wire [index_width-1:0] mem_req_idx; 
    
    reg [mem_buf_width-1:0] mem_buf[0:mem_buf_depth-1];
    reg [wb_buf_width-1:0] wb_buf[0:wb_buf_depth-1]; 
    
    localparam [1:0] idle=2'b0,scan=2'b01,waitt=2'd2,done=2'd3; 
    
    assign mem_req_tag = mem_buf[mem_resp_id][mem_addr_msb:mem_addr_lsb+offset_width+index_width];
    assign mem_req_idx = mem_buf[mem_resp_id][mem_addr_lsb+offset_width+index_width-1:mem_addr_lsb+offset_width];
    wire wb_buf_full;
    assign wb_buf_full = &{wb_buf[15][wb_buf_width-1],wb_buf[14][wb_buf_width-1],wb_buf[13][wb_buf_width-1],wb_buf[12][wb_buf_width-1],wb_buf[11][wb_buf_width-1],wb_buf[10][wb_buf_width-1],wb_buf[9][wb_buf_width-1],wb_buf[8][wb_buf_width-1],wb_buf[7][wb_buf_width-1],wb_buf[6][wb_buf_width-1],wb_buf[5][wb_buf_width-1],wb_buf[4][wb_buf_width-1],wb_buf[3][wb_buf_width-1],wb_buf[2][wb_buf_width-1],wb_buf[1][wb_buf_width-1],wb_buf[0][wb_buf_width-1]};
    wire mem_buf_empty,wb_buf_empty;
    assign mem_buf_empty=~|{mem_buf[15][mem_buf_width-1],mem_buf[14][mem_buf_width-1],mem_buf[13][mem_buf_width-1],mem_buf[12][mem_buf_width-1],mem_buf[11][mem_buf_width-1],mem_buf[10][mem_buf_width-1],mem_buf[9][mem_buf_width-1],mem_buf[8][mem_buf_width-1],mem_buf[7][mem_buf_width-1],mem_buf[6][mem_buf_width-1],mem_buf[5][mem_buf_width-1],mem_buf[4][mem_buf_width-1],mem_buf[3][mem_buf_width-1],mem_buf[2][mem_buf_width-1],mem_buf[1][mem_buf_width-1],mem_buf[0][mem_buf_width-1]};
    assign wb_buf_empty=~|{wb_buf[15][wb_buf_width-1],wb_buf[14][wb_buf_width-1],wb_buf[13][wb_buf_width-1],wb_buf[12][wb_buf_width-1],wb_buf[11][wb_buf_width-1],wb_buf[10][wb_buf_width-1],wb_buf[9][wb_buf_width-1],wb_buf[8][wb_buf_width-1],wb_buf[7][wb_buf_width-1],wb_buf[6][wb_buf_width-1],wb_buf[5][wb_buf_width-1],wb_buf[4][wb_buf_width-1],wb_buf[3][wb_buf_width-1],wb_buf[2][wb_buf_width-1],wb_buf[1][wb_buf_width-1],wb_buf[0][wb_buf_width-1]};
    reg [plru_width-1:0] plru_bits[0:num_sets-1];
    
    reg [1:0]maint_state,maint_next_state;
    reg [2:0]maint_op;
    reg [tag_width-1:0]maint_tag;
    reg [index_width-1:0] maint_idx;
    reg wbb_clr,mem_clr,cache_clr;
    reg [line_idx_width-1:0]maint_count;
    reg [wb_ind_width-1:0] maint_wb_idx;  
    reg maint_cmd_found,wb_transfer_done,mem_buf_allocated; 
    wire mem_buf_full;
    assign mem_buf_full = &{mem_buf[15][mem_buf_width-1],mem_buf[14][mem_buf_width-1],mem_buf[13][mem_buf_width-1],mem_buf[12][mem_buf_width-1],mem_buf[11][mem_buf_width-1],mem_buf[10][mem_buf_width-1],mem_buf[9][mem_buf_width-1],mem_buf[8][mem_buf_width-1],mem_buf[7][mem_buf_width-1],mem_buf[6][mem_buf_width-1],mem_buf[5][mem_buf_width-1],mem_buf[4][mem_buf_width-1],mem_buf[3][mem_buf_width-1],mem_buf[2][mem_buf_width-1],mem_buf[1][mem_buf_width-1],mem_buf[0][mem_buf_width-1]}; 
    wire req_line_pending;
    wire req_line_wb_pending,mem_resp_invalidated_now,cpu_req_cache_hit,cpu_req_wb_blocked,read_miss_pending;
    assign req_line_pending =
    (mem_buf[0][mem_buf_width-1]&&!mem_buf[0][mem_buf_width-3]&&mem_buf[0][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[1][mem_buf_width-1]&&!mem_buf[1][mem_buf_width-3]&&mem_buf[1][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[2][mem_buf_width-1]&&!mem_buf[2][mem_buf_width-3]&&mem_buf[2][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[3][mem_buf_width-1]&&!mem_buf[3][mem_buf_width-3]&&mem_buf[3][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[4][mem_buf_width-1]&&!mem_buf[4][mem_buf_width-3]&&mem_buf[4][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[5][mem_buf_width-1]&&!mem_buf[5][mem_buf_width-3]&&mem_buf[5][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[6][mem_buf_width-1]&&!mem_buf[6][mem_buf_width-3]&&mem_buf[6][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[7][mem_buf_width-1]&&!mem_buf[7][mem_buf_width-3]&&mem_buf[7][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[8][mem_buf_width-1]&&!mem_buf[8][mem_buf_width-3]&&mem_buf[8][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[9][mem_buf_width-1]&&!mem_buf[9][mem_buf_width-3]&&mem_buf[9][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[10][mem_buf_width-1]&&!mem_buf[10][mem_buf_width-3]&&mem_buf[10][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[11][mem_buf_width-1]&&!mem_buf[11][mem_buf_width-3]&&mem_buf[11][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[12][mem_buf_width-1]&&!mem_buf[12][mem_buf_width-3]&&mem_buf[12][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[13][mem_buf_width-1]&&!mem_buf[13][mem_buf_width-3]&&mem_buf[13][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[14][mem_buf_width-1]&&!mem_buf[14][mem_buf_width-3]&&mem_buf[14][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]) ||
    (mem_buf[15][mem_buf_width-1]&&!mem_buf[15][mem_buf_width-3]&&mem_buf[15][mem_addr_msb:mem_addr_lsb+offset_width]==cpu_req_addr[addr_width-1:offset_width]);
    assign req_line_wb_pending =
    (wb_buf[0][wb_buf_width-1]&&(wb_buf[0][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[1][wb_buf_width-1]&&(wb_buf[1][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[2][wb_buf_width-1]&&(wb_buf[2][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[3][wb_buf_width-1]&&(wb_buf[3][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[4][wb_buf_width-1]&&(wb_buf[4][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[5][wb_buf_width-1]&&(wb_buf[5][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[6][wb_buf_width-1]&&(wb_buf[6][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[7][wb_buf_width-1]&&(wb_buf[7][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[8][wb_buf_width-1]&&(wb_buf[8][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[9][wb_buf_width-1]&&(wb_buf[9][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[10][wb_buf_width-1]&&(wb_buf[10][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[11][wb_buf_width-1]&&(wb_buf[11][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[12][wb_buf_width-1]&&(wb_buf[12][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[13][wb_buf_width-1]&&(wb_buf[13][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[14][wb_buf_width-1]&&(wb_buf[14][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width])) ||
    (wb_buf[15][wb_buf_width-1]&&(wb_buf[15][line_width+addr_width:line_width+1+offset_width]==cpu_req_addr[addr_width-1:offset_width]));
    assign read_miss_pending =
    (mem_buf[0][mem_buf_width-1]&&!mem_buf[0][mem_buf_width-3]) ||
    (mem_buf[1][mem_buf_width-1]&&!mem_buf[1][mem_buf_width-3]) ||
    (mem_buf[2][mem_buf_width-1]&&!mem_buf[2][mem_buf_width-3]) ||
    (mem_buf[3][mem_buf_width-1]&&!mem_buf[3][mem_buf_width-3]) ||
    (mem_buf[4][mem_buf_width-1]&&!mem_buf[4][mem_buf_width-3]) ||
    (mem_buf[5][mem_buf_width-1]&&!mem_buf[5][mem_buf_width-3]) ||
    (mem_buf[6][mem_buf_width-1]&&!mem_buf[6][mem_buf_width-3]) ||
    (mem_buf[7][mem_buf_width-1]&&!mem_buf[7][mem_buf_width-3]) ||
    (mem_buf[8][mem_buf_width-1]&&!mem_buf[8][mem_buf_width-3]) ||
    (mem_buf[9][mem_buf_width-1]&&!mem_buf[9][mem_buf_width-3]) ||
    (mem_buf[10][mem_buf_width-1]&&!mem_buf[10][mem_buf_width-3]) ||
    (mem_buf[11][mem_buf_width-1]&&!mem_buf[11][mem_buf_width-3]) ||
    (mem_buf[12][mem_buf_width-1]&&!mem_buf[12][mem_buf_width-3]) ||
    (mem_buf[13][mem_buf_width-1]&&!mem_buf[13][mem_buf_width-3]) ||
    (mem_buf[14][mem_buf_width-1]&&!mem_buf[14][mem_buf_width-3]) ||
    (mem_buf[15][mem_buf_width-1]&&!mem_buf[15][mem_buf_width-3]);
    assign cpu_req_cache_hit = (valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]] && tag_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]]==cpu_req_addr[addr_width-1:index_width+offset_width]) || (valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+1] && tag_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+1]==cpu_req_addr[addr_width-1:index_width+offset_width]) || (valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+2] && tag_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+2]==cpu_req_addr[addr_width-1:index_width+offset_width]) || (valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+3] && tag_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+3]==cpu_req_addr[addr_width-1:index_width+offset_width]);
    assign cpu_req_wb_blocked=wb_buf_full&&!cpu_req_cache_hit&&valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]]&&valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+1]&&valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+2]&&valid_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+3]&&(((plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][2:1]==2'b00)&&dirty_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]]) || ((plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][2:1]==2'b01) && dirty_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+1]) || ((plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][2]==1'b1)&&
    (plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][0]==1'b0) && dirty_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+2])||((plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][2]==1'b1)&&(plru_bits[cpu_req_addr[index_width+offset_width-1:offset_width]][0]==1'b1)&&dirty_array[num_ways*cpu_req_addr[index_width+offset_width-1:offset_width]+3]));
    assign cpu_req_ready = (maint_state==idle) && !maint_req_valid && (!mem_resp_valid || mem_buf[mem_resp_id][mem_buf_width-3]) && !req_line_pending && !req_line_wb_pending && !mem_buf_full && !cpu_req_wb_blocked;
    assign mem_resp_invalidated_now = mem_resp_valid && mem_buf[mem_resp_id][mem_buf_width-1] && !mem_buf[mem_resp_id][mem_buf_width-3] && maint_req_valid && (maint_state==idle) && ((maint_req_op==3'b001)||(maint_req_op==3'b010)||(((maint_req_op==3'b100)||(maint_req_op==3'b101))&&(mem_buf[mem_resp_id][mem_addr_msb:mem_addr_lsb+offset_width]==maint_req_addr[addr_width-1:offset_width])));
    
    integer i;
    always@(posedge clk or posedge rst ) begin
        if(rst) begin //rst block
            maint_state<=idle;
            maint_op<=0;
            maint_count <=0;   
            wbb_clr <=0;
            mem_clr <= 0;
            cache_clr<= 0;
            cpu_resp_valid <= 0;
            mem_cmd_valid <= 0;
            cpu_resp_error <=0;
            maint_resp_valid <= 0;
            maint_resp_error <= 0;
            for(i=0;i<mem_buf_depth;i=i+1) begin
                mem_buf[i]<=0;
                wb_buf[i] <=0;
            end
            for(i=0;i<num_lines;i=i+1) begin
                valid_array[i]<=0;
                dirty_array[i] <=0;
            end
            for(i=0;i<num_sets;i=i+1) begin
                plru_bits[i]<=0;
            end
        end
        else begin
            mem_buf_allocated=0;
            cpu_resp_valid<=0;
            mem_cmd_valid<=0;
            maint_resp_valid<=0;
            maint_resp_error<=0;
            if(maint_req_valid||maint_state!=idle) begin//maint task
                if(maint_req_valid&&maint_state==idle) begin 
                    wbb_clr<=0;
                    mem_clr<=0;
                    cache_clr<=0;
                    maint_state<=scan;
                    maint_op<=maint_req_op;
                    maint_tag<=maint_req_addr[addr_width-1:index_width+offset_width];
                    maint_idx<=maint_req_addr[index_width+offset_width-1:offset_width];
                    maint_count<=0;
                    for(i=0;i<mem_buf_depth;i=i+1) begin
                        if(mem_buf[i][mem_buf_width-1]&&!mem_buf[i][mem_buf_width-3]) begin
                            if((maint_req_op==3'b001)||(maint_req_op==3'b010))
                                mem_buf[i][0]<=1'b1;
                            else if(((maint_req_op==3'b100)||(maint_req_op==3'b101))&&(mem_buf[i][mem_addr_msb:mem_addr_lsb+offset_width]==maint_req_addr[addr_width-1:offset_width]))
                                mem_buf[i][0]<=1'b1;
                        end
                    end
                end
                else begin    
                    if(maint_state==done) begin 
                        maint_state<=idle;
                        maint_resp_error<=maint_resp_error||(maint_op==3'b111);
                        maint_resp_valid<=1;
                    end
                    else begin
                        case (maint_op) 
                            3'b000:begin 
                                if(cache_clr&&mem_buf_empty&&wb_buf_empty) begin
                                    maint_state<=done;
                                    maint_count<=0;
                                end
                                else if(maint_state==scan) begin //mem req
                                    maint_state<=(wbb_clr && mem_clr && !cache_clr && wb_buf_empty && read_miss_pending) ? scan : waitt;
                                    if(!wbb_clr||cache_clr||!wb_buf_empty) begin  
                                        if (mem_buf[0][mem_buf_width-1] && !mem_buf[0][mem_buf_width-2]) begin
                                            mem_buf[0][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd0;
                                            mem_cmd_addr<=mem_buf[0][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[0][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[0][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[1][mem_buf_width-1]&& !mem_buf[1][mem_buf_width-2]) begin
                                            mem_buf[1][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd1;
                                            mem_cmd_addr<=mem_buf[1][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[1][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[1][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[2][mem_buf_width-1]&& !mem_buf[2][mem_buf_width-2]) begin
                                            mem_buf[2][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd2;
                                            mem_cmd_addr<=mem_buf[2][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[2][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[2][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[3][mem_buf_width-1]&& !mem_buf[3][mem_buf_width-2]) begin
                                            mem_buf[3][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd3;
                                            mem_cmd_addr<=mem_buf[3][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[3][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[3][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[4][mem_buf_width-1]&& !mem_buf[4][mem_buf_width-2]) begin
                                            mem_buf[4][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd4;
                                            mem_cmd_addr<=mem_buf[4][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[4][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[4][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[5][mem_buf_width-1]&& !mem_buf[5][mem_buf_width-2]) begin
                                            mem_buf[5][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd5;
                                            mem_cmd_addr<=mem_buf[5][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[5][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[5][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[6][mem_buf_width-1]&& !mem_buf[6][mem_buf_width-2]) begin
                                            mem_buf[6][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd6;
                                            mem_cmd_addr<=mem_buf[6][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[6][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[6][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[7][mem_buf_width-1]&& !mem_buf[7][mem_buf_width-2]) begin
                                            mem_buf[7][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd7;
                                            mem_cmd_addr<=mem_buf[7][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[7][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[7][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[8][mem_buf_width-1]&& !mem_buf[8][mem_buf_width-2]) begin
                                            mem_buf[8][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd8;
                                            mem_cmd_addr<=mem_buf[8][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[8][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[8][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[9][mem_buf_width-1]&& !mem_buf[9][mem_buf_width-2]) begin
                                            mem_buf[9][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd9;
                                            mem_cmd_addr<=mem_buf[9][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[9][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[9][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[10][mem_buf_width-1]&& !mem_buf[10][mem_buf_width-2]) begin
                                            mem_buf[10][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd10;
                                            mem_cmd_addr<=mem_buf[10][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[10][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[10][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[11][mem_buf_width-1]&& !mem_buf[11][mem_buf_width-2]) begin
                                            mem_buf[11][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd11;
                                            mem_cmd_addr<=mem_buf[11][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[11][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[11][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[12][mem_buf_width-1]&& !mem_buf[12][mem_buf_width-2]) begin
                                            mem_buf[12][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd12;                                    
                                            mem_cmd_addr<=mem_buf[12][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[12][mem_buf_width-3];                                    
                                            mem_req_wdata<=wb_buf[mem_buf[12][wb_ind_width-1:0]][line_width:1];      
                                        end
                                        else if (mem_buf[13][mem_buf_width-1]&& !mem_buf[13][mem_buf_width-2]) begin
                                            mem_buf[13][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd13;                                    
                                            mem_cmd_addr<=mem_buf[13][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[13][mem_buf_width-3];                                    
                                            mem_req_wdata<=wb_buf[mem_buf[13][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[14][mem_buf_width-1]&& !mem_buf[14][mem_buf_width-2]) begin
                                            mem_buf[14][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd14;                                    
                                            mem_cmd_addr<=mem_buf[14][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[14][mem_buf_width-3];                                   
                                            mem_req_wdata<=wb_buf[mem_buf[14][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[15][mem_buf_width-1]&& !mem_buf[15][mem_buf_width-2]) begin
                                            mem_buf[15][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd15;                                    
                                            mem_cmd_addr<=mem_buf[15][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[15][mem_buf_width-3];                                   
                                            mem_req_wdata<=wb_buf[mem_buf[15][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else begin 
                                            mem_clr<=1;
                                            maint_state<=scan;
                                            wbb_clr<=1;
                                        end
                                    end
                                    else if(wbb_clr&&mem_clr&&!cache_clr&&!read_miss_pending) begin //clearing cache
                                        if(valid_array[maint_count]&&dirty_array[maint_count]) begin
                                            maint_cmd_found=0;
                                            for(i=0;i<wb_buf_depth;i=i+1) begin
                                                if(!maint_cmd_found&&!wb_buf[i][wb_buf_width-1]) begin
                                                    wb_buf[i]<={1'b1,1'b0,{tag_array[maint_count],maint_count[line_idx_width-1:way_width],{offset_width{1'b0}}},cache_data[maint_count],1'b0};
                                                    maint_cmd_found=1;
                                                end
                                            end
                                            if(maint_cmd_found) begin
                                                wbb_clr<=0;
                                                dirty_array[maint_count]<=0;
                                                if(maint_count==num_lines-1) cache_clr<=1;
                                                else maint_count<=maint_count+1'b1;
                                            end
                                            maint_state<=scan;
                                        end
                                        else begin
                                            dirty_array[maint_count]<=0;
                                            if(maint_count==num_lines-1) cache_clr<=1;
                                            else maint_count<=maint_count+1'b1;
                                            maint_state<=scan;
                                        end
                                    end 
                                end
                            end
                            3'b001:begin 
                                for(i=0;i<num_lines;i=i+1) begin 
                                    valid_array[i]<=0;
                                    dirty_array[i]<=0;
                                end
                                maint_state<=done;
                            end
                            3'b011: begin 
                                if(maint_state==scan&&mem_buf_empty&&wb_buf_empty) begin
                                    maint_state<=waitt; 
                                    if(maint_tag==tag_array[num_ways*maint_idx]&&valid_array[num_ways*maint_idx]&&dirty_array[num_ways*maint_idx]) begin 
                                        dirty_array[num_ways*maint_idx]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx]<=1;
                                        end  
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+1]&&valid_array[num_ways*maint_idx+1]&&dirty_array[num_ways*maint_idx+1]) begin
                                        dirty_array[num_ways*maint_idx+1]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+1]<=1;
                                        end
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+2]&&valid_array[num_ways*maint_idx+2]&&dirty_array[num_ways*maint_idx+2]) begin
                                        dirty_array[num_ways*maint_idx+2]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+2]<=1;
                                        end
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+3]&&valid_array[num_ways*maint_idx+3]&&dirty_array[num_ways*maint_idx+3]) begin
                                        dirty_array[num_ways*maint_idx+3]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+3]<=1;
                                        end
                                    end
                                    else begin 
                                        maint_state<=done;
                                    end
                                end
                            end
                            3'b100 : begin
                                if(valid_array[num_ways*maint_idx] && maint_tag==tag_array[num_ways*maint_idx]) begin
                                    valid_array[num_ways*maint_idx]<=0;
                                    dirty_array[num_ways*maint_idx]<=0;
                                end
                                else if(valid_array[num_ways*maint_idx+1] && maint_tag==tag_array[num_ways*maint_idx+1]) begin
                                    valid_array[num_ways*maint_idx+1]<=0;
                                    dirty_array[num_ways*maint_idx+1]<=0;
                                end
                                else if(valid_array[num_ways*maint_idx+2] && maint_tag==tag_array[num_ways*maint_idx+2]) begin
                                    valid_array[num_ways*maint_idx+2]<=0;
                                    dirty_array[num_ways*maint_idx+2]<=0;
                                end
                                else if(valid_array[num_ways*maint_idx+3] && maint_tag==tag_array[num_ways*maint_idx+3]) begin
                                    valid_array[num_ways*maint_idx+3]<=0;
                                    dirty_array[num_ways*maint_idx+3]<=0;
                                end
                                maint_state<=done;
                            end 
                            3'b010: begin 
                                 if(cache_clr&&mem_buf_empty&&wb_buf_empty) begin
                                    maint_state<=done;
                                    maint_count<=0;
                                end
                                else if(maint_state==scan) begin //mem req
                                    maint_state <= (wbb_clr && mem_clr && !cache_clr && wb_buf_empty && read_miss_pending) ? scan : waitt;
                                    if(!wbb_clr||cache_clr||!wb_buf_empty) begin  
                                        if (mem_buf[0][mem_buf_width-1]&& !mem_buf[0][mem_buf_width-2]) begin
                                            mem_buf[0][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd0;
                                            mem_cmd_addr<=mem_buf[0][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[0][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[0][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[1][mem_buf_width-1] &&!mem_buf[1][mem_buf_width-2]) begin
                                            mem_buf[1][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd1;
                                            mem_cmd_addr<=mem_buf[1][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[1][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[1][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[2][mem_buf_width-1]&& !mem_buf[2][mem_buf_width-2]) begin
                                            mem_buf[2][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd2;
                                            mem_cmd_addr<=mem_buf[2][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[2][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[2][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[3][mem_buf_width-1] && !mem_buf[3][mem_buf_width-2]) begin
                                            mem_buf[3][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd3;
                                            mem_cmd_addr<=mem_buf[3][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[3][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[3][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[4][mem_buf_width-1] &&!mem_buf[4][mem_buf_width-2]) begin
                                            mem_buf[4][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd4;
                                            mem_cmd_addr<=mem_buf[4][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[4][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[4][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[5][mem_buf_width-1] &&!mem_buf[5][mem_buf_width-2]) begin
                                            mem_buf[5][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd5;
                                            mem_cmd_addr<=mem_buf[5][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[5][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[5][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[6][mem_buf_width-1] &&!mem_buf[6][mem_buf_width-2]) begin
                                            mem_buf[6][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd6;
                                            mem_cmd_addr<=mem_buf[6][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[6][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[6][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[7][mem_buf_width-1] &&!mem_buf[7][mem_buf_width-2]) begin
                                            mem_buf[7][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd7;
                                            mem_cmd_addr<=mem_buf[7][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[7][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[7][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[8][mem_buf_width-1] &&!mem_buf[8][mem_buf_width-2]) begin
                                            mem_buf[8][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd8;
                                            mem_cmd_addr<=mem_buf[8][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[8][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[8][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[9][mem_buf_width-1] &&!mem_buf[9][mem_buf_width-2]) begin
                                            mem_buf[9][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd9;
                                            mem_cmd_addr<=mem_buf[9][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[9][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[9][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[10][mem_buf_width-1] &&!mem_buf[10][mem_buf_width-2]) begin
                                            mem_buf[10][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd10;
                                            mem_cmd_addr<=mem_buf[10][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[10][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[10][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[11][mem_buf_width-1] &&!mem_buf[11][mem_buf_width-2]) begin
                                            mem_buf[11][mem_buf_width-2]<=1;
                                            mem_cmd_valid<=1;
                                            mem_cmd_id<=4'd11;
                                            mem_cmd_addr<=mem_buf[11][mem_addr_msb:mem_addr_lsb];
                                            mem_req_write<=mem_buf[11][mem_buf_width-3];
                                            mem_req_wdata<=wb_buf[mem_buf[11][wb_ind_width-1:0]][line_width:1];
                                        end
                                        else if (mem_buf[12][mem_buf_width-1] &&!mem_buf[12][mem_buf_width-2]) begin
                                            mem_buf[12][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd12;                                    
                                            mem_cmd_addr<=mem_buf[12][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[12][mem_buf_width-3];                                   
                                            mem_req_wdata<=wb_buf[mem_buf[12][wb_ind_width-1:0]][line_width:1];      
                                        end
                                        else if (mem_buf[13][mem_buf_width-1] &&!mem_buf[13][mem_buf_width-2]) begin
                                            mem_buf[13][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd13;                                    
                                            mem_cmd_addr<=mem_buf[13][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[13][mem_buf_width-3];                                   
                                            mem_req_wdata<=wb_buf[mem_buf[13][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[14][mem_buf_width-1] &&!mem_buf[14][mem_buf_width-2]) begin
                                            mem_buf[14][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd14;                                    
                                            mem_cmd_addr<=mem_buf[14][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[14][mem_buf_width-3];                                  
                                            mem_req_wdata<=wb_buf[mem_buf[14][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else if (mem_buf[15][mem_buf_width-1] &&!mem_buf[15][mem_buf_width-2]) begin
                                            mem_buf[15][mem_buf_width-2]<=1;                      
                                            mem_cmd_valid<=1;                                    
                                            mem_cmd_id<=4'd15;                                    
                                            mem_cmd_addr<=mem_buf[15][mem_addr_msb:mem_addr_lsb];                      
                                            mem_req_write<=mem_buf[15][mem_buf_width-3];                                   
                                            mem_req_wdata<=wb_buf[mem_buf[15][wb_ind_width-1:0]][line_width:1]; 
                                        end
                                        else begin 
                                            mem_clr<=1;
                                            maint_state<=scan;
                                            wbb_clr<=1;
                                        end
                                    end
                                    else if(wbb_clr&&mem_clr&&!cache_clr&&!read_miss_pending) begin //clearing cache
                                        if(valid_array[maint_count]&&dirty_array[maint_count]) begin
                                            maint_cmd_found=0;
                                            for(i=0;i<wb_buf_depth;i=i+1) begin
                                                if(!maint_cmd_found&&!wb_buf[i][wb_buf_width-1]) begin
                                                    wb_buf[i]<={1'b1,1'b0,{tag_array[maint_count],maint_count[line_idx_width-1:way_width],{offset_width{1'b0}}},cache_data[maint_count],1'b0};
                                                    maint_cmd_found=1;
                                                end
                                            end
                                            if(maint_cmd_found) begin
                                                wbb_clr<=0;
                                                dirty_array[maint_count]<=0;
                                                if(maint_count==num_lines-1) begin
                                                    cache_clr<=1;
                                                    for(i=0;i<num_lines;i=i+1)
                                                        valid_array[i]<=0;
                                                end
                                                else maint_count<=maint_count+1'b1;
                                            end
                                            maint_state<=scan;
                                        end
                                        else begin
                                            dirty_array[maint_count]<=0;
                                            if(maint_count==num_lines-1) begin
                                                cache_clr<=1;
                                                for(i=0;i<num_lines;i=i+1)
                                                    valid_array[i]<=0;
                                            end
                                            if(maint_count!=num_lines-1) maint_count<=maint_count+1'b1;
                                            maint_state<=scan;
                                        end
                                    end
                                end
                            end 
                            3'b101:begin 
                                if(maint_state==scan&&mem_buf_empty&&wb_buf_empty) begin 
                                    maint_state<=waitt; 
                                    if(maint_tag==tag_array[num_ways*maint_idx]&&valid_array[num_ways*maint_idx]&&dirty_array[num_ways*maint_idx]) begin 
                                        dirty_array[num_ways*maint_idx]<=0;
                                        valid_array[num_ways*maint_idx]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx]<=1;
                                            valid_array[num_ways*maint_idx]<=1;
                                        end  
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+1]&&valid_array[num_ways*maint_idx+1]&&dirty_array[num_ways*maint_idx+1]) begin
                                        dirty_array[num_ways*maint_idx+1]<=0;
                                        valid_array[num_ways*maint_idx+1]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+1], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+1]<=1;
                                            valid_array[num_ways*maint_idx+1]<=1;
                                        end
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+2]&&valid_array[num_ways*maint_idx+2]&&dirty_array[num_ways*maint_idx+2]) begin
                                        dirty_array[num_ways*maint_idx+2]<=0;
                                        valid_array[num_ways*maint_idx+2]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+2], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+2]<=1;
                                            valid_array[num_ways*maint_idx+2]<=1;
                                        end
                                    end
                                    else if(maint_tag==tag_array[num_ways*maint_idx+3]&&valid_array[num_ways*maint_idx+3]&&dirty_array[num_ways*maint_idx+3]) begin
                                        dirty_array[num_ways*maint_idx+3]<=0;
                                        valid_array[num_ways*maint_idx+3]<=0;
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd0;
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd1;
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd2;
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd3;
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd4;
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd5;
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd6;
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd7;
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd8;
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd9;
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd10;
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd11;
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd12;
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd13;
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd14;
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {maint_tag, maint_idx, {offset_width{1'b0}}}, cache_data[num_ways*maint_idx+3], 1'b0};
                                            maint_wb_idx <= 4'd15;
                                        end
                                        else begin
                                            maint_state<=scan;
                                            dirty_array[num_ways*maint_idx+3]<=1;
                                            valid_array[num_ways*maint_idx+3]<=1;
                                        end
                                    end
                                    else if(valid_array[num_ways*maint_idx] && maint_tag==tag_array[num_ways*maint_idx] && !dirty_array[num_ways*maint_idx]) begin
                                        valid_array[num_ways*maint_idx]<=0;
                                        dirty_array[num_ways*maint_idx]<=0;
                                        maint_state<=done;
                                    end
                                    else if(valid_array[num_ways*maint_idx+1] && maint_tag==tag_array[num_ways*maint_idx+1] && !dirty_array[num_ways*maint_idx+1]) begin
                                        valid_array[num_ways*maint_idx+1]<=0;
                                        dirty_array[num_ways*maint_idx+1]<=0;
                                        maint_state<=done;
                                    end
                                    else if(valid_array[num_ways*maint_idx+2] && maint_tag==tag_array[num_ways*maint_idx+2] && !dirty_array[num_ways*maint_idx+2]) begin
                                        valid_array[num_ways*maint_idx+2]<=0;
                                        dirty_array[num_ways*maint_idx+2]<=0;
                                        maint_state<=done;
                                    end
                                    else if(valid_array[num_ways*maint_idx+3] && maint_tag==tag_array[num_ways*maint_idx+3] && !dirty_array[num_ways*maint_idx+3]) begin
                                        valid_array[num_ways*maint_idx+3]<=0;
                                        dirty_array[num_ways*maint_idx+3]<=0;
                                        maint_state<=done;
                                    end
                                    else begin
                                        maint_state<=done;
                                    end
                                end   
                            end 
                            3'b110:begin
                                if(mem_buf_empty&&wb_buf_empty) begin
                                    maint_state<=done;
                                end 
                                else if(maint_state==scan) begin //mem req
                                    maint_state<=waitt;
                                    if (mem_buf[0][mem_buf_width-1]&& !mem_buf[0][mem_buf_width-2]) begin
                                        mem_buf[0][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd0;
                                        mem_cmd_addr<=mem_buf[0][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[0][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[0][wb_ind_width-1:0]][line_width:1]; 
                                    end
                                    else if (mem_buf[1][mem_buf_width-1]&& !mem_buf[1][mem_buf_width-2]) begin
                                        mem_buf[1][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd1;
                                        mem_cmd_addr<=mem_buf[1][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[1][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[1][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[2][mem_buf_width-1]&& !mem_buf[2][mem_buf_width-2]) begin
                                        mem_buf[2][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd2;
                                        mem_cmd_addr<=mem_buf[2][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[2][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[2][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[3][mem_buf_width-1]&& !mem_buf[3][mem_buf_width-2]) begin
                                        mem_buf[3][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd3;
                                        mem_cmd_addr<=mem_buf[3][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[3][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[3][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[4][mem_buf_width-1]&& !mem_buf[4][mem_buf_width-2]) begin
                                        mem_buf[4][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd4;
                                        mem_cmd_addr<=mem_buf[4][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[4][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[4][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[5][mem_buf_width-1]&& !mem_buf[5][mem_buf_width-2]) begin
                                        mem_buf[5][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd5;
                                        mem_cmd_addr<=mem_buf[5][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[5][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[5][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[6][mem_buf_width-1]&& !mem_buf[6][mem_buf_width-2]) begin
                                        mem_buf[6][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd6;
                                        mem_cmd_addr<=mem_buf[6][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[6][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[6][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[7][mem_buf_width-1] && !mem_buf[7][mem_buf_width-2]) begin
                                        mem_buf[7][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd7;
                                        mem_cmd_addr<=mem_buf[7][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[7][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[7][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[8][mem_buf_width-1]&& !mem_buf[8][mem_buf_width-2]) begin
                                        mem_buf[8][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd8;
                                        mem_cmd_addr<=mem_buf[8][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[8][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[8][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[9][mem_buf_width-1]&& !mem_buf[9][mem_buf_width-2]) begin
                                        mem_buf[9][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd9;
                                        mem_cmd_addr<=mem_buf[9][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[9][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[9][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[10][mem_buf_width-1]&& !mem_buf[10][mem_buf_width-2]) begin
                                        mem_buf[10][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd10;
                                        mem_cmd_addr<=mem_buf[10][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[10][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[10][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[11][mem_buf_width-1]&& !mem_buf[11][mem_buf_width-2]) begin
                                        mem_buf[11][mem_buf_width-2]<=1;
                                        mem_cmd_valid<=1;
                                        mem_cmd_id<=4'd11;
                                        mem_cmd_addr<=mem_buf[11][mem_addr_msb:mem_addr_lsb];
                                        mem_req_write<=mem_buf[11][mem_buf_width-3];
                                        mem_req_wdata<=wb_buf[mem_buf[11][wb_ind_width-1:0]][line_width:1];
                                    end
                                    else if (mem_buf[12][mem_buf_width-1]&& !mem_buf[12][mem_buf_width-2]) begin
                                        mem_buf[12][mem_buf_width-2]<=1;                      
                                        mem_cmd_valid<=1;                                    
                                        mem_cmd_id<=4'd12;                                    
                                        mem_cmd_addr<=mem_buf[12][mem_addr_msb:mem_addr_lsb];                      
                                        mem_req_write<=mem_buf[12][mem_buf_width-3];                                    
                                        mem_req_wdata<=wb_buf[mem_buf[12][wb_ind_width-1:0]][line_width:1];      
                                    end
                                    else if (mem_buf[13][mem_buf_width-1]&& !mem_buf[13][mem_buf_width-2]) begin
                                        mem_buf[13][mem_buf_width-2]<=1;                      
                                        mem_cmd_valid<=1;                                    
                                        mem_cmd_id<=4'd13;                                    
                                        mem_cmd_addr<=mem_buf[13][mem_addr_msb:mem_addr_lsb];                      
                                        mem_req_write<=mem_buf[13][mem_buf_width-3];                                    
                                        mem_req_wdata<=wb_buf[mem_buf[13][wb_ind_width-1:0]][line_width:1]; 
                                    end
                                    else if (mem_buf[14][mem_buf_width-1]&& !mem_buf[14][mem_buf_width-2]) begin
                                        mem_buf[14][mem_buf_width-2]<=1;                      
                                        mem_cmd_valid<=1;                                    
                                        mem_cmd_id<=4'd14;                                    
                                        mem_cmd_addr<=mem_buf[14][mem_addr_msb:mem_addr_lsb];                      
                                        mem_req_write<=mem_buf[14][mem_buf_width-3];                                   
                                        mem_req_wdata<=wb_buf[mem_buf[14][wb_ind_width-1:0]][line_width:1]; 
                                    end
                                    else if (mem_buf[15][mem_buf_width-1]&& !mem_buf[15][mem_buf_width-2]) begin
                                        mem_buf[15][mem_buf_width-2]<=1;                      
                                        mem_cmd_valid<=1;                                    
                                        mem_cmd_id<=4'd15;                                    
                                        mem_cmd_addr<=mem_buf[15][mem_addr_msb:mem_addr_lsb];                      
                                        mem_req_write<=mem_buf[15][mem_buf_width-3];                                  
                                        mem_req_wdata<=wb_buf[mem_buf[15][wb_ind_width-1:0]][line_width:1]; 
                                    end
                                    else begin 
                                        maint_state<=scan;
                                    end   
                                end
                            end
                            default : maint_state<=done;
                        endcase
                        if((maint_op==3'b011||maint_op==3'b101)&&(maint_state==waitt||maint_state==scan))begin
                            maint_cmd_found=0;
                            for(i=0;i<mem_buf_depth;i=i+1) begin
                                if(!maint_cmd_found&&mem_buf[i][mem_buf_width-1]&&!mem_buf[i][mem_buf_width-2]&&(!read_miss_pending||!mem_buf[i][mem_buf_width-3])) begin
                                    mem_buf[i][mem_buf_width-2]<=1;
                                    mem_cmd_valid<=1;
                                    mem_cmd_id<=i;
                                    mem_cmd_addr<=mem_buf[i][mem_addr_msb:mem_addr_lsb];
                                    mem_req_write<=mem_buf[i][mem_buf_width-3];
                                    mem_req_wdata<=mem_buf[i][mem_buf_width-3]?wb_buf[mem_buf[i][wb_ind_width-1:0]][line_width:1]:{line_width{1'b0}};
                                    maint_cmd_found=1;
                                end
                            end
                        end 
                    end
                end
            end 
            else begin
                if(cpu_req_valid&&cpu_req_ready) begin //cpu req block
                    if(cpu_req_write) begin //write in mem operation ie store
                        if(valid_array[num_ways*req_idx]&&tag_array[num_ways*req_idx]==req_tag)begin 
                            dirty_array[num_ways*req_idx]<=1;
                            cache_data[num_ways*req_idx]<=cpu_req_wdata;
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b1,1'b1,plru_bits[req_idx][0]};
                        end
                        else if(valid_array[num_ways*req_idx+1]&&tag_array[num_ways*req_idx+1]==req_tag)begin  
                            dirty_array[num_ways*req_idx+1]<=1;
                            cache_data[num_ways*req_idx+1]<=cpu_req_wdata;
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b1,1'b0,plru_bits[req_idx][0]};
                        end
                        else if(valid_array[num_ways*req_idx+2]&&tag_array[num_ways*req_idx+2]==req_tag)begin  
                            dirty_array[num_ways*req_idx+2]<=1;
                            cache_data[num_ways*req_idx+2]<=cpu_req_wdata;
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b1};
                        end
                        else if(valid_array[num_ways*req_idx+3]&&tag_array[num_ways*req_idx+3]==req_tag)begin  
                            dirty_array[num_ways*req_idx+3]<=1;
                            cache_data[num_ways*req_idx+3]<=cpu_req_wdata;
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b0};
                        end
                        else begin //cache miss     
                            if(!valid_array[num_ways*req_idx] || (valid_array[num_ways*req_idx] && valid_array[num_ways*req_idx+1] && valid_array[num_ways*req_idx+2] && valid_array[num_ways*req_idx+3] && (plru_bits[req_idx]==3'b000||plru_bits[req_idx]==3'b001))) begin //way 0
                                if(!(dirty_array[num_ways*req_idx]&&valid_array[num_ways*req_idx]&&wb_buf_full)) begin
                                    if(dirty_array[num_ways*req_idx]&&valid_array[num_ways*req_idx])begin //write buffer 
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx], 1'b0};
                                        end
                                        else begin//wb_buf full
                                
                                        end
                                    end 
                                    valid_array[num_ways*req_idx]<=1;
                                    tag_array[num_ways*req_idx]<=req_tag;
                                    cache_data[num_ways*req_idx]<=cpu_req_wdata;
                                    plru_bits[req_idx]<={1'b1,1'b1,plru_bits[req_idx][0]};
                                    dirty_array[num_ways*req_idx]<=1;
                                    cpu_resp_valid<=1'b1;
                                    cpu_resp_id<=cpu_req_id;
                                    cpu_resp_error<=1'b0;
                                end
                            end
                            else if((valid_array[num_ways*req_idx]&&!valid_array[num_ways*req_idx+1]) || (valid_array[num_ways*req_idx] && valid_array[num_ways*req_idx+1] && valid_array[num_ways*req_idx+2] && valid_array[num_ways*req_idx+3] && (plru_bits[req_idx]==3'b010||plru_bits[req_idx]==3'b011))) begin//way 1
                                if(!(dirty_array[num_ways*req_idx+1]&&valid_array[num_ways*req_idx+1]&&wb_buf_full)) begin
                                    dirty_array[num_ways*req_idx+1]<=1;
                                    valid_array[num_ways*req_idx+1]<=1;
                                    tag_array[num_ways*req_idx+1]<=req_tag;
                                    if(dirty_array[num_ways*req_idx+1]&&valid_array[num_ways*req_idx+1])begin //write buffer 
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+1], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+1], 1'b0};
                                        end
                                        else begin//wb_buf full
                                
                                        end
                                    end 
                                    cache_data[num_ways*req_idx+1]<=cpu_req_wdata;
                                    plru_bits[req_idx]<={1'b1,1'b0,plru_bits[req_idx][0]};
                                    cpu_resp_valid<=1'b1;
                                    cpu_resp_id<=cpu_req_id;
                                    cpu_resp_error<=1'b0;
                                end
                            end
                            else if((valid_array[num_ways*req_idx]&&valid_array[num_ways*req_idx+1]&&!valid_array[num_ways*req_idx+2]) || (valid_array[num_ways*req_idx] && valid_array[num_ways*req_idx+1] && valid_array[num_ways*req_idx+2] && valid_array[num_ways*req_idx+3] && (plru_bits[req_idx]==3'b100||plru_bits[req_idx]==3'b110))) begin//way 2
                                if(!(dirty_array[num_ways*req_idx+2]&&valid_array[num_ways*req_idx+2]&&wb_buf_full)) begin
                                    dirty_array[num_ways*req_idx+2]<=1;
                                    valid_array[num_ways*req_idx+2]<=1;
                                    tag_array[num_ways*req_idx+2]<=req_tag;
                                    if(dirty_array[num_ways*req_idx+2]&&valid_array[num_ways*req_idx+2])begin //write buffer 
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+2], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+2], 1'b0};
                                        end
                                        else begin//wb_buf full
                                
                                        end
                                    end 
                                    cache_data[num_ways*req_idx+2]<=cpu_req_wdata; 
                                    plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b1};
                                    cpu_resp_valid<=1'b1;
                                    cpu_resp_id<=cpu_req_id;
                                    cpu_resp_error<=1'b0;
                                end
                            end
                            else begin //way 3
                                if(!(dirty_array[num_ways*req_idx+3]&&valid_array[num_ways*req_idx+3]&&wb_buf_full)) begin
                                    dirty_array[num_ways*req_idx+3]<=1;
                                    valid_array[num_ways*req_idx+3]<=1;
                                    tag_array[num_ways*req_idx+3]<=req_tag;
                                    if(dirty_array[num_ways*req_idx+3]&&valid_array[num_ways*req_idx+3])begin //write buffer 
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*req_idx+3], req_idx, {offset_width{1'b0}}}, cache_data[num_ways*req_idx+3], 1'b0};
                                        end
                                        else begin//wb_buf full
                                
                                        end
                                    end 
                                    cache_data[num_ways*req_idx+3]<=cpu_req_wdata;
                                    plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b0};
                                    cpu_resp_valid<=1'b1;
                                    cpu_resp_id<=cpu_req_id;
                                    cpu_resp_error<=1'b0;
                                end
                            end 
                        end  
                    end
                    else begin //read operation ie load
                        if(valid_array[num_ways*req_idx]&&tag_array[num_ways*req_idx]==req_tag)begin 
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_rdata<=cache_data[num_ways*req_idx];
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b1,1'b1,plru_bits[req_idx][0]};
                        end
                        else if(valid_array[num_ways*req_idx+1]&&tag_array[num_ways*req_idx+1]==req_tag)begin 
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_rdata<=cache_data[num_ways*req_idx+1];
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b1,1'b0,plru_bits[req_idx][0]};
                        end
                        else if(valid_array[num_ways*req_idx+2]&&tag_array[num_ways*req_idx+2]==req_tag)begin 
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_rdata<=cache_data[num_ways*req_idx+2];
                            cpu_resp_error<=0; 
                            plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b1};
                        end
                        else if(valid_array[num_ways*req_idx+3]&&tag_array[num_ways*req_idx+3]==req_tag)begin 
                            cpu_resp_valid<=1;
                            cpu_resp_id<=cpu_req_id;
                            cpu_resp_rdata<=cache_data[num_ways*req_idx+3];
                            cpu_resp_error<=0;
                            plru_bits[req_idx]<={1'b0,plru_bits[req_idx][1],1'b0};
                        end
                        else begin //cache miss
                            if (!mem_buf[0][mem_buf_width-1]) begin
                                mem_buf[0] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[1][mem_buf_width-1]) begin
                                mem_buf[1] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[2][mem_buf_width-1]) begin
                                mem_buf[2] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[3][mem_buf_width-1]) begin
                                mem_buf[3] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[4][mem_buf_width-1]) begin
                                mem_buf[4] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[5][mem_buf_width-1]) begin
                                mem_buf[5] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[6][mem_buf_width-1]) begin
                                mem_buf[6] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[7][mem_buf_width-1]) begin
                                mem_buf[7] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[8][mem_buf_width-1]) begin
                                mem_buf[8] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[9][mem_buf_width-1]) begin
                                mem_buf[9] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[10][mem_buf_width-1]) begin
                                mem_buf[10] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[11][mem_buf_width-1]) begin
                                mem_buf[11] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[12][mem_buf_width-1]) begin
                                mem_buf[12] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[13][mem_buf_width-1]) begin
                                mem_buf[13] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[14][mem_buf_width-1]) begin
                                mem_buf[14] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else if (!mem_buf[15][mem_buf_width-1]) begin
                                mem_buf[15] <= {1'b1, 1'b0, 1'b0, cpu_req_addr, cpu_req_id, 4'd0};
                                mem_buf_allocated=1;
                            end
                            else begin
                                // mem_buf full
                            end 
                        end
                    end   
                end 
                                //mem cmd code
                if (mem_buf[0][mem_buf_width-1]&&!mem_buf[0][mem_buf_width-2]) begin
                    mem_buf[0][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=0;
                    mem_cmd_addr<=mem_buf[0][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[0][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[0][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[1][mem_buf_width-1]&&!mem_buf[1][mem_buf_width-2]) begin
                    mem_buf[1][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd1;
                    mem_cmd_addr<=mem_buf[1][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[1][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[1][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[2][mem_buf_width-1] &&!mem_buf[2][mem_buf_width-2]) begin
                    mem_buf[2][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd2;
                    mem_cmd_addr<=mem_buf[2][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[2][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[2][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[3][mem_buf_width-1]&&!mem_buf[3][mem_buf_width-2]) begin
                    mem_buf[3][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd3;
                    mem_cmd_addr<=mem_buf[3][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[3][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[3][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[4][mem_buf_width-1]&&!mem_buf[4][mem_buf_width-2]) begin
                    mem_buf[4][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd4;
                    mem_cmd_addr<=mem_buf[4][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[4][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[4][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[5][mem_buf_width-1] &&!mem_buf[5][mem_buf_width-2]) begin
                    mem_buf[5][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd5;
                    mem_cmd_addr<=mem_buf[5][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[5][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[5][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[6][mem_buf_width-1]&& !mem_buf[6][mem_buf_width-2]) begin
                    mem_buf[6][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd6;
                    mem_cmd_addr<=mem_buf[6][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[6][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[6][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[7][mem_buf_width-1]&& !mem_buf[7][mem_buf_width-2]) begin
                    mem_buf[7][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd7;
                    mem_cmd_addr<=mem_buf[7][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[7][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[7][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[8][mem_buf_width-1]&& !mem_buf[8][mem_buf_width-2]) begin
                    mem_buf[8][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd8;
                    mem_cmd_addr<=mem_buf[8][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[8][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[8][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[9][mem_buf_width-1]&&!mem_buf[9][mem_buf_width-2]) begin
                    mem_buf[9][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd9;
                    mem_cmd_addr<=mem_buf[9][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[9][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[9][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[10][mem_buf_width-1]&&!mem_buf[10][mem_buf_width-2]) begin
                    mem_buf[10][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd10;
                    mem_cmd_addr<=mem_buf[10][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[10][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[10][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[11][mem_buf_width-1]&&!mem_buf[11][mem_buf_width-2]) begin
                    mem_buf[11][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd11;
                    mem_cmd_addr<=mem_buf[11][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[11][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[11][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[12][mem_buf_width-1]&&!mem_buf[12][mem_buf_width-2]) begin
                    mem_buf[12][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd12;
                    mem_cmd_addr<=mem_buf[12][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[12][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[12][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[13][mem_buf_width-1]&& !mem_buf[13][mem_buf_width-2]) begin
                    mem_buf[13][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd13;
                    mem_cmd_addr<=mem_buf[13][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[13][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[13][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[14][mem_buf_width-1]&&!mem_buf[14][mem_buf_width-2]) begin
                    mem_buf[14][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd14;
                    mem_cmd_addr<=mem_buf[14][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[14][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[14][wb_ind_width-1:0]][line_width:1];
                end
                else if (mem_buf[15][mem_buf_width-1] &&!mem_buf[15][mem_buf_width-2]) begin
                    mem_buf[15][mem_buf_width-2]<=1;
                    mem_cmd_valid<=1;
                    mem_cmd_id<=4'd15;
                    mem_cmd_addr<=mem_buf[15][mem_addr_msb:mem_addr_lsb];
                    mem_req_write<=mem_buf[15][mem_buf_width-3];
                    mem_req_wdata<=wb_buf[mem_buf[15][wb_ind_width-1:0]][line_width:1];
                end 
            end
            if(mem_resp_valid) begin //mem resp block
                if(maint_op==3'b000||maint_op==3'b010) begin
                    if(maint_state==waitt) begin
                        maint_state<=scan;
                    end
                end
                else if(maint_op==3'b110) begin
                    if(maint_state==waitt) begin
                        maint_state<=scan;
                    end
                end
                else if(maint_state!=idle&&(maint_op==3'b011||maint_op==3'b101)) begin
                    if(mem_buf[mem_resp_id][mem_buf_width-1]&&mem_buf[mem_resp_id][mem_buf_width-2]&&mem_buf[mem_resp_id][mem_buf_width-3]&&mem_resp_error) begin
                        maint_resp_error<=1'b1;
                        maint_state<=done;
                    end
                    else if(maint_state==waitt&&mem_buf[mem_resp_id][mem_buf_width-1]&&mem_buf[mem_resp_id][mem_buf_width-2]&&mem_buf[mem_resp_id][mem_buf_width-3]&&mem_buf[mem_resp_id][wb_ind_width-1:0]==maint_wb_idx&&!mem_resp_error)
                        maint_state<=done;
                end 
                if (mem_buf[mem_resp_id][mem_buf_width-1]&&mem_buf[mem_resp_id][mem_buf_width-2])begin   
                    mem_buf[mem_resp_id][mem_buf_width-1]<=0;
                    if(!mem_buf[mem_resp_id][mem_buf_width-3])begin //read 
                        cpu_resp_valid<=1'b1;
                        cpu_resp_id<=mem_buf[mem_resp_id][wb_ind_width +: req_id_width];
                        cpu_resp_rdata<=mem_resp_rdata;
                        cpu_resp_error<=mem_resp_error; 
                        if(!mem_resp_error&&!mem_buf[mem_resp_id][0]&&!mem_resp_invalidated_now) begin
                            if(!valid_array[num_ways*mem_req_idx] || (valid_array[num_ways*mem_req_idx] && valid_array[num_ways*mem_req_idx+1] && valid_array[num_ways*mem_req_idx+2] && valid_array[num_ways*mem_req_idx+3] && (plru_bits[mem_req_idx]==3'b000||plru_bits[mem_req_idx]==3'b001))) begin //way 0
                                if(!(dirty_array[num_ways*mem_req_idx]&&valid_array[num_ways*mem_req_idx]&&wb_buf_full)) begin
                                    if(dirty_array[num_ways*mem_req_idx]&&valid_array[num_ways*mem_req_idx]&&!wb_buf_full)begin //write buffer
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx], 1'b0};
                                        end
                                    end
                                    valid_array[num_ways*mem_req_idx]<=1;
                                    tag_array[num_ways*mem_req_idx]<=mem_req_tag;
                                    cache_data[num_ways*mem_req_idx]<=mem_resp_rdata;
                                    plru_bits[mem_req_idx]<={1'b1,1'b1,plru_bits[mem_req_idx][0]};
                                    dirty_array[num_ways*mem_req_idx]<=0;
                                end
                            end
                            else if((valid_array[num_ways*mem_req_idx]&&!valid_array[num_ways*mem_req_idx+1]) || (valid_array[num_ways*mem_req_idx] && valid_array[num_ways*mem_req_idx+1] && valid_array[num_ways*mem_req_idx+2] && valid_array[num_ways*mem_req_idx+3] && (plru_bits[mem_req_idx]==3'b010||plru_bits[mem_req_idx]==3'b011))) begin//way 1
                                if(!(dirty_array[num_ways*mem_req_idx+1]&&valid_array[num_ways*mem_req_idx+1]&&wb_buf_full)) begin
                                    dirty_array[num_ways*mem_req_idx+1]<=0;
                                    valid_array[num_ways*mem_req_idx+1]<=1;
                                    tag_array[num_ways*mem_req_idx+1]<=mem_req_tag;
                                    if(dirty_array[num_ways*mem_req_idx+1]&&valid_array[num_ways*mem_req_idx+1]&&!wb_buf_full)begin //write buffer
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+1], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+1], 1'b0};
                                        end
                                    end
                                    cache_data[num_ways*mem_req_idx+1]<=mem_resp_rdata;
                                    plru_bits[mem_req_idx]<={1'b1,1'b0,plru_bits[mem_req_idx][0]};
                                    dirty_array[num_ways*mem_req_idx+1]<=0;
                                end
                            end
                            else if((valid_array[num_ways*mem_req_idx]&&valid_array[num_ways*mem_req_idx+1]&&!valid_array[num_ways*mem_req_idx+2]) || (valid_array[num_ways*mem_req_idx] && valid_array[num_ways*mem_req_idx+1] && valid_array[num_ways*mem_req_idx+2] && valid_array[num_ways*mem_req_idx+3] && (plru_bits[mem_req_idx]==3'b100||plru_bits[mem_req_idx]==3'b110))) begin//way 2
                                if(!(dirty_array[num_ways*mem_req_idx+2]&&valid_array[num_ways*mem_req_idx+2]&&wb_buf_full)) begin
                                    dirty_array[num_ways*mem_req_idx+2]<=0;
                                    valid_array[num_ways*mem_req_idx+2]<=1;
                                    tag_array[num_ways*mem_req_idx+2]<=mem_req_tag;
                                    if(dirty_array[num_ways*mem_req_idx+2]&&valid_array[num_ways*mem_req_idx+2]&&!wb_buf_full)begin //write buffer
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+2], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+2], 1'b0};
                                        end
                                    end
                                    cache_data[num_ways*mem_req_idx+2]<=mem_resp_rdata;
                                    plru_bits[mem_req_idx]<={1'b0,plru_bits[mem_req_idx][1],1'b1};
                                    dirty_array[num_ways*mem_req_idx+2]<=0;
                                end
                            end
                            else begin //way 3
                                if(!(dirty_array[num_ways*mem_req_idx+3]&&valid_array[num_ways*mem_req_idx+3]&&wb_buf_full)) begin
                                    dirty_array[num_ways*mem_req_idx+3]<=0;
                                    valid_array[num_ways*mem_req_idx+3]<=1;
                                    tag_array[num_ways*mem_req_idx+3]<=mem_req_tag;
                                    if(dirty_array[num_ways*mem_req_idx+3]&&valid_array[num_ways*mem_req_idx+3]&&!wb_buf_full)begin //write buffer
                                        if (!wb_buf[0][wb_buf_width-1]) begin
                                            wb_buf[0] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[1][wb_buf_width-1]) begin
                                            wb_buf[1] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[2][wb_buf_width-1]) begin
                                            wb_buf[2] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[3][wb_buf_width-1]) begin
                                            wb_buf[3] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[4][wb_buf_width-1]) begin
                                            wb_buf[4] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[5][wb_buf_width-1]) begin
                                            wb_buf[5] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[6][wb_buf_width-1]) begin
                                            wb_buf[6] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[7][wb_buf_width-1]) begin
                                            wb_buf[7] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[8][wb_buf_width-1]) begin
                                            wb_buf[8] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[9][wb_buf_width-1]) begin
                                            wb_buf[9] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[10][wb_buf_width-1]) begin
                                            wb_buf[10] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[11][wb_buf_width-1]) begin
                                            wb_buf[11] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[12][wb_buf_width-1]) begin
                                            wb_buf[12] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[13][wb_buf_width-1]) begin
                                            wb_buf[13] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[14][wb_buf_width-1]) begin
                                            wb_buf[14] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                        else if (!wb_buf[15][wb_buf_width-1]) begin
                                            wb_buf[15] <= {1'b1, 1'b0, {tag_array[num_ways*mem_req_idx+3], mem_req_idx, {offset_width{1'b0}}}, cache_data[num_ways*mem_req_idx+3], 1'b0};
                                        end
                                    end
                                    cache_data[num_ways*mem_req_idx+3]<=mem_resp_rdata;
                                    plru_bits[mem_req_idx]<={1'b0,plru_bits[mem_req_idx][1],1'b0};
                                    dirty_array[num_ways*mem_req_idx+3]<=0;
                                end
                            end
                        end
                    end
                    else begin // store operation, clear wb buffer
                        if(mem_resp_error) begin
                            wb_buf[mem_buf[mem_resp_id][wb_ind_width-1:0]][wb_buf_width-2]<=0;
                        end
                        else begin
                            wb_buf[mem_buf[mem_resp_id][wb_ind_width-1:0]][wb_buf_width-1]<=0;
                            wb_buf[mem_buf[mem_resp_id][wb_ind_width-1:0]][wb_buf_width-2]<=0;
                        end
                    end
                end
            end
            //wb buff to mem buff
            wb_transfer_done=0;
            for(i=0;i<wb_buf_depth;i=i+1) begin
                if(!wb_transfer_done&&!mem_buf_allocated&&wb_buf[i][wb_buf_width-1]&&!wb_buf[i][wb_buf_width-2])begin 
                    if (!mem_buf[0][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[0]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]}; 
                    end
                    else if (!mem_buf[1][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[1]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};   
                    end
                    else if (!mem_buf[2][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[2]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[3][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[3]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[4][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[4]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[5][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[5]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[6][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[6]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[7][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[7]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[8][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[8]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[9][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[9]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[10][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[10]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[11][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[11]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[12][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[12]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if(!mem_buf[13][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[13]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[14][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[14]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else if (!mem_buf[15][mem_buf_width-1]) begin
                        wb_buf[i][wb_buf_width-2]<=1;
                        wb_transfer_done=1;
                        mem_buf[15]<={1'b1,1'b0,1'b1,wb_buf[i][line_width+addr_width:line_width+1],{req_id_width{1'b0}},i[wb_ind_width-1:0]};
                    end
                    else begin 
                        wbb_clr<=1;
                    end
                end
            end      
        end
    end
endmodule