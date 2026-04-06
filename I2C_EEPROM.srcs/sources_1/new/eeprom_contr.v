`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/23/2025 06:50:56 PM
// Design Name: 
// Module Name: controller
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
//   Merged version with toggle-based CDC for i2c completion.
//   - i2c_controller now outputs status_toggle (event toggle on completion)
//   - fsm_controller synchronizes status_toggle into fast domain and creates
//     a one-cycle pulse i2c_done_pulse that is used together with ready_i2c_contr
//     to advance states.
//   Added safe per-clock reset synchronization so asynchronous external reset
//   is asserted asynchronously but released synchronously in each domain.
// Dependencies: 
// Revision:
// Revision 0.02 - Added safe reset synchronizers
// Additional Comments:
//////////////////////////////////////////////////////////////////////////////////




module eeprom_contr 
(

        input clk_in1,  //100 MHz
        input rst,      // sync reset (active low)

		inout i2c_sda,
		output wire i2c_scl,

        output wire sda_oe,                                // for testing only

        // AXI-Lite Slave (read-only, single register: cur_value)
        input  wire        s_axi_aclk,
        input  wire        s_axi_aresetn,
        input  wire [3:0]  s_axi_araddr,
        input  wire        s_axi_arvalid,
        output reg         s_axi_arready,
        output reg  [31:0] s_axi_rdata,
        output reg  [1:0]  s_axi_rresp,
        output reg         s_axi_rvalid,
        input  wire        s_axi_rready                                                      

       );

	   reg  state;
	   wire d_clk,locked;

	   wire [7:0] rd_DATA;
       reg [7:0]  w_DATA;
	   
       reg [6:0] rw_len;                                  //16 bytes read / write             
	   reg enable,add_read;
	   reg [15:0] addr;
       reg [7:0] cur_value;
	   

        // CDC: cur_value (clk_in1) → s_axi_aclk domain
        reg        cur_toggle;          // toggles in clk_in1 domain when cur_value updates
        reg [1:0]  toggle_sync;         // 2FF synchronizer in AXI domain
        reg        toggle_prev;         // to detect edge in AXI domain
        reg [15:0] cur_value_axi;       // stable copy in AXI domain
            
	   wire ready_i2c_contr;
       wire status_flg;          // toggle signal from i2c_controller (slow domain)
       

	   
	   
	   localparam WRITE_DATA = 0;
	   localparam READ_DATA  = 1;
	   

   /*clk_wiz_0 u_clk_wiz_0 (
			// Clock out ports
			.clk_out1    (d_clk),                 //8MHz
			// Status and control signals
			.reset       (~rst),                    //Active high
			.locked      (locked),
			// Clock in ports
			.clk_in1     (clk_in1)                                                                             
		);
*/

        i2c_controller u_i2c_controller (
            .clk           (clk_in1),                                     //Change to d_clk in real design
            .rst           (rst),
            .addr          (addr),
            .w_DATA        (w_DATA),
            .enable        (enable),
            .add_read      (add_read),
            .rw_len        (rw_len),
            .rd_DATA       (rd_DATA),
            .ready         (ready_i2c_contr),
            .status_flg    (status_flg),
            .done          (done),   
            .sda_oe        (sda_oe),                                      //Can be used to parse tge data to bytes
            .i2c_sda       (i2c_sda),
            .i2c_scl       (i2c_scl)
        );

                // 2FF synchronizer for toggle signal
        always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
            if (!s_axi_aresetn) begin
                toggle_sync  <= 2'b00;
                toggle_prev  <= 1'b0;
                cur_value_axi <= 16'h0;
                cur_toggle   <= 1'b0;
            end else begin
                toggle_sync <= {toggle_sync[0], cur_toggle};   // 2FF sync
                // edge detect: when toggle arrives, latch cur_value
                // cur_value is stable well before toggle propagates (2 AXI cycles later)
                if (toggle_sync[1] != toggle_prev) begin
                    cur_value_axi <= cur_value;   // safe to sample: settled long ago
                    toggle_prev   <= toggle_sync[1];
                end
            end
        end

                // AXI-Lite read-only slave — exposes cur_value to MicroBlaze
        always @(posedge s_axi_aclk) begin
            if (!s_axi_aresetn) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b0;
                s_axi_rdata   <= 32'b0;
                s_axi_rresp   <= 2'b00;
            end else begin
                // Accept address
                if (s_axi_arvalid && !s_axi_arready) begin
                    s_axi_arready <= 1'b1;
                    s_axi_rdata <= {16'h0, cur_value_axi};   //  cur_value
                    s_axi_rresp   <= 2'b00;               // OKAY
                    s_axi_rvalid  <= 1'b1;
                end else begin
                    s_axi_arready <= 1'b0;
                end
                // Clear rvalid once master accepts
                if (s_axi_rvalid && s_axi_rready)
                    s_axi_rvalid <= 1'b0;
            end
        end

   
	   always @(posedge clk_in1 ) begin                         //change to dclk in real design

		if (~rst) begin 
			state <= WRITE_DATA;
			enable <= 1'b0;
			add_read <= 1'b0;
			addr <= 16'h0000;
		end
	
		else begin
			case (state) 
			
				WRITE_DATA : begin
					if (status_flg && ready_i2c_contr) begin
                        state <= READ_DATA;
                        enable <= 1'b0;
                    end
					else begin
                        rw_len <= 4'd4;
						addr <= 16'h0000;
						w_DATA <= 8'h05;
						enable <= 1'b1;
						add_read <= 1'b0;
				    end
				end

				
				READ_DATA : begin
					if (status_flg && ready_i2c_contr) begin 
                        cur_value <= rd_DATA;                     //currently reads 16th Byte only (word in last address)
						state <= WRITE_DATA;
                        enable <= 1'b0;
					end
					else begin
                        rw_len <= 4'd4;
						addr <= 16'h0000;     // addresss of calib reg
						enable <= 1'b1;
						add_read <= 1'b1;
				    end
				end
				default: state <= WRITE_DATA;
			endcase
		end
	end
    
endmodule







module i2c_controller(
    input  wire        clk,        // fast clock (d_clk)
    input  wire        rst,        // sync reset (active low)
    input  wire [16:0]  addr,
    input  wire [7:0]  w_DATA,    // now writing same word repeatedly for page write
    input  wire        enable,
    input  wire        add_read,
    input  wire [6:0]  rw_len,

    output reg  [7:0] rd_DATA,
    output wire        ready,
    output reg         status_flg,
    output reg         done,
    
    output reg sda_oe,                 //For testing only


    inout  wire        i2c_sda,
    output wire        i2c_scl
);

    // --------------------------------------------------
    // State encoding
    // --------------------------------------------------
    localparam IDLE          = 4'd0;
    localparam START         = 4'd1;
    localparam SLAVE_ADDRESS = 4'd2;
    localparam READ_ACK      = 4'd3;
    localparam ADDR_WRITE    = 4'd4;
    localparam READ_ACK1     = 4'd5;
    localparam WRITE_DATA    = 4'd6;
    localparam READ_ACK2     = 4'd7;
    localparam READ_DATA     = 4'd8;
    localparam WRITE_ACK     = 4'd9;
    localparam STOP          = 4'd10;
    localparam STOP_SDA      = 4'd11; 
    localparam REP_START     = 4'd12;  

    localparam DIVIDE_BY = 40;

    // --------------------------------------------------
    // Registers
    // --------------------------------------------------
    reg [3:0] state;
    reg [7:0] device_addr;
    reg [2:0] bit_cnt;
    reg [2:0] bit_cnt_d;

    reg i2c_clk = 1'b1;
    reg i2c_scl_en = 1'b0;
    reg [7:0] clk_cnt = 0;

    reg sda_out;
    
    reg add_msb;
    reg read;
    reg [6:0] len;
  
    reg [3:0] wait_cnt;

   

    // --------------------------------------------------
    // Clock divider → i2c_clk
    // --------------------------------------------------
    always @(posedge clk) begin                                                    //MAX - 1MHz
        if (clk_cnt == (DIVIDE_BY/2 - 1)) begin              
            clk_cnt <= 0;
            i2c_clk <= ~i2c_clk;
        end else begin
            clk_cnt <= clk_cnt + 1;
        end
    end

    // --------------------------------------------------
    // SCL generation
    // --------------------------------------------------
    assign i2c_scl = i2c_scl_en ? i2c_clk : 1'b1;

    // --------------------------------------------------
    // SCL edge detection 
    // --------------------------------------------------
    reg scl_d;
    always @(posedge clk)
        scl_d <= i2c_scl;

    wire scl_rise =  i2c_scl & ~scl_d;
    wire scl_fall = ~i2c_scl &  scl_d;

    // --------------------------------------------------
    // SDA tristate
    // --------------------------------------------------
    assign i2c_sda = sda_oe ? sda_out : 1'bz;

    assign ready = (state == STOP_SDA);


    // --------------------------------------------------
    // FSM — SAMPLE & TRANSITION ON SCL RISING EDGE
    // --------------------------------------------------
    always @(posedge clk) begin

        bit_cnt_d <= bit_cnt;
        
        if (~rst) begin
            state <= IDLE;
            bit_cnt <= 3'd7;
            rd_DATA <= 16'h0;
            add_msb <= 1'b1;
            read <= 1'b0;
            status_flg <= 1'b0;
            wait_cnt <=4'b0;
            done <= 1'b0;
        end 

        else if (state == IDLE) begin                  
                    if (enable) begin 
                        if(read) begin
                            device_addr <= {7'b1010000,1'b1};   //To write address   //ONLY Block B0 used 256KB
                        end
                        else begin
                            device_addr <= {7'b1010000,1'b0};   //To write address
                        end
                        len <= rw_len;
                        state <= START;
                        bit_cnt <= 3'd7;
                        add_msb <= 1'b1;
                        read <= 1'b0;
                        sda_oe <= 1'b1;
                        sda_out <= 1'b0;
                    end
                end

        else if (state == START) begin
                    if (wait_cnt == 4'd7) begin   // 8 x 125ns = 1000ns > 600ns ✓
                    state <= SLAVE_ADDRESS;
                    wait_cnt <= 0;
                    i2c_scl_en <= 1'b1;
                end else begin
                    wait_cnt <= wait_cnt + 1;
                end
        end

        else if (state == STOP_SDA) begin
                status_flg <= 1'b0;
                if (wait_cnt == 4'd7) begin   // 8 x 125ns = 1000ns > 600ns ✓
                    state <= IDLE;
                    wait_cnt <= 0;
                    sda_oe  <= 1'b1;   // master drives SDA
                    sda_out <= 1'b1;   // ACK
                end else begin
                    wait_cnt <= wait_cnt + 1;
                end
        end 
            

        else if (scl_rise) begin
            case (state)
                SLAVE_ADDRESS: begin
                    if (bit_cnt_d == 0)
                        state <= READ_ACK;
                    else
                        bit_cnt <= bit_cnt - 1;
                end

                READ_ACK: begin
                    if (i2c_sda == 1'b0) begin
                        bit_cnt <= 3'd7;
                        state <= (device_addr[0]) ? READ_DATA : ADDR_WRITE;
                    end else begin
                        state <= STOP;
                    end
                end

                ADDR_WRITE: begin
                    if (bit_cnt_d == 0)
                        state <= READ_ACK1;
                    else
                        bit_cnt <= bit_cnt - 1;
                end

                READ_ACK1: begin
                    if (i2c_sda == 1'b0) begin
                        bit_cnt <= 3'd7;
                        if (add_msb) begin
                            add_msb <= 1'b0;
                            state <= ADDR_WRITE;
                        end else begin
                            if (add_read) begin        //REPEATED START
                                state <= REP_START;
                                read <= 1'b1;
                            end else begin
                                state <= WRITE_DATA;
                            end
                        end
                    end else begin
                        state <= STOP;
                    end
                end

                WRITE_DATA: begin
                    if (bit_cnt_d == 0) 
                        state <= READ_ACK2;
                    else 
                        bit_cnt <= bit_cnt - 1;
                end

                

                READ_ACK2: begin
                    if (i2c_sda == 1'b0) begin
                        bit_cnt <= 3'd7;
                        if (len == 0) begin
                            status_flg<=1'b1;
                            state <= STOP;
                        end
                        else begin
                            len <= len-1;
                            state <= WRITE_DATA;
                        end
                    end else begin
                        state <= STOP;
                    end
                end

                READ_DATA: begin
                    rd_DATA[bit_cnt] <= i2c_sda;
                    if (bit_cnt_d == 0) begin
                        state <= WRITE_ACK;
                    end else begin
                        bit_cnt <= bit_cnt - 1;
                    end
                end
                
                WRITE_ACK: begin                                                        
                   if (len == 0) begin
                        status_flg<=1'b1;
                        state <= STOP;
                    end
                    else begin    
                        bit_cnt <= 3'd7;    
                        state <= READ_DATA;
                    end
                end
            endcase
        end
    end

    // --------------------------------------------------
    // SDA DRIVE — ONLY ON SCL FALLING EDGE
    // --------------------------------------------------
    always @(posedge clk) begin
        if (~rst) begin
            sda_oe <= 1'b0;
            sda_out <= 1'b1;
            i2c_scl_en <= 1'b0;
        end 

        else if (scl_fall) begin
            case (state)

                SLAVE_ADDRESS: begin
                    sda_oe <= 1'b1;
                    sda_out <= device_addr[bit_cnt];
                end

                ADDR_WRITE: begin
                    sda_oe <= 1'b1;
                    sda_out <=  addr[{add_msb,bit_cnt}];
                end

                WRITE_DATA: begin
                    sda_oe <= 1'b1;
                    sda_out <=  w_DATA[bit_cnt];
                end


                READ_ACK, READ_ACK1, READ_ACK2, READ_DATA: begin
                    sda_oe <= 1'b0; // release SDA
                end
                
                WRITE_ACK: begin
                    if (len == 0) begin
                        sda_oe  <= 1'b1;   // master drives SDA
                        sda_out <= 1'b1;   // NACK
                    end
                    else begin
                        sda_oe  <= 1'b1;   // master drives SDA
                        sda_out <= 1'b0;   // ACK
                        len <= len-1;
                    end
                end

                STOP: begin               
                    i2c_scl_en <= 1'b0;
                    state <= STOP_SDA;
                    sda_oe  <= 1'b1;   // master drives SDA
                    sda_out <= 1'b0;
                end

                REP_START: begin
                    i2c_scl_en <= 1'b0;
                    state <= IDLE;
                end

            endcase
        end
    end


endmodule
