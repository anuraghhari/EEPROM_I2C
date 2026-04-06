`timescale 1ns/1ps

module tb_full_i2c;

    // -------------------------------------------------
    // DUT interface
    // -------------------------------------------------
    reg clk_in1;
    reg rst;
    

    tri  i2c_sda;
    wire i2c_scl;
    wire sda_oe;

    
    // AXI-Lite
    reg         s_axi_aclk;
    reg         s_axi_aresetn;
    reg  [3:0]  s_axi_araddr;
    reg         s_axi_arvalid;
    wire        s_axi_arready;
    wire [31:0] s_axi_rdata;
    wire [1:0]  s_axi_rresp;
    wire        s_axi_rvalid;
    reg         s_axi_rready;

   
eeprom_contr u_eeprom_contr (
    .clk_in1          (clk_in1),    //100 MHz
    .rst              (rst),    // sync reset (active low)
    .i2c_sda          (i2c_sda),
    .i2c_scl          (i2c_scl),
    .sda_oe           (sda_oe),    // for testing only

    // AXI-Lite Slave (read-only, single register: cur_value)
    .s_axi_aclk       (s_axi_aclk),
    .s_axi_aresetn    (s_axi_aresetn),
    .s_axi_araddr     (s_axi_araddr),
    .s_axi_arvalid    (s_axi_arvalid),
    .s_axi_arready    (s_axi_arready),
    .s_axi_rdata      (s_axi_rdata),
    .s_axi_rresp      (s_axi_rresp),
    .s_axi_rvalid     (s_axi_rvalid),
    .s_axi_rready     (s_axi_rready)
);
    // -------------------------------------------------
    // Clock + reset
    // -------------------------------------------------
    initial begin
        clk_in1 = 0;
        forever #5 clk_in1 = ~clk_in1;   // 100 MHz
        forever #5 s_axi_aclk = ~s_axi_aclk;  
    end

    initial begin
        rst = 0;
        #200;
        rst = 1;
        s_axi_aclk    = 0;
        s_axi_aresetn = 0;
        s_axi_arvalid = 0;
        s_axi_araddr  = 0;
        s_axi_rready  = 1;
        #200;
        s_axi_aresetn = 1;   
    end

    // -------------------------------------------------
    // I2C open-drain bus
    // -------------------------------------------------

    assign i2c_sda = ~sda_oe ? 1'b0 : 1'bz;

    wire scl = i2c_scl;
    wire sda = i2c_sda;

endmodule

