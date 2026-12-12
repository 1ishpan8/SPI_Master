/*
eYRC26-27: Logic Quest
Task 2A: SPI Master Module
Description : Parameterizable SPI master controller supporting all 4 SPI
              modes (via CPOL/CPHA), configurable bit order (MSB/LSB
              first), and configurable word length. Derives SCLK by
              dividing down the 50MHz input clock (HALF_PERIOD sets the
              divide ratio). On `start`, shifts tx_data out on MOSI while
              simultaneously shifting MISO into rx_data; `busy` is high
              for the duration and `cs_out` is driven low for the transfer.
Parameters:
  CPOL             - Clock polarity (0: idle low, 1: idle high)        [default: 0]
  CPHA             - Clock phase (0: sample leading edge,
                      1: sample trailing edge)                        [default: 0]
  LSB_FIRST        - Bit order (0: MSB first, 1: LSB first)           [default: 0]
  SPI_WORD_LENGTH  - Number of bits per transfer                      [default: 8]
  HALF_PERIOD      - clk_50MHz cycles per SCLK half-period.
                      SCLK freq = 50MHz / (2 x HALF_PERIOD)           [default: 25 -> 1MHz]
Ports:
  clk_50MHz    (in )  1 bit               - System clock (50MHz)
  rst_n        (in )  1 bit               - Active-low async reset
  start        (in )  1 bit               - Pulse high (sampled in IDLE) to begin transfer
  tx_data      (in )  SPI_WORD_LENGTH     - Data word to transmit on MOSI
  miso_input   (in )  1 bit               - Serial data in from SPI slave
  sclk_out     (out)  1 bit               - SPI serial clock, idles at CPOL
  cs_out       (out)  1 bit               - Chip select, active-low during transfer
  mosi_output  (out)  1 bit               - Serial data out to SPI slave
  rx_data      (out)  SPI_WORD_LENGTH     - Data received from MISO (valid once busy=0)
  busy         (out)  1 bit               - High for the duration of an active transfer
*/

module t2a_spi
#(
    parameter CPOL             = 1'b0,
    parameter CPHA             = 1'b0,
    parameter LSB_FIRST        = 1'b0,
    parameter SPI_WORD_LENGTH  = 8,
    parameter HALF_PERIOD      = 25   // clk_50MHz cycles per half sclk period
)
(
    input wire clk_50MHz,
    input wire rst_n,

    input wire start,
    input wire [SPI_WORD_LENGTH-1:0] tx_data,
    input wire miso_input,

    output reg sclk_out,
    output reg cs_out,
    output reg mosi_output,

    output reg [SPI_WORD_LENGTH-1:0] rx_data,
    output reg busy
);

//////////////////DO NOT MAKE ANY CHANGES ABOVE THIS LINE //////////////////
localparam state_idle      = 2'b00; 
localparam state_transfer  = 2'b01; 
localparam state_done      = 2'b10; 

reg [1:0] current_state; 
reg [15:0] timer;           // Reduced from 32-bit to fix "large logic elements" error
reg [7:0] edge_cnt;         // Reduced from 32-bit to save registers
reg [SPI_WORD_LENGTH-1:0] tx_reg;
reg [SPI_WORD_LENGTH-1:0] rx_reg;

always @(posedge clk_50MHz or negedge rst_n) begin
    if (!rst_n) begin
        current_state <= state_idle;
        sclk_out <= CPOL;
        cs_out <= 1'b1;
        busy <= 1'b0;
        mosi_output <= 1'b0;
        rx_data <= 0;
        timer <= 0;
        edge_cnt <= 0;
        tx_reg <= 0;
        rx_reg <= 0;
    end else begin
        case (current_state)
            state_idle: begin
                cs_out <= 1'b1;
                busy <= 1'b0;
                sclk_out <= CPOL;
                timer <= 0;
                edge_cnt <= 0;

                if (start) begin
                    current_state <= state_transfer;
                    cs_out <= 1'b0;
                    busy <= 1'b1;

                    // If CPHA=0, MOSI must be set up before the first SCLK edge
                    if (CPHA == 1'b0) begin
                        mosi_output <= LSB_FIRST ? tx_data[0] : tx_data[SPI_WORD_LENGTH-1];
                        tx_reg <= LSB_FIRST ? {1'b0, tx_data[SPI_WORD_LENGTH-1:1]} : {tx_data[SPI_WORD_LENGTH-2:0], 1'b0};
                    end else begin
                        tx_reg <= tx_data;
                    end
                end
            end

            state_transfer: begin
                // Target HALF_PERIOD exactly to fix the 1-cycle early offset
                if (timer == HALF_PERIOD) begin 
                    timer <= 1; // Reset to 1 to maintain exact HALF_PERIOD width for subsequent pulses
                    
                    if (edge_cnt < 2 * SPI_WORD_LENGTH) begin
                        sclk_out <= ~sclk_out;
                        
                        // Edge actions based on CPHA
                        if (CPHA == 1'b0) begin 
                            if (edge_cnt[0] == 1'b0) begin // Leading edge
                                rx_reg <= LSB_FIRST ? {miso_input, rx_reg[SPI_WORD_LENGTH-1:1]} : {rx_reg[SPI_WORD_LENGTH-2:0], miso_input};
                            end else begin // Trailing edge
                                if (edge_cnt < (2 * SPI_WORD_LENGTH - 1)) begin
                                    mosi_output <= LSB_FIRST ? tx_reg[0] : tx_reg[SPI_WORD_LENGTH-1];
                                    tx_reg <= LSB_FIRST ? {1'b0, tx_reg[SPI_WORD_LENGTH-1:1]} : {tx_reg[SPI_WORD_LENGTH-2:0], 1'b0};
                                end
                            end
                        end else begin 
                            if (edge_cnt[0] == 1'b0) begin // Leading edge
                                mosi_output <= LSB_FIRST ? tx_reg[0] : tx_reg[SPI_WORD_LENGTH-1];
                                tx_reg <= LSB_FIRST ? {1'b0, tx_reg[SPI_WORD_LENGTH-1:1]} : {tx_reg[SPI_WORD_LENGTH-2:0], 1'b0};
                            end else begin // Trailing edge
                                rx_reg <= LSB_FIRST ? {miso_input, rx_reg[SPI_WORD_LENGTH-1:1]} : {rx_reg[SPI_WORD_LENGTH-2:0], miso_input};
                            end
                        end
                        edge_cnt <= edge_cnt + 1;
                    end else begin
                        // Transfer complete
                        current_state <= state_done;
                        cs_out <= 1'b1;
                        busy <= 1'b0;
                        rx_data <= rx_reg;
                    end
                end else begin
                    timer <= timer + 1;
                end
            end

            state_done: begin
                current_state <= state_idle;
            end
            
            default: current_state <= state_idle;
        endcase
    end
end

//////////////////DO NOT MAKE ANY CHANGES BELOW THIS LINE //////////////////

endmodule 