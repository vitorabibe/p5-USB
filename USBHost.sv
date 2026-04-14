//Vitor Abibe Morgensztern
//vmorgens
//USBHost.sv

`include "USBPkg.pkg"

//Bus state definitions for USB signaling
typedef enum logic [1:0]
  {BS_J = 2'b10, BS_K = 2'b01, BS_SE0 = 2'b00, BS_SE1 = 2'b11, BS_NC = 2'bzz}
  bus_state_t;

module USBHost (
  USBWires wires,
  input logic clock, reset_n
);

  //Read/Write FSM states
  typedef enum logic [3:0] {
    RW_IDLE, RW_READ_ADDR, RW_READ_DATA,
    RW_WRITE_ADDR, RW_WRITE_DATA, RW_WAIT_DONE
  } rw_state_t;

  //Protocol handler FSM states
  typedef enum logic [3:0] {
    PROTO_IDLE, PROTO_SEND_TOKEN, PROTO_SEND_DATA,
    PROTO_WAIT_DATA, PROTO_SEND_ACK, PROTO_SEND_NAK,
    PROTO_WAIT_ACK, PROTO_ERROR
  } proto_state_t;

  //Transmit FSM states
  typedef enum logic [2:0] {
    TX_IDLE, TX_SYNC, TX_DATA, TX_CRC, TX_EOP, TX_DONE
  } tx_state_t;

  //Receive FSM states
  typedef enum logic [2:0] {
    RX_IDLE, RX_SYNC, RX_DATA, RX_CRC, RX_EOP
  } rx_state_t;

  //Transaction type
  typedef enum logic {OUT_TRANS, IN_TRANS} trans_type_t;

  //FSM state registers
  rw_state_t rw_state, rw_next;
  proto_state_t proto_state, proto_next;
  tx_state_t tx_state, tx_next;
  rx_state_t rx_state, rx_next;

  //Read/Write FSM signals
  logic start_rw, rw_done;
  logic is_read;
  logic [15:0] mempage_reg;
  logic [63:0] data_reg;
  logic success_reg;

  //Transaction layer signals
  logic start_trans;
  trans_type_t trans_type;
  logic [6:0] trans_addr;
  logic [3:0] trans_endp;
  logic [63:0] trans_data;
  logic trans_done, trans_success;
  logic [63:0] trans_data_out;

  //Packet layer signals
  logic start_packet;
  pid_t packet_pid;
  logic [6:0] packet_addr;
  logic [3:0] packet_endp;
  logic [63:0] packet_data;
  logic packet_done;

  //Receive packet signals
  logic rx_packet_valid;
  pid_t rx_packet_pid;
  logic [63:0] rx_packet_data;
  logic rx_crc_error;

  //Error handling counters
  logic [7:0] retry_count;
  logic [15:0] timeout_count;

  //USB wire control
  logic tx_enable;
  logic tx_dp, tx_dm;
  logic rx_dp, rx_dm;

  //Bit stream shift registers
  logic [127:0] tx_shift_reg;
  logic [7:0] tx_bit_count;
  logic [127:0] rx_shift_reg;
  logic [7:0] rx_bit_count;

  //Bit stuffing control
  logic [5:0] stuff_count;
  logic stuff_bit;

  //CRC registers
  logic [15:0] crc16_reg;
  logic [4:0] crc5_reg;

  //NRZI encoding state
  logic nrzi_prev;
  logic rx_sync_detected;

  //Wire assignments with tri-state control
  assign rx_dp = wires.DP;
  assign rx_dm = wires.DM;
  assign wires.DP = tx_enable ? tx_dp : 1'bz;
  assign wires.DM = tx_enable ? tx_dm : 1'bz;

  //Main sequential logic block
  always_ff @(posedge clock, negedge reset_n) begin
    if (!reset_n) begin
      rw_state <= RW_IDLE;
      proto_state <= PROTO_IDLE;
      tx_state <= TX_IDLE;
      rx_state <= RX_IDLE;

      start_rw <= 1'b0;
      rw_done <= 1'b0;
      is_read <= 1'b0;
      mempage_reg <= 16'h0;
      data_reg <= 64'h0;
      success_reg <= 1'b0;

      start_trans <= 1'b0;
      trans_type <= OUT_TRANS;
      trans_addr <= 7'h0;
      trans_endp <= 4'h0;
      trans_data <= 64'h0;
      trans_done <= 1'b0;
      trans_success <= 1'b0;
      trans_data_out <= 64'h0;

      start_packet <= 1'b0;
      packet_pid <= PID_OUT;
      packet_addr <= 7'h0;
      packet_endp <= 4'h0;
      packet_data <= 64'h0;
      packet_done <= 1'b0;

      rx_packet_valid <= 1'b0;
      rx_packet_pid <= PID_OUT;
      rx_packet_data <= 64'h0;
      rx_crc_error <= 1'b0;

      retry_count <= 8'h0;
      timeout_count <= 16'h0;

      tx_enable <= 1'b0;
      tx_dp <= 1'b1;
      tx_dm <= 1'b0;

      tx_shift_reg <= 128'h0;
      tx_bit_count <= 8'h0;
      rx_shift_reg <= 128'h0;
      rx_bit_count <= 8'h0;

      stuff_count <= 6'h0;
      stuff_bit <= 1'b0;

      crc16_reg <= 16'hFFFF;
      crc5_reg <= 5'h1F;

      nrzi_prev <= 1'b1;
      rx_sync_detected <= 1'b0;

    end else begin
      rw_state <= rw_next;
      proto_state <= proto_next;
      tx_state <= tx_next;
      rx_state <= rx_next;

      //Read/Write FSM sequential operations
      case (rw_next)
        RW_IDLE: begin
          if (start_rw) begin
            rw_done <= 1'b0;
            success_reg <= 1'b0;
          end
        end

        //Send address for read operation
        RW_READ_ADDR: begin
          if (proto_state == PROTO_IDLE) begin
            start_trans <= 1'b1;
            trans_type <= OUT_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `ADDR_ENDP;
            trans_data <= {mempage_reg, 48'h0};
          end else begin
            start_trans <= 1'b0;
          end
        end

        //Receive data from device
        RW_READ_DATA: begin
          if (proto_state == PROTO_IDLE && trans_done) begin
            if (trans_success) begin
              start_trans <= 1'b1;
              trans_type <= IN_TRANS;
              trans_addr <= `DEVICE_ADDR;
              trans_endp <= `DATA_ENDP;
            end else begin
              success_reg <= 1'b0;
              rw_done <= 1'b1;
            end
          end else begin
            start_trans <= 1'b0;
          end
        end

        //Send address for write operation
        RW_WRITE_ADDR: begin
          if (proto_state == PROTO_IDLE) begin
            start_trans <= 1'b1;
            trans_type <= OUT_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `ADDR_ENDP;
            trans_data <= {mempage_reg, 48'h0};
          end else begin
            start_trans <= 1'b0;
          end
        end

        //Send data to device
        RW_WRITE_DATA: begin
          if (proto_state == PROTO_IDLE && trans_done) begin
            if (trans_success) begin
              start_trans <= 1'b1;
              trans_type <= OUT_TRANS;
              trans_addr <= `DEVICE_ADDR;
              trans_endp <= `DATA_ENDP;
              trans_data <= data_reg;
            end else begin
              success_reg <= 1'b0;
              rw_done <= 1'b1;
            end
          end else begin
            start_trans <= 1'b0;
          end
        end

        //Wait for transaction completion
        RW_WAIT_DONE: begin
          if (trans_done) begin
            success_reg <= trans_success;
            if (is_read && trans_success) begin
              data_reg <= trans_data_out;
            end
            rw_done <= 1'b1;
          end
        end
      endcase

      //Protocol handler FSM sequential operations
      case (proto_next)
        PROTO_IDLE: begin
          retry_count <= 8'h0;
          timeout_count <= 16'h0;
          trans_done <= 1'b0;
          if (start_trans) begin
            trans_done <= 1'b0;
            trans_success <= 1'b0;
          end
        end

        //Send OUT or IN token packet
        PROTO_SEND_TOKEN: begin
          if (tx_state == TX_IDLE) begin
            start_packet <= 1'b1;
            packet_pid <= (trans_type == OUT_TRANS) ? PID_OUT : PID_IN;
            packet_addr <= trans_addr;
            packet_endp <= trans_endp;
          end else begin
            start_packet <= 1'b0;
          end
        end

        //Send DATA0 packet
        PROTO_SEND_DATA: begin
          if (tx_state == TX_IDLE && packet_done) begin
            start_packet <= 1'b1;
            packet_pid <= PID_DATA0;
            packet_data <= trans_data;
          end else begin
            start_packet <= 1'b0;
          end
        end

        //Wait for DATA0 from device
        PROTO_WAIT_DATA: begin
          timeout_count <= timeout_count + 16'h1;
          if (rx_packet_valid) begin
            if (rx_packet_pid == PID_DATA0 && !rx_crc_error) begin
              trans_data_out <= rx_packet_data;
              trans_success <= 1'b1;
            end else if (rx_packet_pid == PID_NAK || rx_crc_error) begin
              retry_count <= retry_count + 8'h1;
            end
            timeout_count <= 16'h0;
            rx_packet_valid <= 1'b0;
          end else if (timeout_count >= `TIMEOUT) begin
            retry_count <= retry_count + 8'h1;
            timeout_count <= 16'h0;
          end
        end

        //Send ACK for good data
        PROTO_SEND_ACK: begin
          if (tx_state == TX_IDLE) begin
            start_packet <= 1'b1;
            packet_pid <= PID_ACK;
          end else begin
            start_packet <= 1'b0;
          end
        end

        //Send NAK for bad data or timeout
        PROTO_SEND_NAK: begin
          if (tx_state == TX_IDLE) begin
            start_packet <= 1'b1;
            packet_pid <= PID_NAK;
          end else begin
            start_packet <= 1'b0;
          end
        end

        //Wait for ACK from device
        PROTO_WAIT_ACK: begin
          timeout_count <= timeout_count + 16'h1;
          if (rx_packet_valid) begin
            if (rx_packet_pid == PID_ACK) begin
              trans_success <= 1'b1;
              trans_done <= 1'b1;
            end else if (rx_packet_pid == PID_NAK) begin
              retry_count <= retry_count + 8'h1;
            end
            timeout_count <= 16'h0;
            rx_packet_valid <= 1'b0;
          end else if (timeout_count >= `TIMEOUT) begin
            retry_count <= retry_count + 8'h1;
            timeout_count <= 16'h0;
          end
        end

        //Transaction failed after max retries
        PROTO_ERROR: begin
          trans_success <= 1'b0;
          trans_done <= 1'b1;
        end
      endcase

      //Transmit FSM sequential operations
      case (tx_next)
        TX_IDLE: begin
          tx_enable <= 1'b0;
          packet_done <= 1'b0;
          if (start_packet) begin
            tx_enable <= 1'b1;
            tx_bit_count <= 8'h0;
            stuff_count <= 6'h0;
            nrzi_prev <= 1'b1;
          end
        end

        //Send SYNC pattern
        TX_SYNC: begin
          tx_shift_reg[7:0] <= `SYNC;
          tx_bit_count <= 8'h8;
          crc5_reg <= 5'h1F;
          crc16_reg <= 16'hFFFF;
        end

        //Transmit packet data with NRZI and bit stuffing
        TX_DATA: begin
          if (tx_bit_count > 0) begin
            logic tx_bit;
            tx_bit = tx_shift_reg[0];
            tx_shift_reg <= tx_shift_reg >> 1;
            tx_bit_count <= tx_bit_count - 8'h1;

            //Insert zero after 6 ones
            if (stuff_bit) begin
              tx_bit = 1'b0;
              stuff_bit <= 1'b0;
              stuff_count <= 6'h0;
              tx_bit_count <= tx_bit_count;
              tx_shift_reg <= tx_shift_reg;
            end else if (tx_bit == 1'b1) begin
              stuff_count <= stuff_count + 6'h1;
              if (stuff_count == 6'h5) begin
                stuff_bit <= 1'b1;
              end
            end else begin
              stuff_count <= 6'h0;
            end

            //NRZI: change on zero
            if (tx_bit == 1'b0) begin
              nrzi_prev <= ~nrzi_prev;
            end

            tx_dp <= nrzi_prev ? 1'b1 : 1'b0;
            tx_dm <= nrzi_prev ? 1'b0 : 1'b1;

            //Update CRC5
            if (packet_pid == PID_OUT || packet_pid == PID_IN) begin
              crc5_reg <= crc5_next(crc5_reg, tx_bit);
            //Update CRC16
            end else if (packet_pid == PID_DATA0) begin
              crc16_reg <= crc16_next(crc16_reg, tx_bit);
            end
          end
        end

        //Append CRC to packet
        TX_CRC: begin
          if (packet_pid == PID_OUT || packet_pid == PID_IN) begin
            tx_shift_reg[4:0] <= ~crc5_reg;
            tx_bit_count <= 8'h5;
          end else if (packet_pid == PID_DATA0) begin
            tx_shift_reg[15:0] <= ~crc16_reg;
            tx_bit_count <= 8'h10;
          end else begin
            tx_bit_count <= 8'h0;
          end
        end

        //Send end of packet (SE0 SE0 J)
        TX_EOP: begin
          case (tx_bit_count)
            8'h3: begin
              tx_dp <= 1'b0;
              tx_dm <= 1'b0;
              tx_bit_count <= 8'h2;
            end
            8'h2: begin
              tx_dp <= 1'b0;
              tx_dm <= 1'b0;
              tx_bit_count <= 8'h1;
            end
            8'h1: begin
              tx_dp <= 1'b1;
              tx_dm <= 1'b0;
              tx_bit_count <= 8'h0;
            end
            default: begin
              tx_bit_count <= 8'h3;
            end
          endcase
        end

        //Packet transmission complete
        TX_DONE: begin
          tx_enable <= 1'b0;
          packet_done <= 1'b1;
        end
      endcase

      //Receive FSM sequential operations
      case (rx_next)
        RX_IDLE: begin
          rx_packet_valid <= 1'b0;
          rx_crc_error <= 1'b0;
          rx_bit_count <= 8'h0;
          //K state detected
          if (rx_dp == 1'b0 && rx_dm == 1'b1) begin
            rx_sync_detected <= 1'b0;
            nrzi_prev <= 1'b1;
            stuff_count <= 6'h0;
          end
        end

        //Detect SYNC pattern
        RX_SYNC: begin
          logic rx_bit;
          logic rx_state_curr;
          rx_state_curr = rx_dp ? 1'b1 : 1'b0;

          if (rx_state_curr != nrzi_prev) begin
            rx_bit = 1'b0;
            nrzi_prev = rx_state_curr;
          end else begin
            rx_bit = 1'b1;
          end

          rx_shift_reg <= {rx_bit, rx_shift_reg[127:1]};
          rx_bit_count <= rx_bit_count + 8'h1;

          if (rx_shift_reg[7:0] == `SYNC) begin
            rx_sync_detected <= 1'b1;
            rx_bit_count <= 8'h0;
            crc5_reg <= 5'h1F;
            crc16_reg <= 16'hFFFF;
          end
        end

        //Receive packet data with NRZI decoding
        RX_DATA: begin
          logic rx_bit;
          logic rx_state_curr;
          rx_state_curr = rx_dp ? 1'b1 : 1'b0;

          //SE0 detected (EOP)
          if (rx_dp == 1'b0 && rx_dm == 1'b0) begin

          end else begin
            if (rx_state_curr != nrzi_prev) begin
              rx_bit = 1'b0;
              nrzi_prev = rx_state_curr;
              stuff_count <= 6'h0;
            end else begin
              rx_bit = 1'b1;
              stuff_count <= stuff_count + 6'h1;
            end

            //Skip stuffed bits
            if (stuff_count < 6'h6) begin
              rx_shift_reg <= {rx_bit, rx_shift_reg[127:1]};
              rx_bit_count <= rx_bit_count + 8'h1;

              if (rx_bit_count < 8) begin

              end else if (rx_packet_pid == PID_DATA0) begin
                crc16_reg <= crc16_next(crc16_reg, rx_bit);
              end else begin
                crc5_reg <= crc5_next(crc5_reg, rx_bit);
              end
            end
          end
        end

        //Verify CRC
        RX_CRC: begin
          if (rx_packet_pid == PID_DATA0) begin
            rx_crc_error <= (crc16_reg != `CRC16_RESIDUE);
          end else begin
            rx_crc_error <= (crc5_reg != `CRC5_RESIDUE);
          end
        end

        //Extract received packet
        RX_EOP: begin
          rx_packet_valid <= 1'b1;
          rx_packet_pid <= pid_t'(rx_shift_reg[3:0]);
          if (rx_packet_pid == PID_DATA0) begin
            rx_packet_data <= rx_shift_reg[71:8];
          end
        end
      endcase
    end
  end

  //Read/Write FSM next state logic
  always_comb begin
    rw_next = rw_state;

    case (rw_state)
      RW_IDLE: begin
        if (start_rw) begin
          if (is_read) begin
            rw_next = RW_READ_ADDR;
          end else begin
            rw_next = RW_WRITE_ADDR;
          end
        end
      end

      RW_READ_ADDR: begin
        if (trans_done) begin
          if (trans_success) begin
            rw_next = RW_READ_DATA;
          end else begin
            rw_next = RW_IDLE;
          end
        end
      end

      RW_READ_DATA: begin
        if (trans_done) begin
          rw_next = RW_WAIT_DONE;
        end
      end

      RW_WRITE_ADDR: begin
        if (trans_done) begin
          if (trans_success) begin
            rw_next = RW_WRITE_DATA;
          end else begin
            rw_next = RW_IDLE;
          end
        end
      end

      RW_WRITE_DATA: begin
        if (trans_done) begin
          rw_next = RW_WAIT_DONE;
        end
      end

      RW_WAIT_DONE: begin
        if (rw_done) begin
          rw_next = RW_IDLE;
        end
      end
    endcase
  end

  //Protocol handler FSM next state logic
  always_comb begin
    proto_next = proto_state;

    case (proto_state)
      PROTO_IDLE: begin
        if (start_trans) begin
          proto_next = PROTO_SEND_TOKEN;
        end
      end

      PROTO_SEND_TOKEN: begin
        if (packet_done) begin
          if (trans_type == OUT_TRANS) begin
            proto_next = PROTO_SEND_DATA;
          end else begin
            proto_next = PROTO_WAIT_DATA;
          end
        end
      end

      PROTO_SEND_DATA: begin
        if (packet_done) begin
          proto_next = PROTO_WAIT_ACK;
        end
      end

      PROTO_WAIT_DATA: begin
        if (rx_packet_valid) begin
          if (rx_packet_pid == PID_DATA0 && !rx_crc_error) begin
            proto_next = PROTO_SEND_ACK;
          end else if (retry_count >= `TX_RETRIES) begin
            proto_next = PROTO_ERROR;
          end else begin
            proto_next = PROTO_SEND_NAK;
          end
        end else if (timeout_count >= `TIMEOUT) begin
          if (retry_count >= `TX_RETRIES) begin
            proto_next = PROTO_ERROR;
          end else begin
            proto_next = PROTO_SEND_NAK;
          end
        end
      end

      PROTO_SEND_ACK: begin
        if (packet_done) begin
          proto_next = PROTO_IDLE;
        end
      end

      PROTO_SEND_NAK: begin
        if (packet_done) begin
          if (trans_type == IN_TRANS) begin
            proto_next = PROTO_WAIT_DATA;
          end else begin
            proto_next = PROTO_SEND_TOKEN;
          end
        end
      end

      PROTO_WAIT_ACK: begin
        if (rx_packet_valid) begin
          if (rx_packet_pid == PID_ACK) begin
            proto_next = PROTO_IDLE;
          end else if (retry_count >= `TX_RETRIES) begin
            proto_next = PROTO_ERROR;
          end else begin
            proto_next = PROTO_SEND_TOKEN;
          end
        end else if (timeout_count >= `TIMEOUT) begin
          if (retry_count >= `TX_RETRIES) begin
            proto_next = PROTO_ERROR;
          end else begin
            proto_next = PROTO_SEND_TOKEN;
          end
        end
      end

      PROTO_ERROR: begin
        proto_next = PROTO_IDLE;
      end
    endcase
  end

  //Transmit FSM next state logic
  always_comb begin
    tx_next = tx_state;

    case (tx_state)
      TX_IDLE: begin
        if (start_packet) begin
          tx_next = TX_SYNC;
        end
      end

      TX_SYNC: begin
        tx_next = TX_DATA;
      end

      TX_DATA: begin
        if (tx_bit_count == 0 && !stuff_bit) begin
          tx_next = TX_CRC;
        end
      end

      TX_CRC: begin
        if (tx_bit_count == 0) begin
          tx_next = TX_EOP;
        end
      end

      TX_EOP: begin
        if (tx_bit_count == 0) begin
          tx_next = TX_DONE;
        end
      end

      TX_DONE: begin
        tx_next = TX_IDLE;
      end
    endcase
  end

  //Receive FSM next state logic
  always_comb begin
    rx_next = rx_state;

    case (rx_state)
      RX_IDLE: begin
        if (rx_dp == 1'b0 && rx_dm == 1'b1) begin
          rx_next = RX_SYNC;
        end
      end

      RX_SYNC: begin
        if (rx_sync_detected) begin
          rx_next = RX_DATA;
        end
      end

      RX_DATA: begin
        if (rx_dp == 1'b0 && rx_dm == 1'b0) begin
          rx_next = RX_CRC;
        end
      end

      RX_CRC: begin
        rx_next = RX_EOP;
      end

      RX_EOP: begin
        if (rx_dp == 1'b1 && rx_dm == 1'b0) begin
          rx_next = RX_IDLE;
        end
      end
    endcase
  end

  //CRC5 calculation for token packets
  function automatic logic [4:0] crc5_next(input logic [4:0] crc, input logic bit_in);
    logic fb;
    fb = bit_in ^ crc[4];
    crc5_next = {crc[3:2], fb ^ crc[1], crc[0], fb};
  endfunction

  //CRC16 calculation for data packets
  function automatic logic [15:0] crc16_next(input logic [15:0] crc, input logic bit_in);
    logic fb;
    fb = bit_in ^ crc[15];
    crc16_next = {crc[14], fb ^ crc[13], crc[12:2], fb ^ crc[1], crc[0], fb};
  endfunction

  //Packet assembly based on PID type
  always_ff @(posedge clock) begin
    case (tx_state)
      TX_DATA: begin
        case (packet_pid)
          PID_OUT, PID_IN: begin
            tx_shift_reg[3:0] <= packet_pid;
            tx_shift_reg[7:4] <= ~packet_pid;
            tx_shift_reg[14:8] <= packet_addr;
            tx_shift_reg[18:15] <= packet_endp;
            tx_bit_count <= 8'd19;
          end
          PID_DATA0: begin
            tx_shift_reg[3:0] <= packet_pid;
            tx_shift_reg[7:4] <= ~packet_pid;
            tx_shift_reg[71:8] <= packet_data;
            tx_bit_count <= 8'd72;
          end
          PID_ACK, PID_NAK: begin
            tx_shift_reg[3:0] <= packet_pid;
            tx_shift_reg[7:4] <= ~packet_pid;
            tx_bit_count <= 8'd8;
          end
          default: begin
            tx_bit_count <= 8'd0;
          end
        endcase
      end
    endcase
  end

  //Send OUT packet
  task outRequest();
    start_packet <= 1'b1;
    packet_pid <= PID_OUT;
    packet_addr <= `DEVICE_ADDR;
    packet_endp <= `ADDR_ENDP;
    wait(packet_done);
    start_packet <= 1'b0;
  endtask : outRequest

  //Read data from thumb drive
  task readData
  ( input logic [15:0] mempage,
    output logic [63:0] data,
    output logic success);

    mempage_reg <= mempage;
    is_read <= 1'b1;
    start_rw <= 1'b1;

    wait(rw_done);
    start_rw <= 1'b0;
    data = data_reg;
    success = success_reg;
  endtask : readData

  //Write data to thumb drive
  task writeData
  ( input logic [15:0] mempage,
    input logic [63:0] data,
    output logic success);

    mempage_reg <= mempage;
    data_reg <= data;
    is_read <= 1'b0;
    start_rw <= 1'b1;

    wait(rw_done);
    start_rw <= 1'b0;
    success = success_reg;
  endtask : writeData

endmodule : USBHost