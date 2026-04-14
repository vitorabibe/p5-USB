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
    RW_WRITE_ADDR, RW_WRITE_DATA
  } rw_state_t;

  //Protocol handler FSM states
  typedef enum logic [3:0] {
    PROTO_IDLE, PROTO_SEND_TOKEN, PROTO_SEND_DATA,
    PROTO_WAIT_DATA, PROTO_SEND_ACK, 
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
  logic task_start_rw = 1'b0;
  logic task_is_read = 1'b0;
  logic [15:0] task_mempage = 16'h0;
  logic [63:0] task_data_in = 64'h0;
  logic fsm_rw_done;
  logic fsm_success;
  logic [63:0] fsm_data_out;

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

  //Prelab Task signals
  logic prelab_start = 1'b0;
  pid_t prelab_pid = PID_OUT;
  logic [6:0] prelab_addr = 7'h0;
  logic [3:0] prelab_endp = 4'h0;

  //Effective packet signals
  logic eff_start_packet;
  pid_t eff_packet_pid;
  logic [6:0] eff_packet_addr;
  logic [3:0] eff_packet_endp;

  assign eff_start_packet = start_packet | prelab_start;
  assign eff_packet_pid = prelab_start ? prelab_pid : packet_pid;
  assign eff_packet_addr = prelab_start ? prelab_addr : packet_addr;
  assign eff_packet_endp = prelab_start ? prelab_endp : packet_endp;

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
  logic crc_loaded;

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
    logic tx_bit;
    logic enable_stuffing;
    logic enable_crc;
    logic next_nrzi;
    logic [15:0] crc_val;
    logic [7:0] crc_len;
    logic rx_bit;
    logic rx_state_curr;

    if (!reset_n) begin
      rw_state <= RW_IDLE;
      proto_state <= PROTO_IDLE;
      tx_state <= TX_IDLE;
      rx_state <= RX_IDLE;

      fsm_rw_done <= 1'b0;
      fsm_success <= 1'b0;
      fsm_data_out <= 64'h0;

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
      crc_loaded <= 1'b0;

      nrzi_prev <= 1'b1;
      rx_sync_detected <= 1'b0;

    end else begin
      rw_state <= rw_next;
      proto_state <= proto_next;
      tx_state <= tx_next;
      rx_state <= rx_next;

      case (rw_state)
        RW_IDLE: begin
          if (task_start_rw) begin
            fsm_rw_done <= 1'b0;
            fsm_success <= 1'b0;
          end
        end

        RW_READ_ADDR: begin
          if (proto_state == PROTO_IDLE && !start_trans) begin
            start_trans <= 1'b1;
            trans_type <= OUT_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `ADDR_ENDP;
            trans_data <= {task_mempage, 48'h0};
          end else begin
            start_trans <= 1'b0;
          end
          if (trans_done && !trans_success) begin
            fsm_success <= 1'b0;
            fsm_rw_done <= 1'b1;
          end
        end

        RW_READ_DATA: begin
          if (proto_state == PROTO_IDLE && !start_trans) begin
            start_trans <= 1'b1;
            trans_type <= IN_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `DATA_ENDP;
          end else begin
            start_trans <= 1'b0;
          end
          if (trans_done) begin
            fsm_success <= trans_success;
            if (trans_success) fsm_data_out <= trans_data_out;
            fsm_rw_done <= 1'b1;
          end
        end

        RW_WRITE_ADDR: begin
          if (proto_state == PROTO_IDLE && !start_trans) begin
            start_trans <= 1'b1;
            trans_type <= OUT_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `ADDR_ENDP;
            trans_data <= {task_mempage, 48'h0};
          end else begin
            start_trans <= 1'b0;
          end
          if (trans_done && !trans_success) begin
            fsm_success <= 1'b0;
            fsm_rw_done <= 1'b1;
          end
        end

        RW_WRITE_DATA: begin
          if (proto_state == PROTO_IDLE && !start_trans) begin
            start_trans <= 1'b1;
            trans_type <= OUT_TRANS;
            trans_addr <= `DEVICE_ADDR;
            trans_endp <= `DATA_ENDP;
            trans_data <= task_data_in;
          end else begin
            start_trans <= 1'b0;
          end
          if (trans_done) begin
            fsm_success <= trans_success;
            fsm_rw_done <= 1'b1;
          end
        end
      endcase

      case (proto_state)
        PROTO_IDLE: begin
          retry_count <= 8'h0;
          timeout_count <= 16'h0;
          trans_done <= 1'b0;
          if (start_trans) begin
            trans_success <= 1'b0;
          end
        end

        PROTO_SEND_TOKEN: begin
          if (tx_state == TX_IDLE && !start_packet) begin
            start_packet <= 1'b1;
            packet_pid <= (trans_type == OUT_TRANS) ? PID_OUT : PID_IN;
            packet_addr <= trans_addr;
            packet_endp <= trans_endp;
          end else begin
            start_packet <= 1'b0;
          end
        end

        PROTO_SEND_DATA: begin
          if (tx_state == TX_IDLE && !start_packet) begin
            start_packet <= 1'b1;
            packet_pid <= PID_DATA0;
            packet_data <= trans_data;
          end else begin
            start_packet <= 1'b0;
          end
        end

        PROTO_WAIT_DATA: begin
          timeout_count <= timeout_count + 16'h1;
          if (rx_packet_valid) begin
            if (rx_packet_pid == PID_DATA0 && !rx_crc_error) begin
              trans_data_out <= rx_packet_data;
              trans_success <= 1'b1;
              timeout_count <= 16'h0;
            end else if (rx_packet_pid == PID_NAK) begin
              retry_count <= retry_count + 8'h1;
              timeout_count <= 16'h0;
            end
            // FIX: If it is a CRC error, we do NOT reset the timeout. 
            // We ignore the corrupted packet and let the timeout occur naturally.
            rx_packet_valid <= 1'b0;
          end else if (timeout_count >= `TIMEOUT) begin
            retry_count <= retry_count + 8'h1;
            timeout_count <= 16'h0;
          end
        end

        PROTO_SEND_ACK: begin
          if (tx_state == TX_IDLE && !start_packet) begin
            start_packet <= 1'b1;
            packet_pid <= PID_ACK;
          end else begin
            start_packet <= 1'b0;
          end
          if (packet_done) begin
            trans_done <= 1'b1; 
          end
        end

        PROTO_WAIT_ACK: begin
          timeout_count <= timeout_count + 16'h1;
          if (rx_packet_valid) begin
            if (rx_packet_pid == PID_ACK) begin
              trans_success <= 1'b1;
              trans_done <= 1'b1;
              timeout_count <= 16'h0;
            end else if (rx_packet_pid == PID_NAK) begin
              retry_count <= retry_count + 8'h1;
              timeout_count <= 16'h0;
            end
            // FIX: Ignore unknown/garbled handshake packets and allow timeout
            rx_packet_valid <= 1'b0;
          end else if (timeout_count >= `TIMEOUT) begin
            retry_count <= retry_count + 8'h1;
            timeout_count <= 16'h0;
          end
        end

        PROTO_ERROR: begin
          trans_success <= 1'b0;
          trans_done <= 1'b1;
        end
      endcase

      case (tx_state)
        TX_IDLE: begin
          tx_enable <= 1'b0;
          packet_done <= 1'b0;
          if (eff_start_packet) begin
            tx_enable <= 1'b1;
            tx_dp <= 1'b1;
            tx_dm <= 1'b0;
            tx_bit_count <= 8'h0;
            stuff_count <= 6'h0;
            nrzi_prev <= 1'b1;
          end
        end

        TX_SYNC: begin
          crc5_reg <= 5'h1F;
          crc16_reg <= 16'hFFFF;
          crc_loaded <= 1'b0;
          tx_enable <= 1'b1;
          tx_dp <= 1'b1;
          tx_dm <= 1'b0;

          case (eff_packet_pid)
            PID_OUT, PID_IN: begin
              tx_shift_reg[26:0] <= {eff_packet_endp, eff_packet_addr, ~eff_packet_pid, eff_packet_pid, `SYNC};
              tx_bit_count <= 8'd27;
            end
            PID_DATA0: begin
              tx_shift_reg[79:0] <= {packet_data, ~eff_packet_pid, eff_packet_pid, `SYNC};
              tx_bit_count <= 8'd80;
            end
            PID_ACK, PID_NAK: begin
              tx_shift_reg[15:0] <= {~eff_packet_pid, eff_packet_pid, `SYNC};
              tx_bit_count <= 8'd16;
            end
            default: begin
              tx_shift_reg[7:0] <= `SYNC;
              tx_bit_count <= 8'h8;
            end
          endcase
        end

        TX_DATA: begin
          if (tx_bit_count > 0 || stuff_bit) begin
            tx_bit = tx_shift_reg[0];

            if (eff_packet_pid == PID_DATA0) begin
              enable_stuffing = (tx_bit_count <= 72);
              enable_crc = (tx_bit_count <= 64);
            end else if (eff_packet_pid == PID_OUT || eff_packet_pid == PID_IN) begin
              enable_stuffing = (tx_bit_count <= 19);
              enable_crc = (tx_bit_count <= 11);
            end else begin
              enable_stuffing = (tx_bit_count <= 8);
              enable_crc = 1'b0;
            end

            if (stuff_bit) begin
              tx_bit = 1'b0;
              stuff_bit <= 1'b0;
              stuff_count <= 6'h0;
            end else begin
              tx_shift_reg <= tx_shift_reg >> 1;
              tx_bit_count <= tx_bit_count - 8'h1;
              if (enable_stuffing && tx_bit == 1'b1) begin
                stuff_count <= stuff_count + 6'h1;
                if (stuff_count == 6'h5) stuff_bit <= 1'b1;
              end else begin
                stuff_count <= 6'h0;
              end
            end

            next_nrzi = (tx_bit == 1'b0) ? ~nrzi_prev : nrzi_prev;
            nrzi_prev <= next_nrzi;
            tx_dp <= next_nrzi;
            tx_dm <= ~next_nrzi;

            if (enable_crc && !stuff_bit) begin
              if (eff_packet_pid == PID_DATA0) crc16_reg <= crc16_next(crc16_reg, tx_bit);
              else crc5_reg <= crc5_next(crc5_reg, tx_bit);
            end
          end
        end

        TX_CRC: begin
          if (!crc_loaded) begin
            crc_loaded <= 1'b1;
            
            if (eff_packet_pid == PID_OUT || eff_packet_pid == PID_IN) begin
              crc_val = {11'b0, ~crc5_reg[0], ~crc5_reg[1], ~crc5_reg[2], ~crc5_reg[3], ~crc5_reg[4]};
              crc_len = 8'h5;
            end else if (eff_packet_pid == PID_DATA0) begin
              crc_val = {~crc16_reg[0], ~crc16_reg[1], ~crc16_reg[2], ~crc16_reg[3],
                         ~crc16_reg[4], ~crc16_reg[5], ~crc16_reg[6], ~crc16_reg[7],
                         ~crc16_reg[8], ~crc16_reg[9], ~crc16_reg[10], ~crc16_reg[11],
                         ~crc16_reg[12], ~crc16_reg[13], ~crc16_reg[14], ~crc16_reg[15]};
              crc_len = 8'h10;
            end else begin
              crc_val = 16'h0;
              crc_len = 8'h0;
            end

            if (crc_len > 0 || stuff_bit) begin
              if (stuff_bit) begin
                tx_bit = 1'b0;
                stuff_bit <= 1'b0;
                stuff_count <= 6'h0;
                tx_shift_reg[15:0] <= crc_val;
                tx_bit_count <= crc_len;
              end else begin
                tx_bit = crc_val[0];
                tx_shift_reg[15:0] <= crc_val >> 1;
                tx_bit_count <= crc_len - 8'h1;
                if (tx_bit == 1'b1) begin
                  stuff_count <= stuff_count + 6'h1;
                  if (stuff_count == 6'h5) stuff_bit <= 1'b1;
                end else begin
                  stuff_count <= 6'h0;
                end
              end
              next_nrzi = (tx_bit == 1'b0) ? ~nrzi_prev : nrzi_prev;
              nrzi_prev <= next_nrzi;
              tx_dp <= next_nrzi;
              tx_dm <= ~next_nrzi;
            end
          end else if (tx_bit_count > 0 || stuff_bit) begin
            if (stuff_bit) begin
              tx_bit = 1'b0;
              stuff_bit <= 1'b0;
              stuff_count <= 6'h0;
            end else begin
              tx_bit = tx_shift_reg[0];
              tx_shift_reg <= tx_shift_reg >> 1;
              tx_bit_count <= tx_bit_count - 8'h1;
              if (tx_bit == 1'b1) begin
                stuff_count <= stuff_count + 6'h1;
                if (stuff_count == 6'h5) stuff_bit <= 1'b1;
              end else begin
                stuff_count <= 6'h0;
              end
            end
            next_nrzi = (tx_bit == 1'b0) ? ~nrzi_prev : nrzi_prev;
            nrzi_prev <= next_nrzi;
            tx_dp <= next_nrzi;
            tx_dm <= ~next_nrzi;
          end
        end

        TX_EOP: begin
          if (tx_bit_count == 0) begin
            tx_dp <= 1'b0;
            tx_dm <= 1'b0;
            tx_bit_count <= 8'h1;
          end else if (tx_bit_count == 1) begin
            tx_dp <= 1'b0;
            tx_dm <= 1'b0;
            tx_bit_count <= 8'h2;
          end else if (tx_bit_count == 2) begin
            tx_dp <= 1'b1;
            tx_dm <= 1'b0;
            tx_bit_count <= 8'h3;
          end
        end

        TX_DONE: begin
          tx_enable <= 1'b0;
          packet_done <= 1'b1;
        end
      endcase

      case (rx_state)
        RX_IDLE: begin
          rx_packet_valid <= 1'b0;
          rx_crc_error <= 1'b0;
          rx_bit_count <= 8'h0;
          if (!tx_enable && rx_dp == 1'b0 && rx_dm == 1'b1) begin
            rx_sync_detected <= 1'b0;
            nrzi_prev <= 1'b1;
            stuff_count <= 6'h0;
          end
        end

        RX_SYNC: begin
          rx_state_curr = rx_dp ? 1'b1 : 1'b0;

          if (rx_state_curr != nrzi_prev) begin
            rx_bit = 1'b0;
            nrzi_prev = rx_state_curr;
          end else begin
            rx_bit = 1'b1;
          end

          rx_shift_reg[rx_bit_count] <= rx_bit;
          rx_bit_count <= rx_bit_count + 8'h1;

          if (rx_bit_count == 8'h7) begin
            rx_sync_detected <= 1'b1;
            crc5_reg <= 5'h1F;
            crc16_reg <= 16'hFFFF;
          end
        end

        RX_DATA: begin
          rx_state_curr = rx_dp ? 1'b1 : 1'b0;

          if (rx_dp == 1'b0 && rx_dm == 1'b0) begin
            //EOP logic is handled by state transitions
          end else begin
            if (rx_state_curr != nrzi_prev) begin
              rx_bit = 1'b0;
              nrzi_prev = rx_state_curr;
              stuff_count <= 6'h0;
            end else begin
              rx_bit = 1'b1;
              stuff_count <= stuff_count + 6'h1;
            end

            if (stuff_count < 6'h6) begin
              rx_shift_reg[rx_bit_count] <= rx_bit;
              rx_bit_count <= rx_bit_count + 8'h1;

              if (rx_bit_count >= 8'd16) begin
                if (rx_shift_reg[11:8] == PID_DATA0) begin
                  crc16_reg <= crc16_next(crc16_reg, rx_bit);
                end else begin
                  crc5_reg <= crc5_next(crc5_reg, rx_bit);
                end
              end
            end
          end
        end

        RX_CRC: begin
          if (rx_shift_reg[11:8] == PID_DATA0) begin
            rx_crc_error <= (crc16_reg != `CRC16_RESIDUE);
          end else begin
            rx_crc_error <= (crc5_reg != `CRC5_RESIDUE);
          end
        end

        RX_EOP: begin
          rx_packet_valid <= 1'b1;
          rx_packet_pid <= pid_t'(rx_shift_reg[11:8]);
          if (rx_shift_reg[11:8] == PID_DATA0) begin
            rx_packet_data <= rx_shift_reg[79:16];
          end
        end
      endcase
    end
  end

  always_comb begin
    rw_next = rw_state;
    case (rw_state)
      RW_IDLE: begin
        if (task_start_rw) begin
          if (task_is_read) rw_next = RW_READ_ADDR;
          else rw_next = RW_WRITE_ADDR;
        end
      end
      RW_READ_ADDR: begin
        if (trans_done) begin
          if (trans_success) rw_next = RW_READ_DATA;
          else rw_next = RW_IDLE;
        end
      end
      RW_READ_DATA: begin
        if (trans_done) rw_next = RW_IDLE;
      end
      RW_WRITE_ADDR: begin
        if (trans_done) begin
          if (trans_success) rw_next = RW_WRITE_DATA;
          else rw_next = RW_IDLE;
        end
      end
      RW_WRITE_DATA: begin
        if (trans_done) rw_next = RW_IDLE;
      end
    endcase
  end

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
          end else if (rx_packet_pid == PID_NAK) begin
            if (retry_count >= `TX_RETRIES) proto_next = PROTO_ERROR;
            else proto_next = PROTO_SEND_TOKEN;
          end else begin
            // FIX: If data is corrupted (rx_crc_error), ignore it. 
            // Stay in PROTO_WAIT_DATA until the timeout expires.
            proto_next = PROTO_WAIT_DATA;
          end
        end else if (timeout_count >= `TIMEOUT) begin
          if (retry_count >= `TX_RETRIES) begin
            proto_next = PROTO_ERROR;
          end else begin
            proto_next = PROTO_SEND_TOKEN;
          end
        end
      end

      PROTO_SEND_ACK: begin
        if (packet_done) begin
          proto_next = PROTO_IDLE;
        end
      end

      PROTO_WAIT_ACK: begin
        if (rx_packet_valid) begin
          if (rx_packet_pid == PID_ACK) begin
            proto_next = PROTO_IDLE;
          end else if (rx_packet_pid == PID_NAK) begin
            if (retry_count >= `TX_RETRIES) proto_next = PROTO_ERROR;
            else proto_next = PROTO_SEND_TOKEN;
          end else begin
            // FIX: If the handshake response is garbled, ignore it.
            // Stay in PROTO_WAIT_ACK until timeout expires.
            proto_next = PROTO_WAIT_ACK;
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

  always_comb begin
    logic to_crc;
    to_crc = (eff_packet_pid == PID_OUT || eff_packet_pid == PID_IN || eff_packet_pid == PID_DATA0);
    
    tx_next = tx_state;

    case (tx_state)
      TX_IDLE: begin
        if (eff_start_packet) begin
          tx_next = TX_SYNC;
        end
      end

      TX_SYNC: begin
        tx_next = TX_DATA;
      end

      TX_DATA: begin
        if (tx_bit_count == 1 && !stuff_bit) begin
          if (tx_shift_reg[0] == 1'b1 && stuff_count == 6'h5) begin
            tx_next = TX_DATA; 
          end else begin
            tx_next = to_crc ? TX_CRC : TX_EOP;
          end
        end else if (tx_bit_count == 0 && stuff_bit) begin
          tx_next = to_crc ? TX_CRC : TX_EOP;
        end else if (tx_bit_count == 0 && !stuff_bit) begin
          tx_next = to_crc ? TX_CRC : TX_EOP;
        end
      end

      TX_CRC: begin
        if (crc_loaded && tx_bit_count == 1 && !stuff_bit) begin
          if (tx_shift_reg[0] == 1'b1 && stuff_count == 6'h5) begin
            tx_next = TX_CRC;
          end else begin
            tx_next = TX_EOP;
          end
        end else if (crc_loaded && tx_bit_count == 0 && stuff_bit) begin
          tx_next = TX_EOP;
        end else if (crc_loaded && tx_bit_count == 0 && !stuff_bit) begin
          tx_next = TX_EOP;
        end
      end

      TX_EOP: begin
        if (tx_bit_count == 8'h2) begin
          tx_next = TX_DONE;
        end
      end

      TX_DONE: begin
        tx_next = TX_IDLE;
      end
    endcase
  end

  always_comb begin
    rx_next = rx_state;

    case (rx_state)
      RX_IDLE: begin
        if (!tx_enable && rx_dp == 1'b0 && rx_dm == 1'b1) begin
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

  function automatic logic [4:0] crc5_next(input logic [4:0] crc, input logic bit_in);
    logic fb;
    fb = bit_in ^ crc[4];
    crc5_next = {crc[3:2], fb ^ crc[1], crc[0], fb};
  endfunction

  function automatic logic [15:0] crc16_next(input logic [15:0] crc, input logic bit_in);
    logic fb;
    fb = bit_in ^ crc[15];
    crc16_next = {fb ^ crc[14], crc[13:2], fb ^ crc[1], crc[0], fb};
  endfunction

  task prelabRequest();
    prelab_start <= 1'b1;
    prelab_pid <= PID_OUT;
    prelab_addr <= `DEVICE_ADDR;
    prelab_endp <= `ADDR_ENDP;
    wait(packet_done);
    prelab_start <= 1'b0;
  endtask : prelabRequest

  task readData
  ( input logic [15:0] mempage,
    output logic [63:0] data,
    output logic success);

    task_mempage <= mempage;
    task_is_read <= 1'b1;
    task_start_rw <= 1'b1;

    wait(fsm_rw_done);
    task_start_rw <= 1'b0;
    data = fsm_data_out;
    success = fsm_success;
  endtask : readData

  task writeData
  ( input logic [15:0] mempage,
    input logic [63:0] data,
    output logic success);

    task_mempage <= mempage;
    task_data_in <= data;
    task_is_read <= 1'b0;
    task_start_rw <= 1'b1;

    wait(fsm_rw_done);
    task_start_rw <= 1'b0;
    success = fsm_success;
  endtask : writeData

endmodule : USBHost