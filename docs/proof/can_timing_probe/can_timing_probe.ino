// CAN timing probe for the merged driver. Serial commands (115200):
//   n <nominal_bps>                 classic CAN at that rate
//   f <nominal_bps> <data_bps>      CAN FD with bit rate switching
//   g <index>                       begin_fd with a CAN_125K_500K.. speed constant
//   s <nominal_pm> [<data_pm>]      sample points for the next begin
//   x <n> [len]   send n frames     q <brp> <tseg1> <tseg2> <sjw>  override NBTP
//   b <n> [len] [ext] [byte]   send n identical frames back to back, so the
//                 frame has a known length in bits. id 0x555, or 0x15555555
//                 extended if ext is 1; payload is all <byte> (default 0x55)
//   k <secs> <interval_us> [len]    two-way soak test, prints soak_result
//   r  report received frames        p  protocol status / error counters
// After each begin it prints the chosen clock and timing registers and
// queues one frame. With no other node to ACK, the controller retransmits
// it continuously, which gives the scope a steady bit stream.
// GCLK1 stays on D5 (PA15) for clock reference.
#include <same51_can.h>

SAME51_CAN can;
static bool g_fd = false;

static void report(uint8_t ret) {
  Serial.print("begin -> "); Serial.println(ret == CAN_OK ? "CAN_OK" : "CAN_FAIL");
  Serial.print("clock_hz="); Serial.println(can.canClockHz());
  Serial.print("NBTP=0x"); Serial.print(CAN0->NBTP.reg, HEX);
  Serial.print(" DBTP=0x"); Serial.print(CAN0->DBTP.reg, HEX);
  Serial.print(" TDCR=0x"); Serial.print(CAN0->TDCR.reg, HEX);
  Serial.print(" CCCR=0x"); Serial.println(CAN0->CCCR.reg, HEX);
  const struct mcan_bit_timing *t[2] = {&can.mcan.timing, &can.mcan.timing_fd};
  const char *n[2] = {"nominal", "data"};
  for (int i = 0; i < 2; i++) {
    if (t[i]->brp == 0) continue;
    Serial.print(n[i]); Serial.print(": brp="); Serial.print(t[i]->brp);
    Serial.print(" tseg1="); Serial.print(t[i]->tseg1);
    Serial.print(" tseg2="); Serial.print(t[i]->tseg2);
    Serial.print(" sjw="); Serial.print(t[i]->sjw);
    Serial.print(" actual="); Serial.print(t[i]->actual_rate);
    Serial.print(" err_ppm="); Serial.print(t[i]->rate_err_ppm);
    Serial.print(" sp_pm="); Serial.print(t[i]->sample_point_pm);
    Serial.print(" tol_ppm="); Serial.println(mcan_osc_tolerance_ppm(t[i]));
  }
}

static void sendTest(bool fd) {
  uint8_t data[8] = {0x55, 0xAA, 0x0F, 0xF0, 0x00, 0xFF, 0x12, 0x34};
  uint8_t r = fd ? can.sendFdMsgBuf(0x123, 0, 8, data) : can.sendMsgBuf(0x123, 0, 8, data);
  Serial.print("send -> "); Serial.println(r);
}

void setup() {
  Serial.begin(115200);
  GCLK->GENCTRL[1].reg |= GCLK_GENCTRL_OE;          // GCLK1 on D5 as before
  while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_GENCTRL1) {}
  PORT->Group[0].PMUX[15 >> 1].bit.PMUXO = 0xC;
  PORT->Group[0].PINCFG[15].reg = PORT_PINCFG_PMUXEN | PORT_PINCFG_DRVSTR;
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  Serial.println("ready");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line[0];
  unsigned long a = 0, b = 0, c3 = 0, c4 = 0;
  sscanf(line.c_str() + 1, "%lu %lu %lu %lu", &a, &b, &c3, &c4);
  Serial.print("> "); Serial.println(line);
  if (c == 'p') {
    // PSR.LEC: 0 none, 1 stuff, 2 form, 3 ack, 4 bit1, 5 bit0, 6 crc, 7 no change
    uint32_t psr = CAN0->PSR.reg, ecr = CAN0->ECR.reg;
    Serial.print("PSR=0x"); Serial.print(psr, HEX);
    Serial.print(" LEC="); Serial.print(psr & 7);
    Serial.print(" ACT="); Serial.print((psr >> 3) & 3);
    Serial.print(" EP="); Serial.print((psr >> 5) & 1);
    Serial.print(" BO="); Serial.print((psr >> 7) & 1);
    Serial.print(" ECR=0x"); Serial.print(ecr, HEX);
    Serial.print(" TEC="); Serial.print(ecr & 0xFF);
    Serial.print(" REC="); Serial.print((ecr >> 8) & 0x7F);
    Serial.print(" CEL="); Serial.println((ecr >> 16) & 0xFF);
    Serial.print("TXFQS=0x"); Serial.print(CAN0->TXFQS.reg, HEX);
    Serial.print(" TXBRP=0x"); Serial.println(CAN0->TXBRP.reg, HEX);
    Serial.println("done");
    return;
  }
  if (c == 'r') {
    // Report frames received since the last 'r'
    uint32_t id; uint8_t ext, len, buf[64];
    int count = 0;
    while (can.readMsgBuf(&id, &ext, &len, buf) == CAN_OK) {
      if (count < 2) {
        Serial.print("rx id=0x"); Serial.print(id, HEX);
        Serial.print(" len="); Serial.print(len); Serial.print(" data=");
        for (int i = 0; i < len; i++) { if (buf[i] < 16) Serial.print('0'); Serial.print(buf[i], HEX); Serial.print(' '); }
        Serial.println();
      }
      count++;
    }
    Serial.print("rx count="); Serial.println(count);
    Serial.println("done");
    return;
  }
  if (c == 'x' || c == 'b') {
    // Send a frames back to back; FD frames carry b bytes (default 64).
    // 'x' varies the payload per frame, 'b' sends the same frame every time.
    const bool fixed = (c == 'b');
    const uint8_t txext = (fixed && c3) ? 1 : 0;
    const uint32_t txid = fixed ? (txext ? 0x15555555 : 0x555) : 0x300;
    const uint8_t fill = c4 ? (uint8_t)c4 : 0x55;
    uint8_t len = g_fd ? (b ? b : 64) : ((fixed && b && b < 8) ? b : 8);
    uint8_t data[64];
    uint32_t sent = 0, fails = 0;
    for (uint32_t i = 0; i < a; i++) {
      if (fixed) {
        memset(data, fill, len);
      } else {
        for (int k = 0; k < len; k++) data[k] = (uint8_t)(i * 7 + k * 13);
        data[0] = (uint8_t)i; data[1] = (uint8_t)(i >> 8);
      }
      uint32_t t0 = millis();
      uint8_t r;
      do {
        r = g_fd ? can.sendFdMsgBuf(txid, txext, len, data) : can.sendMsgBuf(txid, txext, len, data);
      } while (r != CAN_OK && millis() - t0 < 100);
      if (r == CAN_OK) sent++; else fails++;
    }
    uint32_t t0 = millis();
    while (CAN0->TXBRP.reg && millis() - t0 < 1000) {}
    Serial.print("tx sent="); Serial.print(sent); Serial.print(" fails="); Serial.print(fails);
    Serial.print(" pending=0x"); Serial.println(CAN0->TXBRP.reg, HEX);
    Serial.println("done");
    return;
  }
  if (c == 'q') {
    // Override nominal timing (values in TQ, as in struct mcan_bit_timing)
    mcan_disable(&can.mcan);
    mcan_reconfigure(&can.mcan);
    CAN0->NBTP.reg = CAN_NBTP_NBRP(a - 1) | CAN_NBTP_NTSEG1(b - 1)
                   | CAN_NBTP_NTSEG2(c3 - 1) | CAN_NBTP_NSJW(c4 - 1);
    mcan_enable(&can.mcan);
    while (CAN0->CCCR.reg & CAN_CCCR_INIT) {}
    Serial.print("NBTP=0x"); Serial.println(CAN0->NBTP.reg, HEX);
    Serial.println("done");
    return;
  }
  if (c == 'k') {
    // Soak: k <seconds> <interval_us> <len>
    // Send a frame every interval (id 0x300, data[0..1] = sequence,
    // data[k] = seq*7 + k*13) while receiving and checking the PCAN's frames
    // (id 0x400, data[0..1] = sequence, data[k] = seq*31 + k).
    const uint32_t secs = a, interval = b ? b : 1000;
    const uint8_t len = g_fd ? (c3 ? c3 : 64) : 8;
    uint8_t data[64], rbuf[64];
    uint32_t rx_id0; uint8_t rx_ext0, rx_len0;
    uint32_t sent = 0, txfull = 0, rx_ok = 0, rx_bad = 0, rx_lost = 0, rx_dup = 0, rx_other = 0;
    uint32_t cel = 0, lec_err = 0, dlec_err = 0, busoff = 0, max_tec = 0, max_rec = 0, fifo_lost = 0;
    uint16_t txseq = 0, rxexp = 0; bool rxfirst = true;
    uint16_t lost_at[8]; uint8_t lost_n[8]; uint8_t nlost = 0;
    uint32_t t_end = millis() + secs * 1000, next = micros(), t_poll = millis(), t_beat = millis();
    (void)CAN0->ECR.reg; (void)CAN0->PSR.reg;                 // clear CEL / LEC
    while (can.readMsgBuf(&rx_id0, &rx_ext0, &rx_len0, rbuf) == CAN_OK) {}  // flush stale frames
    CAN0->IR.reg = CAN_IR_RF0L;                               // clear 'FIFO 0 message lost'
    Serial.println("soak_start");
    while ((int32_t)(millis() - t_end) < 0) {
      if ((int32_t)(micros() - next) >= 0) {
        data[0] = (uint8_t)txseq; data[1] = (uint8_t)(txseq >> 8);
        for (int k = 2; k < len; k++) data[k] = (uint8_t)(txseq * 7 + k * 13);
        uint8_t r = g_fd ? can.sendFdMsgBuf(0x300, 0, len, data) : can.sendMsgBuf(0x300, 0, len, data);
        if (r == CAN_OK) { txseq++; sent++; next += interval; }
        else txfull++;
        if ((int32_t)(micros() - next) > 200000) next = micros();  // don't burst after a stall
      }
      uint32_t id; uint8_t ext, rlen;
      while (can.readMsgBuf(&id, &ext, &rlen, rbuf) == CAN_OK) {
        if (id != 0x400 || ext) { rx_other++; continue; }
        uint16_t seq = rbuf[0] | (rbuf[1] << 8);
        bool good = (rlen == len);
        for (int k = 2; good && k < rlen; k++) good = rbuf[k] == (uint8_t)(seq * 31 + k);
        if (!good) { rx_bad++; continue; }
        if (!rxfirst) {
          uint16_t gap = (uint16_t)(seq - rxexp);
          if (gap == 0xFFFF) { rx_dup++; continue; }
          if (gap < 0x8000) {
            if (gap && nlost < 8) { lost_at[nlost] = rxexp; lost_n[nlost] = gap > 255 ? 255 : gap; nlost++; }
            rx_lost += gap;
          } else { rx_dup++; continue; }
        }
        rxfirst = false; rxexp = seq + 1; rx_ok++;
      }
      if (millis() - t_poll >= 20) {
        t_poll = millis();
        uint32_t ecr = CAN0->ECR.reg, psr = CAN0->PSR.reg;
        cel += (ecr >> 16) & 0xFF;
        if ((ecr & 0xFF) > max_tec) max_tec = ecr & 0xFF;
        if (((ecr >> 8) & 0x7F) > max_rec) max_rec = (ecr >> 8) & 0x7F;
        uint8_t lec = psr & 7, dlec = (psr >> 8) & 7;
        if (lec >= 1 && lec <= 6) lec_err++;
        if (dlec >= 1 && dlec <= 6) dlec_err++;
        if (psr & (1u << 7)) { busoff++; mcan_enable(&can.mcan); }  // start recovery
        if (CAN0->IR.reg & CAN_IR_RF0L) { fifo_lost++; CAN0->IR.reg = CAN_IR_RF0L; }
      }
      if (millis() - t_beat >= 10000) { t_beat = millis(); Serial.print("soak sent="); Serial.println(sent); }
    }
    uint32_t t0 = millis();
    while (CAN0->TXBRP.reg && millis() - t0 < 500) {}
    delay(50);
    uint32_t id; uint8_t ext, rlen;
    while (can.readMsgBuf(&id, &ext, &rlen, rbuf) == CAN_OK) {
      if (id != 0x400) continue;
      uint16_t seq = rbuf[0] | (rbuf[1] << 8);
      if (!rxfirst) { uint16_t gap = (uint16_t)(seq - rxexp); if (gap < 0x8000) rx_lost += gap; }
      rxfirst = false; rxexp = seq + 1; rx_ok++;
    }
    uint32_t ecr = CAN0->ECR.reg; cel += (ecr >> 16) & 0xFF;
    Serial.print("soak_result sent="); Serial.print(sent);
    Serial.print(" txfull="); Serial.print(txfull);
    Serial.print(" rx_ok="); Serial.print(rx_ok);
    Serial.print(" rx_bad="); Serial.print(rx_bad);
    Serial.print(" rx_lost="); Serial.print(rx_lost);
    Serial.print(" rx_dup="); Serial.print(rx_dup);
    Serial.print(" rx_other="); Serial.print(rx_other);
    Serial.print(" cel="); Serial.print(cel);
    Serial.print(" lec_err="); Serial.print(lec_err);
    Serial.print(" dlec_err="); Serial.print(dlec_err);
    Serial.print(" busoff="); Serial.print(busoff);
    Serial.print(" max_tec="); Serial.print(max_tec);
    Serial.print(" max_rec="); Serial.print(max_rec);
    Serial.print(" fifo_lost="); Serial.println(fifo_lost);
    for (uint8_t i = 0; i < nlost; i++) { Serial.print("lost_seq="); Serial.print(lost_at[i]); Serial.print(" count="); Serial.println(lost_n[i]); }
    Serial.println("done");
    return;
  }
  memset(&can.mcan, 0, sizeof(can.mcan));
  if (c == 'n') {
    g_fd = false;
    uint8_t r = can.begin(MCP_ANY, a, MCAN_MODE_CAN);
    report(r);
    if (r == CAN_OK) sendTest(false);
  } else if (c == 'f') {
    g_fd = true;
    uint8_t r = can.begin_fd(MCP_ANY, a, b, MCAN_MODE_EXT_LEN_DUAL_RATE);
    report(r);
    if (r == CAN_OK) sendTest(true);
  } else if (c == 'g') {
    g_fd = true;
    uint8_t r = can.begin_fd(MCP_ANY, a, MCAN_MODE_EXT_LEN_DUAL_RATE);
    report(r);
  } else if (c == 's') {
    can.setSamplePoint(a, b);
    Serial.println("sample points set");
  }
  Serial.println("done");
}
