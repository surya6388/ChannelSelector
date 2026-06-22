// ============================================================
//  TX_MGNREGA.ino  –  TRANSMITTER
//  MGNREGA Dual-Radio Redundant LoRa System
//
//  HOW TO USE:
//    Open Serial Monitor at 115200 baud.
//    Type a message and press Enter:
//      Format:  <site_id>:<your message text>
//      Example: MH042:Attendance 47 workers, GPS 19.23N 74.11E
//    The system will send it on the active radio, wait for ACK,
//    and automatically failover to the other radio if no ACK comes.
//
//  Manual override (once button wired to GPIO 4):
//    Type  FORCE:SX   to force SX1278
//    Type  FORCE:RYLR to force RYLR896
//    Type  FORCE:AUTO to return to automatic mode
// ============================================================

#include <SPI.h>
#include <LoRa.h>          // Sandeep Mistry
#include <HardwareSerial.h>
#include "../common_config.h"

// ─── Globals ────────────────────────────────────────────────
HardwareSerial rylrSerial(1);

bool sx1278_ok  = false;
bool rylr_ok    = false;

RadioID activeRadio   = RADIO_NONE;
RadioID overrideRadio = RADIO_NONE;  // RADIO_NONE = auto

uint16_t seqNum = 0;

// Pending-ACK state
bool     waitingAck    = false;
uint16_t pendingSeq    = 0;
uint32_t ackDeadline   = 0;
uint8_t  retryCount    = 0;
String   pendingMsg    = "";   // full wire-format string, ready to resend

// Input buffer from Serial
String inputBuffer = "";

// ─── Forward declarations ───────────────────────────────────
bool  initSX1278();
bool  initRYLR();
bool  sendViaSX1278(const String& msg);
bool  sendViaRYLR(const String& msg);
bool  sendOnActive(const String& msg);
void  switchToOther();
void  processSerialInput();
void  processRYLRReceive();
void  processSX1278Receive();
void  handleAckTimeout();
void  handleOverrideButton();
void  buildAndSend(const String& siteId, const String& payload);
bool  parseACK(const String& line, uint16_t& outSeq);
void  selectBestRadio();

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n========================================");
  Serial.println("  MGNREGA LoRa TX  –  Dual Radio");
  Serial.println("========================================");

  // Override button (future use)
  pinMode(OVERRIDE_BTN_PIN, INPUT_PULLUP);

  // Init both radios
  sx1278_ok = initSX1278();
  rylr_ok   = initRYLR();

  if (!sx1278_ok && !rylr_ok) {
    Serial.println("[FATAL] Both radios failed init. Check wiring!");
    while (true) delay(1000);
  }

  selectBestRadio();

  Serial.println("\n── Ready ──────────────────────────────");
  Serial.println("Type  <siteID>:<message>  then Enter to send.");
  Serial.println("E.g.  MH042:Attendance 47, site OK");
  Serial.println("Type  FORCE:SX / FORCE:RYLR / FORCE:AUTO  to override radio.");
  Serial.println("Active radio: " + String(radioName(activeRadio)));
  Serial.println("────────────────────────────────────────\n");
}

// ============================================================
void loop() {
  processSerialInput();
  processSX1278Receive();   // non-blocking
  processRYLRReceive();     // non-blocking
  handleAckTimeout();
  handleOverrideButton();
}

// ─── Radio initialisation ───────────────────────────────────

bool initSX1278() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(SX1278_FREQ)) {
    Serial.println("[SX1278] Init FAILED");
    return false;
  }
  LoRa.setSpreadingFactor(SX1278_SF);
  LoRa.setSignalBandwidth(SX1278_BW);
  LoRa.setCodingRate4(SX1278_CR);
  LoRa.setPreambleLength(SX1278_PREAMBLE);
  LoRa.setSyncWord(0x12);   // private network
  Serial.println("[SX1278] Init OK  (433 MHz, SF10, BW125)");
  return true;
}

bool initRYLR() {
  rylrSerial.begin(RYLR_BAUD, SERIAL_8N1, RYLR_RX_PIN, RYLR_TX_PIN);
  delay(500);

  // Flush any boot noise
  while (rylrSerial.available()) rylrSerial.read();

  // Configure module
  auto atCmd = [&](const String& cmd) -> bool {
    rylrSerial.println(cmd);
    uint32_t t = millis();
    String resp = "";
    while (millis() - t < 1500) {
      if (rylrSerial.available()) {
        char c = rylrSerial.read();
        resp += c;
        if (resp.indexOf("+OK") >= 0) return true;
        if (resp.indexOf("ERR") >= 0) return false;
      }
    }
    return false;
  };

  bool ok = true;
  ok &= atCmd("AT+ADDRESS=" + String(RYLR_ADDR_TX));
  ok &= atCmd("AT+NETWORKID=" + String(RYLR_NETWORK_ID));
  ok &= atCmd("AT+BAND=" + String(RYLR_BAND));
  ok &= atCmd("AT+PARAMETER=" + String(RYLR_PARAM));

  if (ok) {
    Serial.println("[RYLR896] Init OK  (addr=" + String(RYLR_ADDR_TX) + ", net=" + String(RYLR_NETWORK_ID) + ")");
  } else {
    Serial.println("[RYLR896] Init FAILED (some AT commands rejected)");
  }
  return ok;
}

// ─── Radio selection ────────────────────────────────────────

void selectBestRadio() {
  if (overrideRadio != RADIO_NONE) {
    activeRadio = overrideRadio;
    return;
  }
  if (sx1278_ok)      activeRadio = RADIO_SX1278;
  else if (rylr_ok)   activeRadio = RADIO_RYLR;
  else                activeRadio = RADIO_NONE;
}

void switchToOther() {
  RadioID candidate = (activeRadio == RADIO_SX1278) ? RADIO_RYLR : RADIO_SX1278;
  bool candidateOk  = (candidate == RADIO_SX1278) ? sx1278_ok : rylr_ok;

  if (!candidateOk) {
    Serial.println("[FAILOVER] Other radio also unavailable. Stuck on " + String(radioName(activeRadio)));
    return;
  }
  Serial.println("[FAILOVER] Switching from " + String(radioName(activeRadio))
                 + " → " + String(radioName(candidate)));
  activeRadio = candidate;
}

// ─── Sending ────────────────────────────────────────────────

bool sendViaSX1278(const String& msg) {
  LoRa.beginPacket();
  LoRa.print(msg);
  return LoRa.endPacket();   // returns 1 on success
}

bool sendViaRYLR(const String& msg) {
  String cmd = "AT+SEND=" + String(RYLR_ADDR_RX) + ","
               + String(msg.length()) + "," + msg;
  rylrSerial.println(cmd);

  // Wait briefly for +OK
  uint32_t t = millis();
  String resp = "";
  while (millis() - t < 1500) {
    if (rylrSerial.available()) {
      resp += (char)rylrSerial.read();
      if (resp.indexOf("+OK") >= 0) return true;
      if (resp.indexOf("ERR") >= 0) return false;
    }
  }
  return false;   // no +OK = treat as failure
}

bool sendOnActive(const String& msg) {
  bool sent = false;
  if (activeRadio == RADIO_SX1278) {
    sent = sendViaSX1278(msg);
  } else if (activeRadio == RADIO_RYLR) {
    sent = sendViaRYLR(msg);
  }
  return sent;
}

// ─── Build message & send ───────────────────────────────────

void buildAndSend(const String& siteId, const String& payload) {
  if (waitingAck) {
    Serial.println("[TX] Still waiting for ACK on seq " + String(pendingSeq) + ". Please wait.");
    return;
  }

  seqNum++;
  String wireMsg = String(MSG_PREFIX) + "," + String(seqNum)
                   + "," + siteId + "," + payload;

  if (wireMsg.length() > MAX_PAYLOAD + 20) {
    Serial.println("[TX] Message too long! Max payload ~" + String(MAX_PAYLOAD) + " chars.");
    return;
  }

  Serial.println("[TX] Sending via " + String(radioName(activeRadio))
                 + "  seq=" + String(seqNum));
  Serial.println("     → " + wireMsg);

  bool sent = sendOnActive(wireMsg);

  if (!sent) {
    Serial.println("[TX] Send failed on " + String(radioName(activeRadio)) + ", trying other radio…");
    switchToOther();
    sent = sendOnActive(wireMsg);
    if (!sent) {
      Serial.println("[TX] Both radios failed to send. Check hardware.");
      return;
    }
  }

  // Arm ACK watchdog
  pendingSeq   = seqNum;
  pendingMsg   = wireMsg;
  ackDeadline  = millis() + ACK_TIMEOUT_MS;
  retryCount   = 0;
  waitingAck   = true;

  Serial.println("[TX] Sent. Waiting for ACK (timeout " + String(ACK_TIMEOUT_MS) + " ms)…");
}

// ─── ACK timeout / retry / failover ────────────────────────

void handleAckTimeout() {
  if (!waitingAck) return;
  if (millis() < ackDeadline) return;

  // Timeout expired
  retryCount++;
  Serial.println("[TX] ACK timeout! seq=" + String(pendingSeq)
                 + "  attempt " + String(retryCount) + "/" + String(ACK_RETRY_MAX));

  if (retryCount >= ACK_RETRY_MAX) {
    Serial.println("[FAILOVER] Max retries on " + String(radioName(activeRadio)) + ". Switching radio…");
    switchToOther();
    retryCount = 0;
  }

  // Retry send on (possibly new) active radio
  Serial.println("[TX] Retrying on " + String(radioName(activeRadio)) + "…");
  bool sent = sendOnActive(pendingMsg);
  if (sent) {
    ackDeadline = millis() + ACK_TIMEOUT_MS;
  } else {
    Serial.println("[TX] Retry send failed too. Will try again next timeout.");
    ackDeadline = millis() + ACK_TIMEOUT_MS;
  }
}

// ─── Receive ACK via SX1278 ────────────────────────────────

void processSX1278Receive() {
  if (!sx1278_ok) return;
  int pktSize = LoRa.parsePacket();
  if (pktSize == 0) return;

  String line = "";
  while (LoRa.available()) line += (char)LoRa.read();
  int rssi = LoRa.packetRssi();

  Serial.println("[SX1278] RX: \"" + line + "\"  RSSI=" + String(rssi) + " dBm");

  uint16_t ackSeq = 0;
  if (parseACK(line, ackSeq)) {
    if (waitingAck && ackSeq == pendingSeq) {
      Serial.println("[TX] ✓ ACK received via SX1278  seq=" + String(ackSeq));
      waitingAck = false;
      // If we received ACK on SX1278 but active is RYLR, optionally switch back
      if (activeRadio != RADIO_SX1278 && overrideRadio == RADIO_NONE && sx1278_ok) {
        Serial.println("[TX] Primary radio (SX1278) is alive – switching back.");
        activeRadio = RADIO_SX1278;
      }
    }
  }
}

// ─── Receive ACK via RYLR896 ───────────────────────────────

void processRYLRReceive() {
  if (!rylr_ok) return;
  if (!rylrSerial.available()) return;

  static String rylrBuf = "";
  while (rylrSerial.available()) {
    char c = rylrSerial.read();
    if (c == '\n') {
      rylrBuf.trim();
      if (rylrBuf.length() > 0) {
        // RYLR recv format: +RCV=<addr>,<len>,<data>,<rssi>,<snr>
        if (rylrBuf.startsWith("+RCV=")) {
          int firstComma  = rylrBuf.indexOf(',');
          int secondComma = rylrBuf.indexOf(',', firstComma + 1);
          int thirdComma  = rylrBuf.indexOf(',', secondComma + 1);
          if (secondComma > 0 && thirdComma > 0) {
            String data = rylrBuf.substring(secondComma + 1, thirdComma);
            // data starts with length value, skip to actual content
            int dataComma = data.indexOf(',');
            String content = (dataComma >= 0) ? data.substring(dataComma + 1) : data;

            String rssiSnr = rylrBuf.substring(thirdComma + 1);
            Serial.println("[RYLR896] RX: \"" + content + "\"  " + rssiSnr);

            uint16_t ackSeq = 0;
            if (parseACK(content, ackSeq)) {
              if (waitingAck && ackSeq == pendingSeq) {
                Serial.println("[TX] ✓ ACK received via RYLR896  seq=" + String(ackSeq));
                waitingAck = false;
              }
            }
          }
        }
        rylrBuf = "";
      }
    } else if (c != '\r') {
      rylrBuf += c;
    }
  }
}

// ─── Parse ACK packet ───────────────────────────────────────

bool parseACK(const String& line, uint16_t& outSeq) {
  // Format: ACK,<seq>
  if (!line.startsWith(ACK_PREFIX)) return false;
  int comma = line.indexOf(',');
  if (comma < 0) return false;
  outSeq = (uint16_t)line.substring(comma + 1).toInt();
  return true;
}

// ─── Serial input parser ────────────────────────────────────

void processSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      inputBuffer.trim();
      if (inputBuffer.length() == 0) {
        inputBuffer = "";
        return;
      }

      // ── Override commands ──
      if (inputBuffer.equalsIgnoreCase("FORCE:SX")) {
        if (sx1278_ok) {
          overrideRadio = RADIO_SX1278;
          activeRadio   = RADIO_SX1278;
          Serial.println("[OVERRIDE] Forced to SX1278.");
        } else {
          Serial.println("[OVERRIDE] SX1278 not available.");
        }
        inputBuffer = "";
        return;
      }
      if (inputBuffer.equalsIgnoreCase("FORCE:RYLR")) {
        if (rylr_ok) {
          overrideRadio = RADIO_RYLR;
          activeRadio   = RADIO_RYLR;
          Serial.println("[OVERRIDE] Forced to RYLR896.");
        } else {
          Serial.println("[OVERRIDE] RYLR896 not available.");
        }
        inputBuffer = "";
        return;
      }
      if (inputBuffer.equalsIgnoreCase("FORCE:AUTO")) {
        overrideRadio = RADIO_NONE;
        selectBestRadio();
        Serial.println("[OVERRIDE] Auto mode. Active: " + String(radioName(activeRadio)));
        inputBuffer = "";
        return;
      }
      if (inputBuffer.equalsIgnoreCase("STATUS")) {
        Serial.println("[STATUS] SX1278=" + String(sx1278_ok?"OK":"FAIL")
                     + "  RYLR=" + String(rylr_ok?"OK":"FAIL")
                     + "  Active=" + String(radioName(activeRadio))
                     + "  Override=" + String(radioName(overrideRadio))
                     + "  WaitACK=" + String(waitingAck?"YES":"NO")
                     + "  seq=" + String(seqNum));
        inputBuffer = "";
        return;
      }

      // ── Message: siteID:payload ──
      int colon = inputBuffer.indexOf(':');
      if (colon <= 0) {
        Serial.println("[TX] Format: <siteID>:<message>  e.g.  MH042:Attendance 47");
        inputBuffer = "";
        return;
      }
      String siteId  = inputBuffer.substring(0, colon);
      String payload = inputBuffer.substring(colon + 1);
      siteId.trim();
      payload.trim();

      if (siteId.length() == 0 || payload.length() == 0) {
        Serial.println("[TX] Site ID or message is empty.");
        inputBuffer = "";
        return;
      }

      buildAndSend(siteId, payload);
      inputBuffer = "";

    } else {
      inputBuffer += c;
    }
  }
}

// ─── Manual override button (wired later) ───────────────────

void handleOverrideButton() {
  // GPIO 4 not wired yet – placeholder
  // When wired: press cycles  AUTO → SX1278 → RYLR896 → AUTO
  // static bool lastState = HIGH;
  // bool state = digitalRead(OVERRIDE_BTN_PIN);
  // if (lastState == HIGH && state == LOW) { ... cycle ... }
  // lastState = state;
}
