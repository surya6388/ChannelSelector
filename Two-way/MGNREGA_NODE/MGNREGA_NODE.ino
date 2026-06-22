// ============================================================
//  MGNREGA_NODE.ino  –  BIDIRECTIONAL NODE
//  Flash this SAME sketch on BOTH ESP32-S3 boards.
//
//  On startup, Serial Monitor will ask:
//    Press T = This board is TRANSMITTER
//    Press R = This board is RECEIVER
//
//  TX mode: type  <siteID>:<message>  to send
//  RX mode: listens and prints received messages, sends ACK
//
//  Mid-session commands (both modes):
//    SWITCH   → swap role (TX↔RX) without reflashing
//    FORCE:SX   → lock to SX1278
//    FORCE:RYLR → lock to RYLR896
//    FORCE:AUTO → automatic failover
//    STATUS     → show radio + role info
// ============================================================

#include <SPI.h>
#include <LoRa.h>
#include <HardwareSerial.h>

// ─── Pin config ─────────────────────────────────────────────
#define LORA_SCK    12
#define LORA_MISO   13
#define LORA_MOSI   11
#define LORA_CS     10
#define LORA_RST     9
#define LORA_DIO0    8

#define RYLR_RX_PIN 18
#define RYLR_TX_PIN 17
#define RYLR_BAUD   115200

#define OVERRIDE_BTN_PIN 4

// ─── Network config ─────────────────────────────────────────
#define RYLR_NETWORK_ID  5
#define RYLR_BAND        "433000000"
#define RYLR_PARAM       "10,7,1,7"
#define SX1278_FREQ      433E6
#define SX1278_SF        10
#define SX1278_BW        125E3
#define SX1278_CR        5
#define SX1278_PREAMBLE  8

// ─── Timing ─────────────────────────────────────────────────
#define ACK_TIMEOUT_MS  4000
#define ACK_RETRY_MAX   2

// ─── Message format ─────────────────────────────────────────
#define MSG_PREFIX  "MSG"
#define ACK_PREFIX  "ACK"
#define MAX_PAYLOAD 100

// RYLR addresses — the two boards always use 1 and 2.
// Whichever is TX uses addr 1, RX uses addr 2. On SWITCH, they swap.
#define ADDR_TX  1
#define ADDR_RX  2

// ─── Radio ID ───────────────────────────────────────────────
typedef enum { RADIO_NONE=0, RADIO_SX1278=1, RADIO_RYLR=2 } RadioID;
const char* radioName(RadioID r){
  switch(r){ case RADIO_SX1278: return "SX1278"; case RADIO_RYLR: return "RYLR896"; default: return "NONE"; }
}

// ─── Role ───────────────────────────────────────────────────
typedef enum { ROLE_UNSET=0, ROLE_TX=1, ROLE_RX=2 } NodeRole;

// ─── Globals ────────────────────────────────────────────────
HardwareSerial rylrSerial(1);

bool     sx1278_ok    = false;
bool     rylr_ok      = false;
RadioID  activeRadio  = RADIO_NONE;
RadioID  overrideRadio= RADIO_NONE;
NodeRole role         = ROLE_UNSET;

// TX state
uint16_t seqNum       = 0;
bool     waitingAck   = false;
uint16_t pendingSeq   = 0;
uint32_t ackDeadline  = 0;
uint8_t  retryCount   = 0;
String   pendingMsg   = "";

// RX duplicate suppression
#define ACK_HISTORY 8
uint16_t ackHistory[ACK_HISTORY];
uint8_t  ackHistIdx = 0;

// Serial input
String inputBuffer = "";

// ─── Forward declarations ───────────────────────────────────
bool   initSX1278();
bool   initRYLR(uint8_t myAddr);
void   selectBestRadio();
void   switchToOther();
bool   sendViaSX1278(const String& msg);
bool   sendViaRYLR(const String& msg, uint8_t destAddr);
bool   sendOnActive(const String& msg, uint8_t destAddr);
void   buildAndSend(const String& siteId, const String& payload);
void   handleAckTimeout();
void   processSX1278Receive();
void   processRYLRReceive();
void   handleIncomingMessage(const String& raw, RadioID via);
void   sendACKviaSX1278(uint16_t seq);
void   sendACKviaRYLR(uint16_t seq, uint8_t destAddr);
bool   parseMSG(const String& raw, uint16_t& seq, String& siteId, String& payload);
bool   parseACK(const String& line, uint16_t& outSeq);
bool   alreadyAckd(uint16_t seq);
void   recordAck(uint16_t seq);
void   processSerialInput();
void   applyRole(NodeRole newRole);
void   printHelp();
void   printStatus();

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(600);
  memset(ackHistory, 0xFF, sizeof(ackHistory));
  pinMode(OVERRIDE_BTN_PIN, INPUT_PULLUP);

  Serial.println("\n╔══════════════════════════════════════╗");
  Serial.println("║  MGNREGA LoRa  –  Bidirectional Node ║");
  Serial.println("╚══════════════════════════════════════╝");

  // Init both radios (use TX addr temporarily; will re-init RYLR after role select)
  sx1278_ok = initSX1278();
  rylr_ok   = initRYLR(ADDR_TX);   // temporary addr, fixed after role chosen

  if (!sx1278_ok && !rylr_ok) {
    Serial.println("[FATAL] Both radios failed. Check wiring!");
    while (true) delay(1000);
  }

  selectBestRadio();

  // ── Role selection prompt ──
  Serial.println("\n┌──────────────────────────────────────┐");
  Serial.println("│  SELECT ROLE for this board:          │");
  Serial.println("│                                       │");
  Serial.println("│   Press  T  →  TRANSMITTER (sender)  │");
  Serial.println("│   Press  R  →  RECEIVER   (listener) │");
  Serial.println("└──────────────────────────────────────┘");

  // Wait for T or R
  while (true) {
    if (Serial.available()) {
      char c = toupper(Serial.read());
      if (c == 'T') { applyRole(ROLE_TX); break; }
      if (c == 'R') { applyRole(ROLE_RX); break; }
    }
  }
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  processSerialInput();
  processSX1278Receive();
  processRYLRReceive();
  if (role == ROLE_TX) handleAckTimeout();
}

// ─── Apply role ─────────────────────────────────────────────

void applyRole(NodeRole newRole) {
  role = newRole;

  // Re-init RYLR with correct address for this role
  uint8_t myAddr   = (role == ROLE_TX) ? ADDR_TX : ADDR_RX;
  if (rylr_ok) {
    rylr_ok = initRYLR(myAddr);
  }

  Serial.println("\n══════════════════════════════════════");
  if (role == ROLE_TX) {
    Serial.println("  MODE: TRANSMITTER");
    Serial.println("  RYLR addr: " + String(ADDR_TX) + "  →  sends to addr " + String(ADDR_RX));
  } else {
    Serial.println("  MODE: RECEIVER");
    Serial.println("  RYLR addr: " + String(ADDR_RX) + "  →  ACKs to addr " + String(ADDR_TX));
  }
  Serial.println("  Active radio: " + String(radioName(activeRadio)));
  Serial.println("══════════════════════════════════════");
  printHelp();
}

void printHelp() {
  if (role == ROLE_TX) {
    Serial.println("\nSend:  <siteID>:<message>");
    Serial.println("e.g.   MH042:Attendance 47 workers, site OK");
  } else {
    Serial.println("\nListening for messages on both radios…");
  }
  Serial.println("Commands: SWITCH | FORCE:SX | FORCE:RYLR | FORCE:AUTO | STATUS\n");
}

// ─── Radio init ─────────────────────────────────────────────

bool initSX1278() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(SX1278_FREQ)) { Serial.println("[SX1278] Init FAILED"); return false; }
  LoRa.setSpreadingFactor(SX1278_SF);
  LoRa.setSignalBandwidth(SX1278_BW);
  LoRa.setCodingRate4(SX1278_CR);
  LoRa.setPreambleLength(SX1278_PREAMBLE);
  LoRa.setSyncWord(0x12);
  Serial.println("[SX1278] Init OK");
  return true;
}

bool initRYLR(uint8_t myAddr) {
  rylrSerial.begin(RYLR_BAUD, SERIAL_8N1, RYLR_RX_PIN, RYLR_TX_PIN);
  delay(400);
  while (rylrSerial.available()) rylrSerial.read();

  auto atCmd = [&](const String& cmd) -> bool {
    rylrSerial.println(cmd);
    uint32_t t = millis(); String resp = "";
    while (millis() - t < 1500) {
      if (rylrSerial.available()) {
        resp += (char)rylrSerial.read();
        if (resp.indexOf("+OK") >= 0) return true;
        if (resp.indexOf("ERR") >= 0) return false;
      }
    }
    return false;
  };

  bool ok = true;
  ok &= atCmd("AT+ADDRESS=" + String(myAddr));
  ok &= atCmd("AT+NETWORKID=" + String(RYLR_NETWORK_ID));
  ok &= atCmd("AT+BAND=" + String(RYLR_BAND));
  ok &= atCmd("AT+PARAMETER=" + String(RYLR_PARAM));

  Serial.println(ok ? "[RYLR896] Init OK  (addr=" + String(myAddr) + ")"
                    : "[RYLR896] Init FAILED");
  return ok;
}

// ─── Radio selection / failover ─────────────────────────────

void selectBestRadio() {
  if (overrideRadio != RADIO_NONE) { activeRadio = overrideRadio; return; }
  if (sx1278_ok)     activeRadio = RADIO_SX1278;
  else if (rylr_ok)  activeRadio = RADIO_RYLR;
  else               activeRadio = RADIO_NONE;
}

void switchToOther() {
  RadioID candidate  = (activeRadio == RADIO_SX1278) ? RADIO_RYLR : RADIO_SX1278;
  bool    candOk     = (candidate == RADIO_SX1278) ? sx1278_ok : rylr_ok;
  if (!candOk) { Serial.println("[FAILOVER] Other radio unavailable."); return; }
  Serial.println("[FAILOVER] " + String(radioName(activeRadio)) + " → " + String(radioName(candidate)));
  activeRadio = candidate;
}

// ─── TX: send ───────────────────────────────────────────────

bool sendViaSX1278(const String& msg) {
  LoRa.beginPacket(); LoRa.print(msg); return LoRa.endPacket();
}

bool sendViaRYLR(const String& msg, uint8_t destAddr) {
  String cmd = "AT+SEND=" + String(destAddr) + "," + String(msg.length()) + "," + msg;
  rylrSerial.println(cmd);
  uint32_t t = millis(); String resp = "";
  while (millis() - t < 1500) {
    if (rylrSerial.available()) {
      resp += (char)rylrSerial.read();
      if (resp.indexOf("+OK") >= 0) return true;
      if (resp.indexOf("ERR") >= 0) return false;
    }
  }
  return false;
}

bool sendOnActive(const String& msg, uint8_t destAddr) {
  if (activeRadio == RADIO_SX1278) return sendViaSX1278(msg);
  if (activeRadio == RADIO_RYLR)   return sendViaRYLR(msg, destAddr);
  return false;
}

void buildAndSend(const String& siteId, const String& payload) {
  if (waitingAck) {
    Serial.println("[TX] Still waiting for ACK on seq " + String(pendingSeq) + ". Please wait.");
    return;
  }
  seqNum++;
  String wireMsg = String(MSG_PREFIX) + "," + String(seqNum) + "," + siteId + "," + payload;
  if (wireMsg.length() > MAX_PAYLOAD + 20) { Serial.println("[TX] Message too long!"); return; }

  uint8_t destAddr = ADDR_RX;

  Serial.println("[TX] Sending via " + String(radioName(activeRadio)) + "  seq=" + String(seqNum));
  Serial.println("     → " + wireMsg);

  bool sent = sendOnActive(wireMsg, destAddr);
  if (!sent) {
    Serial.println("[TX] Failed on " + String(radioName(activeRadio)) + ", trying other…");
    switchToOther();
    sent = sendOnActive(wireMsg, destAddr);
    if (!sent) { Serial.println("[TX] Both radios failed to send."); return; }
  }

  pendingSeq  = seqNum;
  pendingMsg  = wireMsg;
  ackDeadline = millis() + ACK_TIMEOUT_MS;
  retryCount  = 0;
  waitingAck  = true;
  Serial.println("[TX] Waiting for ACK…");
}

void handleAckTimeout() {
  if (!waitingAck || millis() < ackDeadline) return;
  retryCount++;
  Serial.println("[TX] ACK timeout! seq=" + String(pendingSeq) + " attempt " + String(retryCount));
  if (retryCount >= ACK_RETRY_MAX) { switchToOther(); retryCount = 0; }
  sendOnActive(pendingMsg, ADDR_RX);
  ackDeadline = millis() + ACK_TIMEOUT_MS;
}

// ─── RX: ACK senders ────────────────────────────────────────

void sendACKviaSX1278(uint16_t seq) {
  String ack = String(ACK_PREFIX) + "," + String(seq);
  LoRa.beginPacket(); LoRa.print(ack); LoRa.endPacket();
  Serial.println("[SX1278] ACK sent  seq=" + String(seq));
}

void sendACKviaRYLR(uint16_t seq, uint8_t destAddr) {
  String ack = String(ACK_PREFIX) + "," + String(seq);
  String cmd = "AT+SEND=" + String(destAddr) + "," + String(ack.length()) + "," + ack;
  rylrSerial.println(cmd);
  Serial.println("[RYLR896] ACK sent  seq=" + String(seq));
}

// ─── Incoming message handler (RX role) ─────────────────────

void handleIncomingMessage(const String& raw, RadioID via) {
  // In TX mode, check if it's an ACK
  if (role == ROLE_TX) {
    uint16_t ackSeq = 0;
    if (parseACK(raw, ackSeq) && waitingAck && ackSeq == pendingSeq) {
      Serial.println("[TX] ✓ ACK received via " + String(radioName(via)) + "  seq=" + String(ackSeq));
      waitingAck = false;
      // Switch back to primary if ACK came from SX1278 and we're on backup
      if (via == RADIO_SX1278 && activeRadio != RADIO_SX1278 && sx1278_ok && overrideRadio == RADIO_NONE) {
        Serial.println("[TX] Primary (SX1278) alive – switching back.");
        activeRadio = RADIO_SX1278;
      }
    }
    return;
  }

  // RX mode: parse and ACK
  uint16_t seq = 0; String siteId, payload;
  if (!parseMSG(raw, seq, siteId, payload)) {
    Serial.println("[RX] Unknown packet via " + String(radioName(via)) + ": " + raw);
    return;
  }

  bool dup = alreadyAckd(seq);

  Serial.println("╔══════════════════════════════════════");
  Serial.println("║ MESSAGE RECEIVED via " + String(radioName(via)));
  Serial.println("║ Seq     : " + String(seq));
  Serial.println("║ Site ID : " + siteId);
  Serial.println("║ Payload : " + payload);
  if (dup) Serial.println("║ [DUPLICATE – re-ACKing]");
  Serial.println("╚══════════════════════════════════════");

  uint8_t replyTo = ADDR_TX;
  if (via == RADIO_SX1278) sendACKviaSX1278(seq);
  else                     sendACKviaRYLR(seq, replyTo);

  if (!dup) recordAck(seq);
}

// ─── Receive loops ──────────────────────────────────────────

void processSX1278Receive() {
  if (!sx1278_ok) return;
  int pktSize = LoRa.parsePacket();
  if (pktSize == 0) return;
  String line = "";
  while (LoRa.available()) line += (char)LoRa.read();
  int rssi = LoRa.packetRssi();
  Serial.println("[SX1278] RX: \"" + line + "\"  RSSI=" + String(rssi) + " dBm");
  handleIncomingMessage(line, RADIO_SX1278);
}

void processRYLRReceive() {
  if (!rylr_ok) return;
  if (!rylrSerial.available()) return;
  static String rylrBuf = "";
  while (rylrSerial.available()) {
    char c = rylrSerial.read();
    if (c == '\n') {
      rylrBuf.trim();
      if (rylrBuf.startsWith("+RCV=")) {
        int c1=rylrBuf.indexOf(','), c2=rylrBuf.indexOf(',',c1+1), c3=rylrBuf.indexOf(',',c2+1);
        if (c1>0 && c2>0 && c3>0) {
          String lenData = rylrBuf.substring(c2+1, c3);
          int dc = lenData.indexOf(',');
          String content = (dc>=0) ? lenData.substring(dc+1) : lenData;
          String meta    = rylrBuf.substring(c3+1);
          Serial.println("[RYLR896] RX: \"" + content + "\"  " + meta);
          handleIncomingMessage(content, RADIO_RYLR);
        }
      }
      rylrBuf = "";
    } else if (c != '\r') rylrBuf += c;
  }
}

// ─── Parsers ────────────────────────────────────────────────

bool parseMSG(const String& raw, uint16_t& seq, String& siteId, String& payload) {
  if (!raw.startsWith(MSG_PREFIX)) return false;
  int c1=raw.indexOf(','); if(c1<0) return false;
  int c2=raw.indexOf(',',c1+1); if(c2<0) return false;
  int c3=raw.indexOf(',',c2+1); if(c3<0) return false;
  seq     = (uint16_t)raw.substring(c1+1,c2).toInt();
  siteId  = raw.substring(c2+1,c3);
  payload = raw.substring(c3+1);
  return true;
}

bool parseACK(const String& line, uint16_t& outSeq) {
  if (!line.startsWith(ACK_PREFIX)) return false;
  int comma = line.indexOf(','); if(comma<0) return false;
  outSeq = (uint16_t)line.substring(comma+1).toInt();
  return true;
}

bool alreadyAckd(uint16_t seq) {
  for (uint8_t i=0;i<ACK_HISTORY;i++) if(ackHistory[i]==seq) return true;
  return false;
}
void recordAck(uint16_t seq) { ackHistory[ackHistIdx]=seq; ackHistIdx=(ackHistIdx+1)%ACK_HISTORY; }

// ─── Serial command handler ──────────────────────────────────

void printStatus() {
  Serial.println("[STATUS] Role=" + String(role==ROLE_TX?"TX":"RX")
    + "  SX1278=" + String(sx1278_ok?"OK":"FAIL")
    + "  RYLR=" + String(rylr_ok?"OK":"FAIL")
    + "  Active=" + String(radioName(activeRadio))
    + "  Override=" + String(radioName(overrideRadio))
    + "  WaitACK=" + String(waitingAck?"YES":"NO")
    + "  seq=" + String(seqNum));
}

void processSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      inputBuffer.trim();
      if (inputBuffer.length() == 0) { inputBuffer=""; return; }

      // ── Commands ──
      if (inputBuffer.equalsIgnoreCase("STATUS"))     { printStatus(); inputBuffer=""; return; }
      if (inputBuffer.equalsIgnoreCase("FORCE:SX"))   {
        if(sx1278_ok){ overrideRadio=RADIO_SX1278; activeRadio=RADIO_SX1278; Serial.println("[OVERRIDE] Locked to SX1278."); }
        else Serial.println("[OVERRIDE] SX1278 not available.");
        inputBuffer=""; return;
      }
      if (inputBuffer.equalsIgnoreCase("FORCE:RYLR")) {
        if(rylr_ok){ overrideRadio=RADIO_RYLR; activeRadio=RADIO_RYLR; Serial.println("[OVERRIDE] Locked to RYLR896."); }
        else Serial.println("[OVERRIDE] RYLR896 not available.");
        inputBuffer=""; return;
      }
      if (inputBuffer.equalsIgnoreCase("FORCE:AUTO")) {
        overrideRadio=RADIO_NONE; selectBestRadio();
        Serial.println("[OVERRIDE] Auto. Active: " + String(radioName(activeRadio)));
        inputBuffer=""; return;
      }
      if (inputBuffer.equalsIgnoreCase("SWITCH")) {
        NodeRole newRole = (role==ROLE_TX) ? ROLE_RX : ROLE_TX;
        Serial.println("[SWITCH] Changing role to " + String(newRole==ROLE_TX?"TRANSMITTER":"RECEIVER") + "…");
        waitingAck = false;   // cancel any pending TX
        applyRole(newRole);
        inputBuffer=""; return;
      }

      // ── TX message ──
      if (role == ROLE_TX) {
        int colon = inputBuffer.indexOf(':');
        if (colon <= 0) { Serial.println("[TX] Format: <siteID>:<message>"); inputBuffer=""; return; }
        String siteId  = inputBuffer.substring(0, colon);
        String payload = inputBuffer.substring(colon+1);
        siteId.trim(); payload.trim();
        if (siteId.length()==0 || payload.length()==0) { Serial.println("[TX] Empty field."); inputBuffer=""; return; }
        buildAndSend(siteId, payload);
      } else {
        Serial.println("[RX] In receiver mode. Type SWITCH to become transmitter.");
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}
