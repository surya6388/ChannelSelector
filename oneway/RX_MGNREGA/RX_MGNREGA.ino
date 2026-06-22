// ============================================================
//  RX_MGNREGA.ino  –  RECEIVER
//  MGNREGA Dual-Radio Redundant LoRa System
//
//  Listens on BOTH radios simultaneously.
//  When a message arrives on either radio, it:
//    1. Prints the decoded message to Serial Monitor
//    2. Sends an ACK back on the SAME radio the message came from
//    3. Deduplicates (ignores duplicate seq already ACK'd)
//
//  Type  STATUS  in Serial Monitor to see radio health.
// ============================================================

#include <SPI.h>
#include <LoRa.h>
#include <HardwareSerial.h>
#include "../common_config.h"

// ─── Globals ────────────────────────────────────────────────
HardwareSerial rylrSerial(1);

bool sx1278_ok = false;
bool rylr_ok   = false;

// Duplicate suppression: remember last N seq numbers ACK'd
#define ACK_HISTORY 8
uint16_t ackHistory[ACK_HISTORY];
uint8_t  ackHistIdx = 0;

// Serial input
String inputBuffer = "";

// ─── Forward declarations ───────────────────────────────────
bool  initSX1278();
bool  initRYLR();
void  sendACKviaSX1278(uint16_t seq);
void  sendACKviaRYLR(uint16_t seq);
void  processSX1278Receive();
void  processRYLRReceive();
void  handleMessage(const String& raw, RadioID via);
bool  parseMSG(const String& raw, uint16_t& seq, String& siteId, String& payload);
bool  alreadyAckd(uint16_t seq);
void  recordAck(uint16_t seq);
void  processSerialInput();

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n========================================");
  Serial.println("  MGNREGA LoRa RX  –  Dual Radio");
  Serial.println("========================================");

  memset(ackHistory, 0xFF, sizeof(ackHistory));  // 0xFFFF = "empty"

  sx1278_ok = initSX1278();
  rylr_ok   = initRYLR();

  if (!sx1278_ok && !rylr_ok) {
    Serial.println("[FATAL] Both radios failed. Check wiring!");
    while (true) delay(1000);
  }

  Serial.println("\n── Listening on active radios ─────────");
  Serial.println("SX1278  : " + String(sx1278_ok ? "ACTIVE" : "FAILED"));
  Serial.println("RYLR896 : " + String(rylr_ok   ? "ACTIVE" : "FAILED"));
  Serial.println("Type STATUS to refresh radio info.");
  Serial.println("────────────────────────────────────────\n");
}

// ============================================================
void loop() {
  processSX1278Receive();
  processRYLRReceive();
  processSerialInput();
}

// ─── Radio init ─────────────────────────────────────────────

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
  LoRa.setSyncWord(0x12);
  Serial.println("[SX1278] Init OK");
  return true;
}

bool initRYLR() {
  rylrSerial.begin(RYLR_BAUD, SERIAL_8N1, RYLR_RX_PIN, RYLR_TX_PIN);
  delay(500);
  while (rylrSerial.available()) rylrSerial.read();

  auto atCmd = [&](const String& cmd) -> bool {
    rylrSerial.println(cmd);
    uint32_t t = millis();
    String resp = "";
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
  ok &= atCmd("AT+ADDRESS=" + String(RYLR_ADDR_RX));    // RX = address 2
  ok &= atCmd("AT+NETWORKID=" + String(RYLR_NETWORK_ID));
  ok &= atCmd("AT+BAND=" + String(RYLR_BAND));
  ok &= atCmd("AT+PARAMETER=" + String(RYLR_PARAM));

  if (ok) {
    Serial.println("[RYLR896] Init OK  (addr=" + String(RYLR_ADDR_RX) + ", net=" + String(RYLR_NETWORK_ID) + ")");
  } else {
    Serial.println("[RYLR896] Init FAILED");
  }
  return ok;
}

// ─── ACK sending ────────────────────────────────────────────

void sendACKviaSX1278(uint16_t seq) {
  String ack = String(ACK_PREFIX) + "," + String(seq);
  LoRa.beginPacket();
  LoRa.print(ack);
  LoRa.endPacket();
  Serial.println("[SX1278] ACK sent  seq=" + String(seq));
}

void sendACKviaRYLR(uint16_t seq) {
  String ack = String(ACK_PREFIX) + "," + String(seq);
  String cmd = "AT+SEND=" + String(RYLR_ADDR_TX) + ","
               + String(ack.length()) + "," + ack;
  rylrSerial.println(cmd);
  Serial.println("[RYLR896] ACK sent  seq=" + String(seq));
}

// ─── Message handler ────────────────────────────────────────

void handleMessage(const String& raw, RadioID via) {
  uint16_t seq   = 0;
  String siteId  = "";
  String payload = "";

  if (!parseMSG(raw, seq, siteId, payload)) {
    // Not a MSG frame – could be noise or other packet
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

  // Send ACK on same radio message arrived on
  if (via == RADIO_SX1278) {
    sendACKviaSX1278(seq);
  } else {
    sendACKviaRYLR(seq);
  }

  if (!dup) recordAck(seq);
}

// ─── Receive SX1278 ─────────────────────────────────────────

void processSX1278Receive() {
  if (!sx1278_ok) return;
  int pktSize = LoRa.parsePacket();
  if (pktSize == 0) return;

  String line = "";
  while (LoRa.available()) line += (char)LoRa.read();
  int rssi = LoRa.packetRssi();

  Serial.println("[SX1278] Raw RX: \"" + line + "\"  RSSI=" + String(rssi) + " dBm");
  handleMessage(line, RADIO_SX1278);
}

// ─── Receive RYLR896 ────────────────────────────────────────

void processRYLRReceive() {
  if (!rylr_ok) return;
  if (!rylrSerial.available()) return;

  static String rylrBuf = "";
  while (rylrSerial.available()) {
    char c = rylrSerial.read();
    if (c == '\n') {
      rylrBuf.trim();
      if (rylrBuf.startsWith("+RCV=")) {
        // +RCV=<addr>,<len>,<data>,<rssi>,<snr>
        int c1 = rylrBuf.indexOf(',');
        int c2 = rylrBuf.indexOf(',', c1 + 1);
        int c3 = rylrBuf.indexOf(',', c2 + 1);
        if (c1 > 0 && c2 > 0 && c3 > 0) {
          // Field between c2+1 and c3 is: "<len>,<data>" — need one more split
          String lenAndData = rylrBuf.substring(c2 + 1, c3);
          int dc = lenAndData.indexOf(',');
          String content = (dc >= 0) ? lenAndData.substring(dc + 1) : lenAndData;
          String meta    = rylrBuf.substring(c3 + 1);

          Serial.println("[RYLR896] Raw RX: \"" + content + "\"  " + meta);
          handleMessage(content, RADIO_RYLR);
        }
      }
      rylrBuf = "";
    } else if (c != '\r') {
      rylrBuf += c;
    }
  }
}

// ─── MSG parser ─────────────────────────────────────────────
//  Wire format: MSG,<seq>,<siteId>,<payload>

bool parseMSG(const String& raw, uint16_t& seq, String& siteId, String& payload) {
  if (!raw.startsWith(MSG_PREFIX)) return false;
  // Find 3 commas
  int c1 = raw.indexOf(',');
  if (c1 < 0) return false;
  int c2 = raw.indexOf(',', c1 + 1);
  if (c2 < 0) return false;
  int c3 = raw.indexOf(',', c2 + 1);
  if (c3 < 0) return false;

  seq     = (uint16_t)raw.substring(c1 + 1, c2).toInt();
  siteId  = raw.substring(c2 + 1, c3);
  payload = raw.substring(c3 + 1);
  return true;
}

// ─── Duplicate suppression ──────────────────────────────────

bool alreadyAckd(uint16_t seq) {
  for (uint8_t i = 0; i < ACK_HISTORY; i++) {
    if (ackHistory[i] == seq) return true;
  }
  return false;
}

void recordAck(uint16_t seq) {
  ackHistory[ackHistIdx] = seq;
  ackHistIdx = (ackHistIdx + 1) % ACK_HISTORY;
}

// ─── Serial commands ────────────────────────────────────────

void processSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      inputBuffer.trim();
      if (inputBuffer.equalsIgnoreCase("STATUS")) {
        Serial.println("[STATUS] SX1278=" + String(sx1278_ok?"OK":"FAIL")
                     + "  RYLR=" + String(rylr_ok?"OK":"FAIL"));
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}
