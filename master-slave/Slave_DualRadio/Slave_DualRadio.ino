#include <SPI.h>
#include <LoRa.h>
#include <HardwareSerial.h>

const int csPin    = 10;
const int resetPin =  9;
const int irqPin   =  8;

#define RYLR_RX_PIN  18
#define RYLR_TX_PIN  17
#define RYLR_BAUD    115200
HardwareSerial rylrSerial(1);

typedef enum { RADIO_NONE=0, RADIO_SX1278=1, RADIO_RYLR=2 } RadioID;
RadioID activeRadio   = RADIO_NONE;
RadioID overrideRadio = RADIO_NONE;
bool    sx1278_ok     = false;
bool    rylr_ok       = false;

#define CHUNK_SX1278  240
#define CHUNK_RYLR    128

const byte nodeAddress   = 0x02;
const byte masterAddress = 0xAA;
const int  syncWord      = 0x22;

struct Message {
    String chunks[10];
    bool receivedChunks[10] = {false};
    int totalChunks = 0;
    bool complete = false;
};
Message receivedMessage;

bool initSX1278() {
    SPI.begin(12, 13, 11, csPin);
    LoRa.setPins(csPin, resetPin, irqPin);
    if (!LoRa.begin(433E6)) { Serial.println("[SX1278] Init FAILED"); return false; }
    LoRa.setTxPower(14);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setSyncWord(syncWord);
    Serial.println("[SX1278] Init OK");
    return true;
}

bool initRYLR() {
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
    ok &= atCmd("AT+ADDRESS=2");
    ok &= atCmd("AT+NETWORKID=5");
    ok &= atCmd("AT+BAND=433000000");
    ok &= atCmd("AT+PARAMETER=7,7,1,7");
    Serial.println(ok ? "[RYLR896] Init OK" : "[RYLR896] Init FAILED");
    return ok;
}

void selectBestRadio() {
    if (overrideRadio != RADIO_NONE) { activeRadio = overrideRadio; return; }
    if (sx1278_ok)      activeRadio = RADIO_SX1278;
    else if (rylr_ok)   activeRadio = RADIO_RYLR;
    else                activeRadio = RADIO_NONE;
}

void switchToOther() {
    RadioID candidate = (activeRadio == RADIO_SX1278) ? RADIO_RYLR : RADIO_SX1278;
    bool    candOk    = (candidate  == RADIO_SX1278)  ? sx1278_ok  : rylr_ok;
    if (!candOk) { Serial.println("[FAILOVER] Other radio unavailable."); return; }
    Serial.println("[FAILOVER] Switching to " + String(candidate == RADIO_SX1278 ? "SX1278" : "RYLR896"));
    activeRadio = candidate;
}

const char* radioName(RadioID r) {
    switch(r) { case RADIO_SX1278: return "SX1278"; case RADIO_RYLR: return "RYLR896"; default: return "NONE"; }
}

int activeChunkSize() {
    return (activeRadio == RADIO_RYLR) ? CHUNK_RYLR : CHUNK_SX1278;
}

bool sendPacketOnActiveRadio(byte recipient, byte sender,
                              byte totalChunks, byte chunkIndex,
                              byte chunkLength, const String& chunk) {
    if (activeRadio == RADIO_SX1278) {
        LoRa.beginPacket();
        LoRa.write(recipient);
        LoRa.write(sender);
        LoRa.write(totalChunks);
        LoRa.write(chunkIndex);
        LoRa.write(chunkLength);
        LoRa.print(chunk);
        return LoRa.endPacket();

    } else if (activeRadio == RADIO_RYLR) {
        char header[24];
        snprintf(header, sizeof(header), "%02X,%02X,%02X,%02X,%02X,",
                 recipient, sender, totalChunks, chunkIndex, chunkLength);
        String payload = String(header) + chunk;

        if ((int)payload.length() > CHUNK_RYLR + 20) {
            Serial.println("[RYLR] Payload too large for RYLR chunk size");
            return false;
        }

        String cmd = "AT+SEND=" + String(recipient) + "," + String(payload.length()) + "," + payload;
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
    return false;
}

// Direct single ACK packet, NO retry, NO waiting for a reply back
void sendDirectAck(byte recipient, byte sender, const String& ackText) {
    if (activeRadio == RADIO_SX1278) {
        LoRa.beginPacket();
        LoRa.write(recipient);
        LoRa.write(sender);
        LoRa.print(ackText);
        LoRa.endPacket();
    } else if (activeRadio == RADIO_RYLR) {
        String cmd = "AT+SEND=" + String(recipient) + "," + String(ackText.length()) + "," + ackText;
        rylrSerial.println(cmd);
        uint32_t t = millis();
        while (millis() - t < 800) { if (rylrSerial.available()) rylrSerial.read(); }
    }
}

int receivePacketFromAnyRadio(byte &recipient, byte &sender,
                               byte &totalChunks, byte &chunkIndex,
                               byte &chunkLength, String &messageChunk) {
    if (sx1278_ok) {
        int pktSize = LoRa.parsePacket();
        if (pktSize > 0) {
            recipient    = LoRa.read();
            sender       = LoRa.read();
            totalChunks  = LoRa.read();
            chunkIndex   = LoRa.read();
            chunkLength  = LoRa.read();
            messageChunk = "";
            while (LoRa.available()) messageChunk += (char)LoRa.read();
            return pktSize;
        }
    }

    if (rylr_ok && rylrSerial.available()) {
        static String rylrBuf = "";
        while (rylrSerial.available()) {
            char c = rylrSerial.read();
            if (c == '\n') {
                rylrBuf.trim();
                if (rylrBuf.startsWith("+RCV=")) {
                    int c1 = rylrBuf.indexOf(',');
                    int c2 = rylrBuf.indexOf(',', c1+1);
                    int c3 = rylrBuf.lastIndexOf(',');
                    int c4 = rylrBuf.lastIndexOf(',', c3-1);
                    if (c1>0 && c2>0) {
                        String data = rylrBuf.substring(c2+1, c4);
                        int f[5]; String remaining = data;
                        bool headerOk = true;
                        for (int i=0; i<5; i++) {
                            int comma = remaining.indexOf(',');
                            if (comma < 0) { headerOk = false; break; }
                            f[i] = strtol(remaining.substring(0, comma).c_str(), NULL, 16);
                            remaining = remaining.substring(comma+1);
                        }
                        if (headerOk) {
                            recipient   = (byte)f[0];
                            sender      = (byte)f[1];
                            totalChunks = (byte)f[2];
                            chunkIndex  = (byte)f[3];
                            chunkLength = (byte)f[4];
                            messageChunk = remaining;
                            rylrBuf = "";
                            return data.length();
                        }
                    }
                }
                rylrBuf = "";
            } else if (c != '\r') rylrBuf += c;
        }
    }
    return 0;
}

void checkSerialCommands(String& input) {
    if (input.equalsIgnoreCase("FORCE:SX")) {
        if (sx1278_ok) { overrideRadio=RADIO_SX1278; activeRadio=RADIO_SX1278; Serial.println("[OVERRIDE] Locked to SX1278."); }
        else Serial.println("[OVERRIDE] SX1278 not available.");
    } else if (input.equalsIgnoreCase("FORCE:RYLR")) {
        if (rylr_ok) { overrideRadio=RADIO_RYLR; activeRadio=RADIO_RYLR; Serial.println("[OVERRIDE] Locked to RYLR896."); }
        else Serial.println("[OVERRIDE] RYLR896 not available.");
    } else if (input.equalsIgnoreCase("FORCE:AUTO")) {
        overrideRadio=RADIO_NONE; selectBestRadio();
        Serial.println("[OVERRIDE] Auto. Active: " + String(radioName(activeRadio)));
    } else if (input.equalsIgnoreCase("STATUS")) {
        Serial.println("[STATUS] SX1278=" + String(sx1278_ok?"OK":"FAIL")
            + "  RYLR=" + String(rylr_ok?"OK":"FAIL")
            + "  Active=" + String(radioName(activeRadio))
            + "  ChunkSize=" + String(activeChunkSize()));
    }
}

void setup() {
    Serial.begin(115200);
    sx1278_ok = initSX1278();
    rylr_ok   = initRYLR();
    selectBestRadio();

    if (!sx1278_ok && !rylr_ok) {
        Serial.println("[FATAL] Both radios failed!");
        while (true) delay(1000);
    }

    Serial.println("LoRa Slave Initialized");
    Serial.println("Just type a message and press Enter — it auto-sends to master, no hex needed.");
    Serial.println("Radio commands: FORCE:SX | FORCE:RYLR | FORCE:AUTO | STATUS");
}

void sendChunkedMessage(byte recipient, String message) {
    int maxChunkSize = activeChunkSize();
    int totalChunks = (message.length() + maxChunkSize - 1) / maxChunkSize;

    for (int i = 0; i < totalChunks; i++) {
        String chunk = message.substring(i * maxChunkSize, (i + 1) * maxChunkSize);
        bool ackReceived = false;
        int retries = 3;

        while (!ackReceived && retries > 0) {
            bool sent = sendPacketOnActiveRadio(recipient, nodeAddress,
                                                totalChunks, i, chunk.length(), chunk);
            if (!sent) {
                Serial.println("[TX] Send failed, trying other radio…");
                switchToOther();
                maxChunkSize = activeChunkSize();
                sent = sendPacketOnActiveRadio(recipient, nodeAddress,
                                               totalChunks, i, chunk.length(), chunk);
                if (!sent) { Serial.println("[TX] Both radios failed on chunk " + String(i)); retries--; continue; }
            }

            Serial.print("Sent chunk ");
            Serial.print(i);
            Serial.print("/");
            Serial.print(totalChunks);
            Serial.print(" (Retry ");
            Serial.print(3 - retries);
            Serial.println(")");

            unsigned long startTime = millis();
            while (millis() - startTime < 1000) {
                int packetSize = LoRa.parsePacket();
                if (packetSize) {
                    byte ackRecipient = LoRa.read();
                    if (ackRecipient == nodeAddress) {
                        byte sender = LoRa.read();
                        String ackMessage = "";
                        while (LoRa.available()) {
                            ackMessage += (char)LoRa.read();
                        }
                        if (ackMessage.startsWith("ACK")) {
                            Serial.println("ACK received for chunk " + String(i));
                            ackReceived = true;
                            break;
                        }
                    }
                }
            }
            retries--;
            delay(500);
        }

        if (!ackReceived) {
            Serial.println("ERROR: Failed to receive ACK!");
        }
    }
}

void receiveMessage() {
    byte recipient, sender, totalChunks, chunkIndex, chunkLength;
    String messageChunk = "";

    int packetSize = receivePacketFromAnyRadio(recipient, sender,
                                                totalChunks, chunkIndex,
                                                chunkLength, messageChunk);

    if (packetSize) {
        if (recipient == nodeAddress) {
            Serial.print("Received chunk ");
            Serial.print(chunkIndex);
            Serial.print("/");
            Serial.println(totalChunks);

            if (chunkIndex < 10) {
                receivedMessage.chunks[chunkIndex] = messageChunk;
                receivedMessage.receivedChunks[chunkIndex] = true;
                receivedMessage.totalChunks = totalChunks;
            }

            bool allReceived = true;
            for (int i = 0; i < totalChunks; i++) {
                if (!receivedMessage.receivedChunks[i]) {
                    allReceived = false;
                    break;
                }
            }

            if (allReceived) {
                receivedMessage.complete = true;
                Serial.println("\nFull message received:");
                for (int i = 0; i < totalChunks; i++) {
                    Serial.print(receivedMessage.chunks[i]);
                }
                Serial.println("\n");
                receivedMessage = Message();
            }

            // Direct ACK — single packet, no recursive chunked retry
            sendDirectAck(sender, nodeAddress, "ACK: Chunk " + String(chunkIndex) + " received");
        }
    }
}

void loop() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() > 0) {
            if (input.startsWith("FORCE:") || input.equalsIgnoreCase("STATUS")) {
                checkSerialCommands(input);
            } else {
                sendChunkedMessage(masterAddress, input);
            }
        }
    }
    receiveMessage();
}