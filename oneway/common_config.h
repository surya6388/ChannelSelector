// ============================================================
//  common_config.h  –  Shared for TX and RX
//  MGNREGA Dual-Radio Redundant LoRa System
// ============================================================
#pragma once

// ─── SX1278 SPI pins ────────────────────────────────────────
#define LORA_SCK    12
#define LORA_MISO   13
#define LORA_MOSI   11
#define LORA_CS     10
#define LORA_RST     9
#define LORA_DIO0    8

// ─── RYLR896 UART pins ──────────────────────────────────────
#define RYLR_RX_PIN 18   // ESP32 RX ← RYLR TXD
#define RYLR_TX_PIN 17   // ESP32 TX → RYLR RXD
#define RYLR_BAUD   115200

// ─── RYLR896 network settings ───────────────────────────────
#define RYLR_NETWORK_ID  5
#define RYLR_BAND        "433000000"
#define RYLR_PARAM       "10,7,1,7"   // SF10 BW125 CR4/5 Preamble7
#define RYLR_ADDR_TX     1
#define RYLR_ADDR_RX     2

// ─── SX1278 settings ────────────────────────────────────────
#define SX1278_FREQ      433E6
#define SX1278_SF        10
#define SX1278_BW        125E3
#define SX1278_CR        5           // coding rate denominator (4/5)
#define SX1278_PREAMBLE  8

// ─── Manual override button (not wired yet) ─────────────────
#define OVERRIDE_BTN_PIN 4

// ─── Timing ─────────────────────────────────────────────────
#define ACK_TIMEOUT_MS   4000    // wait this long for ACK before failover
#define ACK_RETRY_MAX    2       // retries on current radio before switching
#define RADIO_CHECK_MS   30000   // health-check period when in failover mode

// ─── Message framing ────────────────────────────────────────
//  Wire format (plain ASCII, comma-delimited):
//  MSG,<seq>,<site_id>,<payload>
//  ACK format:
//  ACK,<seq>
//
//  seq      : 0–65535 rolling counter
//  site_id  : short alphanumeric worksite identifier (e.g. "MH042")
//  payload  : free-form text (max ~100 chars to stay inside RYLR limit)

#define MSG_PREFIX  "MSG"
#define ACK_PREFIX  "ACK"
#define MAX_PAYLOAD 100

// ─── Radio identifiers ──────────────────────────────────────
typedef enum {
  RADIO_NONE   = 0,
  RADIO_SX1278 = 1,
  RADIO_RYLR   = 2
} RadioID;

const char* radioName(RadioID r) {
  switch(r) {
    case RADIO_SX1278: return "SX1278";
    case RADIO_RYLR:   return "RYLR896";
    default:           return "NONE";
  }
}
