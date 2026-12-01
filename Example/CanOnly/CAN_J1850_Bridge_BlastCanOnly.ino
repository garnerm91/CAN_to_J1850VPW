/*
 * CAN_J1850_Bridge Basic example for sending can frames without any J1850vpw
 *
 * Requires: "STM32_CAN" library by pazi88 (Library Manager or
 *   https://github.com/pazi88/STM32_CAN)

 */

#include <STM32_CAN.h>

// ------------------------------------------------------------------------
// Config
// ------------------------------------------------------------------------
#define LED_PIN         PB0
#define ACT_BLINK_MS    200          // how long the activity LED stays lit
#define RESEND_MS      1000          // how often to send your frames

#define CAN_BAUD        500000      // set to match your CAN bus

// STM32C0 serial protocol constants
#define S_STX           0x02
#define S_ETX           0x03
#define S_ACK           0x06
#define S_NACK          0x15
#define CMD_RX_MODE     0x01
#define CMD_SEND        0x02

// CAN1 on the default pins (PA11 = RX, PA12 = TX on this part)
STM32_CAN Can1(CAN1, DEF);
static CAN_message_t CAN_TX_msg;

const uint8_t frame1[] = { 0x00, 0x05, 0x14, 0x47,0x31,0x46,0x54,0x31,0x41,0x51,0x31, 0x00 };
const uint8_t frame2[] = { 0x00, 0x04, 0xE1, 0x44,0x39,0x31,0x31,0x31,0x31,0x31,0x31, 0x00 };
bool sender = 0;
uint32_t lastActMs = 0;
uint32_t lastSendMs = 0;

// ------------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------------
void activityBlink()
{
  digitalWrite(LED_PIN, HIGH);
  lastActMs = millis();
}
void sendframes()
{
  sendToCAN(frame1, sizeof(frame1));  // len = 12
  sendToCAN(frame2, sizeof(frame2));  // len = 12
  lastSendMs = millis();
  sender = 1;
  activityBlink();
}

void sendToCAN(const uint8_t *data, uint8_t len)
{
  if (len < 4) return;

  uint8_t payloadLen = len - 3u - 1u;
  if (payloadLen > 8u) payloadLen = 8u;

  bool extended = (data[0] & 0x80) != 0;            // bit 7 of byte 0 = extended flag
  uint32_t id = ((uint32_t)(data[0] & 0x7F) << 16) |
                ((uint32_t)data[1] << 8) | data[2];

  CAN_TX_msg.id = id;
  CAN_TX_msg.flags.extended = extended;
  CAN_TX_msg.len = payloadLen;
  for (uint8_t i = 0; i < payloadLen; i++) {
    CAN_TX_msg.buf[i] = data[3u + i];
  }

  Can1.write(CAN_TX_msg);
  activityBlink();
}

// ------------------------------------------------------------------------
// Setup / loop
// ------------------------------------------------------------------------
void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Can1.begin();
  Can1.setBaudRate(CAN_BAUD);

  delay(200);                      // let the C0 finish booting
  activityBlink();
}

void loop()
{
  if (sender == 0){
    sendframes();
  }else if (sender == 1 &&  (millis() - lastSendMs) > RESEND_MS) {
    sender=0;
  }
  // non-blocking LED-off timer
  if (digitalRead(LED_PIN) == HIGH && (millis() - lastActMs) > ACT_BLINK_MS) {
    digitalWrite(LED_PIN, LOW);
  }
}
