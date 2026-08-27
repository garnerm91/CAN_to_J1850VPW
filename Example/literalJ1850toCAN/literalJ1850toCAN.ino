/*
 * CAN_J1850_Bridge.ino
 *
 * STM32L432KCU CAN <-> J1850 VPW bridge, phase 1: J1850 -> CAN direction only.
 *
 *   PA11 / PA12  - CAN1 RX / TX  (bxCAN, via STM32_CAN library)
 *   PB0          - Activity LED
 *   PB6 / PB7    - UART1 TX / RX to STM32C0 J1850VPW bridge board (115200 8N1)
 *
 * The STM32C0 firmware handles the actual J1850 VPW bit-banging and talks to us
 * over a simple STX/LEN/CMD/...data.../ETX serial protocol:
 *
 *   [ 0x02 | LEN | CMD | data... | 0x03 ]     LEN = CMD byte + data bytes
 *
 *   CMD 0x01  RX Mode        data = 0x01 enable / 0x00 disable
 *   CMD 0x02  Send frame     data = raw J1850 bytes (device appends CRC on TX)
 *
 *   Responses to a command we send are a single naked byte:
 *     ACK  = 0x06
 *     NACK = 0x15
 *
 *   Frames the C0 receives off the J1850 bus are assumed to be pushed back to us
 *   using the same STX/LEN/CMD(0x02)/data/ETX envelope, with `data` being the raw
 *   J1850 bytes as seen on the wire (header bytes + payload + trailing CRC byte).
 *   If your C0 build uses a different CMD for unsolicited RX frames, change the
 *   check in HandleJ1850Frame() below.
 *
 * Requires: "STM32_CAN" library by pazi88 (Library Manager or
 *   https://github.com/pazi88/STM32_CAN)
 *
 * Board: STM32duino "Generic STM32L4 series" -> STM32L432KC (or your Nucleo-32
 *   variant). Don't select a USB mode that claims PA11/PA12.
 */

#include <STM32_CAN.h>

// ------------------------------------------------------------------------
// Config
// ------------------------------------------------------------------------
#define LED_PIN         PB0
#define ACT_BLINK_MS    200          // how long the activity LED stays lit

#define J1850_BAUD      115200
#define CAN_BAUD        500000      // set to match your CAN bus

// STM32C0 serial protocol constants
#define S_STX           0x02
#define S_ETX           0x03
#define S_ACK           0x06
#define S_NACK          0x15
#define CMD_RX_MODE     0x01
#define CMD_SEND        0x02

// UART to the J1850 bridge board: HardwareSerial(rxPin, txPin)
HardwareSerial J1850Serial(PB7, PB6);

// CAN1 on the default pins (PA11 = RX, PA12 = TX on this part)
STM32_CAN Can1(CAN1, DEF);
static CAN_message_t CAN_TX_msg;

// ------------------------------------------------------------------------
// Filtering
// ------------------------------------------------------------------------
// Matches against the first 3 bytes of a J1850 frame (Priority/Type, Target,
// Source in a typical J1850 header). A frame passes if it matches ANY entry.
// For each entry: (incomingByte & mask) == (match & mask)
//   mask byte 0xFF -> that byte must match exactly
//   mask byte 0x00 -> that byte is a don't-care
struct J1850Filter {
  uint8_t match[3];
  uint8_t mask[3];
};

// EDIT THIS TABLE for your application. Examples below:
J1850Filter filters[] = {
  { { 0x00, 0x00, 0x10 }, { 0x00, 0x00, 0xFF } },  // any frame with source == 0x10
  { { 0x48, 0x6B, 0x10 }, { 0xFF, 0xFF, 0xFF } },  // exact header 48 6B 10
};
const uint8_t NUM_FILTERS = sizeof(filters) / sizeof(filters[0]);

// Set false to pass every received J1850 frame through to CAN unfiltered.
bool filterEnabled = true;

// ------------------------------------------------------------------------
// UART RX buffering / framing
// ------------------------------------------------------------------------
#define RXBUF_SIZE 256
static uint8_t  rxBuf[RXBUF_SIZE];
static uint16_t rxHead = 0;

volatile bool ackPending  = false;
volatile bool lastCmdAcked = false;

uint32_t lastActMs = 0;

// ------------------------------------------------------------------------
// Frame builders (mirrors the examples in the C0 doc)
// ------------------------------------------------------------------------
uint8_t BuildRxModeFrame(uint8_t *dst, uint8_t enable)
{
  dst[0] = S_STX;
  dst[1] = 0x02u;             // LEN: CMD(1) + data(1)
  dst[2] = CMD_RX_MODE;
  dst[3] = enable ? 0x01u : 0x00u;
  dst[4] = S_ETX;
  return 5u;
}

uint8_t BuildSendFrame(uint8_t *dst, const uint8_t *j1850_data, uint8_t data_len)
{
  uint8_t i = 0;
  dst[i++] = S_STX;
  dst[i++] = 1u + data_len;   // LEN: CMD(1) + data
  dst[i++] = CMD_SEND;
  for (uint8_t d = 0; d < data_len; d++) dst[i++] = j1850_data[d];
  dst[i++] = S_ETX;
  return i;
}

// ------------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------------
void activityBlink()
{
  digitalWrite(LED_PIN, HIGH);
  lastActMs = millis();
}

bool passesFilter(const uint8_t *data, uint8_t len)
{
  if (!filterEnabled) return true;
  if (len < 3) return false;              // need at least the 3 header bytes

  for (uint8_t f = 0; f < NUM_FILTERS; f++) {
    bool ok = true;
    for (uint8_t b = 0; b < 3; b++) {
      if ((data[b] & filters[f].mask[b]) != (filters[f].match[b] & filters[f].mask[b])) {
        ok = false;
        break;
      }
    }
    if (ok) return true;
  }
  return false;
}

// Convert one raw J1850 frame (header + payload + trailing CRC byte) to a
// CAN message and transmit it. Mapping is intentionally simple/arbitrary --
// adjust to whatever your downstream CAN consumer expects.
void sendToCAN(const uint8_t *data, uint8_t len)
{
  // need 3 header bytes + at least 1 CRC byte to be worth forwarding
  if (len < 4) return;

  uint8_t payloadLen = len - 3u - 1u;   // strip 3 header bytes + 1 CRC byte
  if (payloadLen > 8u) payloadLen = 8u; // classic CAN max payload, truncate if longer

  CAN_TX_msg.id = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
  CAN_TX_msg.flags.extended = true;
  CAN_TX_msg.len = payloadLen;
  for (uint8_t i = 0; i < payloadLen; i++) {
    CAN_TX_msg.buf[i] = data[3u + i];
  }

  Can1.write(CAN_TX_msg);
  activityBlink();
}

void HandleJ1850Frame(uint8_t cmd, uint8_t *data, uint8_t data_len)
{
  //if (cmd != CMD_SEND) return;           // only care about bus-data notifications
  activityBlink();
  if (!passesFilter(data, data_len)) return;
  sendToCAN(data, data_len);
}

// Scans the accumulated UART buffer for STX/LEN/CMD/.../ETX frames, and for
// naked ACK/NACK response bytes that show up outside of a framed message.
// Handles multiple back-to-back frames in a single pass.
void ParseJ1850Buffer()
{
  uint16_t i = 0;

  while (i < rxHead) {
    uint8_t b = rxBuf[i];

    if (b == S_ACK || b == S_NACK) {
      lastCmdAcked = (b == S_ACK);
      ackPending = false;
      i++;
      continue;
    }

    if (b != S_STX) { i++; continue; }

    // need STX, LEN, CMD buffered at minimum
    if (i + 2u >= rxHead) break;                 // wait for more bytes

    uint8_t  frameLen = rxBuf[i + 1u];
    if (frameLen == 0u) { i++; continue; }        // invalid, resync

    uint16_t etx_pos = i + 2u + frameLen;
    if (etx_pos >= rxHead) break;                 // incomplete, wait for more

    if (rxBuf[etx_pos] != S_ETX) { i++; continue; } // false STX, resync

    uint8_t  cmd      = rxBuf[i + 2u];
    uint8_t *data      = &rxBuf[i + 3u];
    uint8_t  data_len = frameLen - 1u;

    HandleJ1850Frame(cmd, data, data_len);

    i = etx_pos + 1u;
  }

  // compact buffer: keep any unconsumed trailing bytes (partial frame)
  if (i > 0) {
    uint16_t remain = rxHead - i;
    if (remain > 0) memmove(rxBuf, &rxBuf[i], remain);
    rxHead = remain;
  }
}

void pollJ1850Serial()
{
  while (J1850Serial.available()) {
    if (rxHead >= RXBUF_SIZE) {
      // safety valve: drop oldest half of the buffer rather than lock up
      memmove(rxBuf, &rxBuf[RXBUF_SIZE / 2], RXBUF_SIZE / 2);
      rxHead = RXBUF_SIZE / 2;
    }
    rxBuf[rxHead++] = (uint8_t)J1850Serial.read();
  }
  if (rxHead > 0) ParseJ1850Buffer();
}

bool sendCmdAndWaitAck(uint8_t *frame, uint8_t len, uint32_t timeoutMs = 200)
{
  J1850Serial.write(frame, len);
  ackPending = true;
  uint32_t start = millis();
  while (ackPending && (millis() - start) < timeoutMs) {
    pollJ1850Serial();
  }
  return (!ackPending && lastCmdAcked);
}

// ------------------------------------------------------------------------
// Setup / loop
// ------------------------------------------------------------------------
void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);            // debug console (ST-Link VCP / USART2)
  J1850Serial.begin(J1850_BAUD);   // link to the STM32C0 J1850 bridge

  Can1.begin();
  Can1.setBaudRate(CAN_BAUD);

  delay(200);                      // let the C0 finish booting

  uint8_t cmdFrame[8];
  uint8_t len = BuildRxModeFrame(cmdFrame, 1);
  bool ok = sendCmdAndWaitAck(cmdFrame, len);
  activityBlink();
  Serial.println(ok ? "J1850 RX mode enabled"
                     : "J1850 RX mode enable FAILED (no ACK received)");
}

void loop()
{
  pollJ1850Serial();

  // non-blocking LED-off timer
  if (digitalRead(LED_PIN) == HIGH && (millis() - lastActMs) > ACT_BLINK_MS) {
    digitalWrite(LED_PIN, LOW);
  }
}
