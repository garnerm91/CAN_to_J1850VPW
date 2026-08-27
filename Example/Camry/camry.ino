/*
 * CAN_J1850_Bridge.ino
 *
 * STM32L432KCU J1850 VPW -> CAN bridge, real-world example:
 * Builds the Camry cluster's DASH_COMMANDS CAN frame (ID 948 / 0x3B4) from
 * two J1850 VPW broadcasts and sends it every 500ms, as the cluster expects.
 *
 * Confirmed frame layout on the real cluster (byte 3 fixed 0x00, bytes 6/7
 * unused in our testing):
 *   byte0 byte1 byte2 byte3 byte4 byte5 byte6 byte7
 *   0x00  0x00  TT    0x00  PP    DD    0x00  0x00
 *
 * PP and DD are NOT raw gear numbers -- they're display codes specific to
 * this cluster's P/R/N indicator (PP) and D/4/3/2/L indicator (DD),
 * reverse-engineered by bench testing:
 *   PP: P=0x80  R=0x50  N=0x30  (else 0x00 -- no P/R/N lit)
 *   DD: D=0x40  4=0x10  3=0x09  2=0x04  L=0x03  (else 0x00 -- no digit lit)
 *
 * Source J1850 frames (header + sub-id + value, CRC appended by sender):
 *   68 EA 10 0A XX   - PRND / gear selector
 *                        01=P 02=R 03=N 04=D 06=1st 07=2nd 08=3rd
 *                      NOTE: only P/R/N/D are confirmed against the DD table
 *                      above. 1st/2nd/3rd are mapped to L/2/3 as the most
 *                      natural guess (lowest gear = L) -- verify against a
 *                      real shift on the car and adjust updateGearFromCode()
 *                      if wrong. No J1850 code for the "4" DD state was
 *                      given, so it's unused for now.
 *   68 49 10 10 xx   - coolant temp, from PCM, passed straight through to
 *                        TRANS_TEMP (DBC factor=1/offset=0, so raw byte ==
 *                        the byte the cluster expects on CAN)
 *
 *   PA11 / PA12  - CAN1 RX / TX  (bxCAN, via STM32_CAN library)
 *   PB0          - Activity LED
 *   PB6 / PB7    - UART1 TX / RX to STM32C0 J1850VPW bridge board (115200 8N1)
 *
 * Requires: "STM32_CAN" library by pazi88, and hal_conf_extra.h (in this
 *   sketch folder) enabling HAL_CAN_MODULE_ENABLED.
 */

#include <STM32_CAN.h>

// ------------------------------------------------------------------------
// Config
// ------------------------------------------------------------------------
#define LED_PIN         PB0
#define ACT_BLINK_MS    75

#define J1850_BAUD      115200
#define CAN_BAUD        500000      // confirm against the actual cluster bus

#define CAN_TX_ID          948      // 0x3B4, DASH_COMMANDS
#define CAN_TX_PERIOD_MS   500

// STM32C0 serial protocol constants
#define S_STX           0x02
#define S_ETX           0x03
#define S_ACK           0x06
#define S_NACK          0x15
#define CMD_RX_MODE     0x01
#define CMD_SEND        0x02

// J1850 frame identifiers we care about (header bytes + sub-id byte)
#define J_GEAR_HDR0     0x68
#define J_GEAR_HDR1     0xEA
#define J_GEAR_HDR2     0x10
#define J_GEAR_SUBID    0x0A

#define J_TEMP_HDR0     0x68
#define J_TEMP_HDR1     0x49
#define J_TEMP_HDR2     0x10
#define J_TEMP_SUBID    0x10

// UART to the J1850 bridge board: HardwareSerial(rxPin, txPin)
HardwareSerial J1850Serial(PB7, PB6);

// CAN1 on the default pins (PA11 = RX, PA12 = TX on this part)
STM32_CAN Can1(CAN1, DEF);

// ------------------------------------------------------------------------
// Decoded vehicle state (updated as J1850 frames arrive, sent on a timer)
// ------------------------------------------------------------------------
uint8_t g_transTemp = 0;      // raw passthrough from PCM coolant frame
uint8_t g_gearPP    = 0x80;   // default to Park until we hear otherwise
uint8_t g_gearDD    = 0x00;

uint32_t lastCanTxMs = 0;

// ------------------------------------------------------------------------
// UART RX buffering / framing
// ------------------------------------------------------------------------
#define RXBUF_SIZE 256
static uint8_t  rxBuf[RXBUF_SIZE];
static uint16_t rxHead = 0;

volatile bool ackPending   = false;
volatile bool lastCmdAcked = false;

uint32_t lastActMs = 0;

// ------------------------------------------------------------------------
// Frame builders (mirrors the examples in the C0 doc)
// ------------------------------------------------------------------------
uint8_t BuildRxModeFrame(uint8_t *dst, uint8_t enable)
{
  dst[0] = S_STX;
  dst[1] = 0x02u;
  dst[2] = CMD_RX_MODE;
  dst[3] = enable ? 0x01u : 0x00u;
  dst[4] = S_ETX;
  return 5u;
}

// ------------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------------
void activityBlink()
{
  digitalWrite(LED_PIN, HIGH);
  lastActMs = millis();
}

bool headerMatches(const uint8_t *data, uint8_t len,
                    uint8_t h0, uint8_t h1, uint8_t h2, uint8_t subid)
{
  if (len < 5) return false;   // need header(3) + subid(1) + value(1)
  return (data[0] == h0) && (data[1] == h1) && (data[2] == h2) && (data[3] == subid);
}

// Split the single J1850 gear code into the two cluster display codes.
// PP lights the P/R/N indicator, DD lights the D/4/3/2/L indicator -- only
// one of the two is ever non-zero at a time. Values below are the actual
// codes the cluster responds to (bench-tested), not raw gear numbers.
// Unknown codes are ignored (last known state is kept).
void updateGearFromCode(uint8_t code)
{
  switch (code) {
    case 0x01: g_gearPP = 0x80; g_gearDD = 0x00; break; // P
    case 0x02: g_gearPP = 0x50; g_gearDD = 0x00; break; // R
    case 0x03: g_gearPP = 0x30; g_gearDD = 0x00; break; // N
    case 0x04: g_gearPP = 0x00; g_gearDD = 0x40; break; // D
    case 0x06: g_gearPP = 0x00; g_gearDD = 0x03; break; // 1st -> "L" (guess, verify)
    case 0x07: g_gearPP = 0x00; g_gearDD = 0x04; break; // 2nd -> "2" (guess, verify)
    case 0x08: g_gearPP = 0x00; g_gearDD = 0x09; break; // 3rd -> "3" (guess, verify)
    // no J1850 code known yet for the "4" DD state (0x10) -- add it here
    // once you capture it, e.g.: case 0x09: g_gearPP = 0x00; g_gearDD = 0x10; break;
    default: break;                                     // unrecognized, ignore
  }
}

void HandleJ1850Frame(uint8_t cmd, uint8_t *data, uint8_t data_len)
{
  //if (cmd != CMD_SEND) return;   // only care about bus-data notifications

  if (headerMatches(data, data_len, J_GEAR_HDR0, J_GEAR_HDR1, J_GEAR_HDR2, J_GEAR_SUBID)) {
    updateGearFromCode(data[4]);
    activityBlink();
  } else if (headerMatches(data, data_len, J_TEMP_HDR0, J_TEMP_HDR1, J_TEMP_HDR2, J_TEMP_SUBID)) {
    g_transTemp = data[4];
    activityBlink();
  }
  // anything else on the bus is ignored in this example
}

// Scans the accumulated UART buffer for STX/LEN/CMD/.../ETX frames, and for
// naked ACK/NACK response bytes that show up outside of a framed message.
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

    if (i + 2u >= rxHead) break;                    // wait for more bytes

    uint8_t frameLen = rxBuf[i + 1u];
    if (frameLen == 0u) { i++; continue; }

    uint16_t etx_pos = i + 2u + frameLen;
    if (etx_pos >= rxHead) break;                    // incomplete, wait

    if (rxBuf[etx_pos] != S_ETX) { i++; continue; }

    uint8_t  cmd      = rxBuf[i + 2u];
    uint8_t *data      = &rxBuf[i + 3u];
    uint8_t  data_len = frameLen - 1u;

    HandleJ1850Frame(cmd, data, data_len);

    i = etx_pos + 1u;
  }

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
// Build and send the DASH_COMMANDS CAN frame from current decoded state
// ------------------------------------------------------------------------
void sendDashCommandsFrame()
{
  CAN_message_t msg;
  msg.id = CAN_TX_ID;
  msg.flags.extended = false;   // 948 fits in an 11-bit standard ID
  msg.len = 8;
  memset(msg.buf, 0, 8);

  msg.buf[2] = g_transTemp;     // TRANS_TEMP : 16|8@1+
  msg.buf[4] = g_gearPP;        // GEAR_PP    : 32|8@1+  (P/R/N display code)
  msg.buf[5] = g_gearDD;        // GEAR_DD    : 40|8@1+  (D/4/3/2/L display code)

  Can1.write(msg);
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

  Serial.println(ok ? "J1850 RX mode enabled"
                     : "J1850 RX mode enable FAILED (no ACK received)");

  lastCanTxMs = millis();
}

void loop()
{
  pollJ1850Serial();

  uint32_t now = millis();
  if (now - lastCanTxMs >= CAN_TX_PERIOD_MS) {
    lastCanTxMs = now;
    sendDashCommandsFrame();
  }

  if (digitalRead(LED_PIN) == HIGH && (millis() - lastActMs) > ACT_BLINK_MS) {
    digitalWrite(LED_PIN, LOW);
  }
}
