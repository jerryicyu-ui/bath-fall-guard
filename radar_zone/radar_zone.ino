/*
 * 雷達座位區域點雲測試（SmartPresence）
 *
 * 以 radar_link（連線測試，已驗證）為基礎，多做兩件事：
 *   1. 解析 TLV 類型 1「偵測點」：每點 x、y、z（m）與徑向速度 v（m/s），各一個 32 位元浮點數
 *   2. 只計算「座位區域」內的點：前方 ZONE_Y_MIN–ZONE_Y_MAX、左右 ±ZONE_X_HALF
 *
 * 座標（雷達立著、天線朝前）：y = 正前方距離，x = 左右，z = 上下。
 *
 * 接線與 radar_link 相同：
 *   ICBOOST J5.5 → D22、J5.7 ← D21、J6.9 → D18、J5.4 — GND；ICBOOST P6（SOP0）插跳線帽
 *
 * Serial Monitor（115200）每幀輸出：
 *   P,時間ms,幀號,全部點數,區域內點數,區域內移動點數,區域內最近距離cm（沒有點 = -1）
 *   Q,幀號,x_cm,y_cm,z_cm,v_cm/s          ← 每一個點（含區域外），方便事後重新選區域
 *
 * 注意：AMB82 的序列埠接收緩衝只有 128 bytes，loop 裡不能 delay，印字只在一幀收完之後。
 */

constexpr unsigned long CLI_BAUD = 115200;
constexpr unsigned long DATA_BAUD = 921600;

// TI mmWave SDK 3.x 的 IWR6843ISK 預設設定（3D、3 TX、4 RX、每 100 ms 一幀）
// clutterRemoval 關閉：要看得到靜止的人；guiMonitor 只要偵測點（TLV 1），減少資料量。
const char* const RADAR_CFG[] = {
    "sensorStop",
    "flushCfg",
    "dfeDataOutputMode 1",
    "channelCfg 15 7 0",
    "adcCfg 2 1",
    "adcbufCfg -1 0 1 1 1",
    "profileCfg 0 60 359 7 57.14 0 0 70 1 256 5209 0 0 158",
    "chirpCfg 0 0 0 0 0 0 0 1",
    "chirpCfg 1 1 0 0 0 0 0 4",
    "chirpCfg 2 2 0 0 0 0 0 2",
    "frameCfg 0 2 16 0 100 1 0",
    "lowPower 0 0",
    "guiMonitor -1 2 0 0 0 0 0",
    "cfarCfg -1 0 2 8 4 3 0 15 1",
    "cfarCfg -1 1 0 4 2 3 1 15 1",
    "multiObjBeamForming -1 1 0.5",
    "clutterRemoval -1 0",
    "calibDcRangeSig -1 0 -5 8 256",
    "extendedMaxVelocity -1 0",
    "bpmCfg -1 0 0 1",    // SDK 3.6 的 68xx demo 要求必須設定（不使用 BPM 也要送，設為 0 = 關閉）
    "lvdsStreamCfg -1 0 0 0",
    "compRangeBiasAndRxChanPhase 0.0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0",
    "measureRangeBiasAndRxChanPhase 0 1.5 0.2",
    "CQRxSatMonitor 0 3 5 121 0",
    "CQSigImgMonitor 0 127 4",
    "analogMonitor 0 0",
    "aoaFovCfg -1 -90 90 -90 90",
    "cfarFovCfg -1 0 0 8.92",
    "cfarFovCfg -1 1 -1 1.00",
    "calibData 0 0 0",
    "sensorStart",
};
constexpr int CFG_LINES = sizeof(RADAR_CFG) / sizeof(RADAR_CFG[0]);

// ---------- CLI ----------
char cliLine[160];
int cliLen = 0;
int cliDone = 0;
int cliError = 0;
int cliLines = 0;

void pumpCli()
{
    while (Serial1.available()) {
        const char c = (char)Serial1.read();
        if (c == '\n' || c == '\r') {
            if (cliLen > 0) {
                cliLine[cliLen] = 0;
                printf("CLI> %s\r\n", cliLine);
                cliLines++;
                if (strstr(cliLine, "Done")) cliDone++;
                if (strstr(cliLine, "rror")) cliError++;
                cliLen = 0;
            }
        } else if (cliLen < (int)sizeof(cliLine) - 1) {
            cliLine[cliLen++] = c;
        }
    }
}

// 送一行，等到回覆 Done / Error，或逾時
bool sendCfgLine(const char* line, unsigned long timeoutMs)
{
    const int done0 = cliDone;
    const int err0 = cliError;
    printf("SEND %s\r\n", line);
    Serial1.print(line);
    Serial1.print("\n");
    const unsigned long t0 = millis();
    while (millis() - t0 < timeoutMs) {
        pumpCli();
        if (cliDone > done0) return true;
        if (cliError > err0) return false;
    }
    printf("TIMEOUT (no reply)\r\n");
    return false;
}

// ---------- 座位區域 ----------
constexpr float ZONE_Y_MIN = 0.3f;     // m
constexpr float ZONE_Y_MAX = 2.0f;     // m
constexpr float ZONE_X_HALF = 0.6f;    // m，左右各 0.6 m
constexpr float MOVING_V = 0.01f;      // |v| 大於此值視為移動（速度解析度約 0.13 m/s，非 0 即有移動）

// ---------- 資料埠：收完整封包再解析 ----------
const uint8_t MAGIC[8] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07};
constexpr int HEADER_LEN = 40;    // magic 8 + 8 個 uint32
constexpr int MAX_PACKET = 4096;
uint8_t pkt[MAX_PACKET];
uint32_t pktLen = 0;      // 這個封包的總長度（標頭裡讀到）
uint32_t pktPos = 0;      // 已收到的位元組
int magicPos = 0;
bool packetReady = false;

uint32_t frames = 0, dropped = 0, badPackets = 0, lastFrameNo = 0;

uint32_t readU32(const uint8_t* p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

float readF32(const uint8_t* p)
{
    float f;
    memcpy(&f, p, 4);
    return f;
}

long cm(float m)
{
    return (long)(m * 100.0f + (m >= 0 ? 0.5f : -0.5f));
}

void pumpData()
{
    while (!packetReady && Serial2.available()) {
        const uint8_t b = (uint8_t)Serial2.read();
        if (magicPos < 8) {
            if (b == MAGIC[magicPos]) {
                pkt[magicPos++] = b;
            } else {
                magicPos = (b == MAGIC[0]) ? 1 : 0;
                if (magicPos) pkt[0] = b;
            }
            pktPos = magicPos;
            pktLen = 0;
            continue;
        }
        pkt[pktPos++] = b;
        if (pktPos == 16) {    // 讀到 totalPacketLen
            pktLen = readU32(pkt + 12);
            if (pktLen < HEADER_LEN || pktLen > MAX_PACKET) {
                badPackets++;
                magicPos = 0;
                continue;
            }
        }
        if (pktLen > 0 && pktPos == pktLen) {
            packetReady = true;
            magicPos = 0;
        }
    }
}

void handlePacket(unsigned long now)
{
    const uint32_t frameNo = readU32(pkt + 20);
    const uint32_t numObj = readU32(pkt + 28);
    const uint32_t numTlv = readU32(pkt + 32);
    if (frames > 0 && frameNo > lastFrameNo + 1) dropped += frameNo - lastFrameNo - 1;
    lastFrameNo = frameNo;
    frames++;

    int zone = 0, zoneMoving = 0;
    float nearest = -1;
    uint32_t off = HEADER_LEN;
    for (uint32_t t = 0; t < numTlv && off + 8 <= pktLen; t++) {
        const uint32_t type = readU32(pkt + off);
        const uint32_t len = readU32(pkt + off + 4);
        off += 8;
        if (off + len > pktLen) {
            badPackets++;
            break;
        }
        if (type == 1) {
            const uint32_t n = len / 16;
            for (uint32_t i = 0; i < n; i++) {
                const uint8_t* p = pkt + off + i * 16;
                const float x = readF32(p), y = readF32(p + 4), z = readF32(p + 8), v = readF32(p + 12);
                printf("Q,%lu,%ld,%ld,%ld,%ld\r\n", frameNo, cm(x), cm(y), cm(z), cm(v));
                if (y >= ZONE_Y_MIN && y <= ZONE_Y_MAX && x >= -ZONE_X_HALF && x <= ZONE_X_HALF) {
                    zone++;
                    if (v > MOVING_V || v < -MOVING_V) zoneMoving++;
                    if (nearest < 0 || y < nearest) nearest = y;
                }
            }
        }
        off += len;
    }
    printf("P,%lu,%lu,%lu,%d,%d,%ld\r\n", now, frameNo, numObj, zone, zoneMoving, nearest < 0 ? -1L : cm(nearest));
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(CLI_BAUD);
    Serial2.begin(DATA_BAUD);
    delay(1500);
    printf("==== radar_zone ====\r\n");

    // 等雷達回應 version（沒回應每 2 秒再問一次）
    while (true) {
        const int lines0 = cliLines;
        Serial1.print("version\n");
        const unsigned long t0 = millis();
        while (millis() - t0 < 2000) pumpCli();
        if (cliLines > lines0) break;
        printf("DIAG: no reply to version\r\n");
    }

    int ok = 0;
    for (int i = 0; i < CFG_LINES; i++) {
        if (sendCfgLine(RADAR_CFG[i], 2000)) ok++;
    }
    printf("CFG RESULT: %d/%d lines Done\r\n", ok, CFG_LINES);
    printf("ZONE: y %ld-%ld cm, x +-%ld cm\r\n", cm(ZONE_Y_MIN), cm(ZONE_Y_MAX), cm(ZONE_X_HALF));
}

void loop()
{
    pumpData();
    pumpCli();
    if (packetReady) {
        handlePacket(millis());
        packetReady = false;
    }
}
