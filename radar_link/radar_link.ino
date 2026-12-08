/*
 * 雷達 ↔ AMB82 連線測試（SmartPresence Part 2 前置驗證）
 *
 * 目的：確認 IWR6843ISK（插在 MMWAVEICBOOST 上）能不能直接用 UART 接 AMB82-MINI。
 *   1. Serial1（115200）送設定檔給雷達 CLI，印出雷達回覆 → 驗證「AMB82 → 雷達」和「雷達 → AMB82」
 *   2. Serial2（921600）收雷達點雲，找 magic word、解析幀標頭 → 驗證資料埠能收、收得完整
 *
 * 接線（方向以雷達為準）：
 *   ICBOOST J5.5 RS232 TX   → AMB82 D22（Serial1 RX）
 *   ICBOOST J5.7 RS232 RX   ← AMB82 D21（Serial1 TX）
 *   ICBOOST J6.9 MSS Logger → AMB82 D18（Serial2 RX）
 *   ICBOOST J5.4 GND        — AMB82 GND
 *   兩邊的 5 V / 3V3 不互接。
 *
 * Serial Monitor（115200）輸出：
 *   CLI> 雷達回覆的每一行
 *   F,幀號,點數,封包長度,累計幀數,掉幀數,錯誤封包數
 *   S,每秒收到的位元組數          ← 雷達沒送資料時，用這行看 Serial2 到底有沒有東西
 *
 * 注意：AMB82 的序列埠接收緩衝只有 128 bytes，921600 baud 約 1.4 ms 就滿，
 * 所以 loop 裡不能 delay，印字只在一幀收完之後（幀與幀之間有約 100 ms 空檔）。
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

// ---------- 資料埠：解析幀標頭 ----------
const uint8_t MAGIC[8] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07};
constexpr int HEADER_LEN = 40;    // magic 8 + 8 個 uint32
uint8_t hdr[HEADER_LEN];
int magicPos = 0;          // 目前比對到 magic 的第幾個位元組
int hdrPos = 0;            // 已收到的標頭位元組（含 magic）
uint32_t bodyLeft = 0;     // 標頭之後還要略過的位元組

uint32_t frames = 0, dropped = 0, badPackets = 0, lastFrameNo = 0;
unsigned long bytesThisSec = 0, secStart = 0;
bool havePending = false;
uint32_t pFrameNo, pPoints, pLen;

uint32_t readU32(const uint8_t* p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

void onHeader()
{
    const uint32_t totalLen = readU32(hdr + 12);
    const uint32_t frameNo = readU32(hdr + 20);
    const uint32_t numObj = readU32(hdr + 28);
    if (totalLen < HEADER_LEN || totalLen > 20000 || numObj > 500) {
        badPackets++;
        return;
    }
    if (frames > 0 && frameNo > lastFrameNo + 1) dropped += frameNo - lastFrameNo - 1;
    lastFrameNo = frameNo;
    frames++;
    bodyLeft = totalLen - HEADER_LEN;
    pFrameNo = frameNo;
    pPoints = numObj;
    pLen = totalLen;
    havePending = true;    // 等整個封包收完再印，避免印字時漏收
}

void pumpData()
{
    while (Serial2.available()) {
        const uint8_t b = (uint8_t)Serial2.read();
        bytesThisSec++;
        if (bodyLeft > 0) {
            bodyLeft--;
            continue;
        }
        if (magicPos < 8) {
            if (b == MAGIC[magicPos]) {
                hdr[magicPos++] = b;
            } else {
                magicPos = (b == MAGIC[0]) ? 1 : 0;
                if (magicPos) hdr[0] = b;
            }
            hdrPos = magicPos;
            continue;
        }
        hdr[hdrPos++] = b;
        if (hdrPos == HEADER_LEN) {
            onHeader();
            magicPos = 0;
            hdrPos = 0;
        }
    }
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(CLI_BAUD);
    Serial2.begin(DATA_BAUD);
    delay(1500);
    printf("==== radar_link test ====\r\n");

    // 先問版本：有回覆就代表 CLI 兩條線都通
    // 沒回覆就進入診斷模式：每 2 秒再問一次，並印出兩個序列埠各收到幾個 byte，
    // 方便邊調整接線／開關邊看結果，雷達一回應就繼續送設定檔。
    unsigned long diagRound = 0;
    while (true) {
        const int done0 = cliLines;
        Serial1.print("version\n");
        unsigned long rx1 = 0, rx2 = 0;
        const unsigned long t0 = millis();
        while (millis() - t0 < 2000) {
            while (Serial2.available()) { Serial2.read(); rx2++; }
            const int before = Serial1.available();
            rx1 += before;
            pumpCli();
        }
        if (cliLines > done0) break;
        printf("DIAG %lu: no reply to version, Serial1 rx=%lu bytes, Serial2 rx=%lu bytes\r\n", ++diagRound, rx1, rx2);
    }
    printf("RADAR CLI OK\r\n");

    int ok = 0;
    for (int i = 0; i < CFG_LINES; i++) {
        if (sendCfgLine(RADAR_CFG[i], 2000)) ok++;
    }
    printf("CFG RESULT: %d/%d lines Done\r\n", ok, CFG_LINES);
    secStart = millis();
}

void loop()
{
    pumpData();
    pumpCli();
    if (havePending && bodyLeft == 0) {
        havePending = false;
        printf("F,%lu,%lu,%lu,%lu,%lu,%lu\r\n", pFrameNo, pPoints, pLen, frames, dropped, badPackets);
    }
    const unsigned long now = millis();
    if (now - secStart >= 1000 && bodyLeft == 0) {
        printf("S,%lu\r\n", bytesThisSec);
        bytesThisSec = 0;
        secStart = now;
    }
}
