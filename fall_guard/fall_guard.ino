/*
 * 浴室跌倒守護者：AMB82 主程式（雷達擷取 + 跌倒判斷，全部在 AMB82 上執行）
 *
 * 1. 設定 IWR6843ISK（Serial1，115200），接收點雲（Serial2，921600）
 * 2. 解析 TLV 類型 1「偵測點」：每點 x、y、z（m）與徑向速度 v（m/s）
 * 3. 每幀算出地面點、高處點、移動點，送進跌倒狀態機
 *    （規則與參數和 analysis/fall_rule_sim.py 相同；點座標先四捨五入到公分，與電腦端記錄一致）
 * 4. 板上 LED 顯示狀態：
 *      無人 → 全暗　活動中 → 綠燈　疑似跌倒 → 藍燈閃爍　跌倒警報 → 藍燈恆亮
 * 5. Wi-Fi + MQTT：狀態與特徵每秒發布一次（狀態改變時立即發布），網頁儀表板訂閱後即時顯示
 *      broker.emqx.io:1883
 *      bathguard/<裝置ID>/status  （retained，JSON）  bathguard/<裝置ID>/event（狀態改變）
 *    Wi-Fi 帳密放在 secrets.h（不上傳；範本 secrets.h.example）。連不上網路時跌倒判斷與 LED 照常運作。
 *
 * 安裝：雷達板轉 90°、離地 0.6 m，雷達座標 x 軸為垂直方向（高度 = 0.6 m + x），z 為左右，y 為距離。
 *
 * 接線：ICBOOST J5.5 → D22、J5.7 ← D21、J6.9 → D18、J5.4 — GND；ICBOOST P6（SOP0）插跳線帽
 *
 * Serial Monitor（115200）每幀輸出：
 *   Q,幀號,x_cm,y_cm,z_cm,v_cm/s                      ← 每一個點（電腦端可記錄、重播）
 *   S,幀號,狀態碼,狀態,地面點x100,高處點x100,移動點    ← AMB82 的判斷結果（0 無人 1 活動中 2 疑似跌倒 3 跌倒警報）
 *   P,時間ms,幀號,全部點數,區域內點數,區域內移動點數,區域內最近距離cm
 *   EVENT,時間ms,舊狀態,新狀態                          ← 狀態改變時
 *
 * 注意：AMB82 的序列埠接收緩衝只有 128 bytes，loop 裡不能 delay，印字只在一幀收完之後。
 */

#include <WiFi.h>
#include <PubSubClient.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#define WIFI_SSID "Network_SSID"
#define WIFI_PASS "Password"
#endif

constexpr unsigned long CLI_BAUD = 115200;
constexpr unsigned long DATA_BAUD = 921600;

// ---------- MQTT ----------
const char* const MQTT_HOST = "broker.emqx.io";   // 公開 broker；網頁端用 wss://broker.emqx.io:8084/mqtt
constexpr uint16_t MQTT_PORT = 1883;
const char* const DEVICE_ID = "itilab-bfg01";     // 與 dashboard/index.html 的 DEVICE_ID 相同
constexpr unsigned long PUBLISH_MS = 1000;        // 心跳：每秒發布一次狀態

// TI mmWave SDK 3.x 的 IWR6843ISK 預設設定（3D、3 TX、4 RX、每 100 ms 一幀）
// clutterRemoval 關閉：要看得到靜止（躺著不動）的人；guiMonitor 只要偵測點（TLV 1）。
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
    "bpmCfg -1 0 0 1",    // SDK 3.6 的 68xx demo 要求必須設定（設為 0 = 關閉）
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

// ================= 跌倒判斷（與 analysis/fall_rule_sim.py 相同） =================
// 區域與高度（公分）
constexpr long H0_CM = 60;                         // 雷達離地高度
constexpr long RANGE_MIN_CM = 50, RANGE_MAX_CM = 200;   // 淋浴區距離範圍
constexpr long SIDE_HALF_CM = 80;                  // 左右範圍 ±
constexpr long FLOOR_BOTTOM_CM = -30, FLOOR_TOP_CM = 30;    // 地面點高度範圍
constexpr long HIGH_BOTTOM_CM = 90, HIGH_TOP_CM = 190;      // 高處點（站著的上半身）高度範圍

// 時間（幀，每幀 100 ms）與門檻
constexpr int FPS = 10;
constexpr int WIN = 1 * FPS;           // 特徵平滑視窗 1 秒
constexpr int HIGH_WIN = 2 * FPS;      // 「不在高處」用 2 秒視窗（避免蹲姿誤判）
constexpr double PRESENCE_HIGH = 0.2;  // 高處點平均 > 此值 → 有人站著
constexpr long PRESENCE_MOVE = 2;      // 1 秒內移動點 >= 此值 → 有人在動
constexpr long BURST_MOVE = 10;        // 1 秒內移動點 >= 此值 → 一陣大動作
constexpr long BURST_MEMORY = 5 * FPS; // 大動作後 5 秒內出現地面點才算疑似跌倒
constexpr double FLOOR_ON = 0.5;       // 地面點平均 >= 此值 → 地上有人
constexpr double HIGH_OFF = 0.05;      // 2 秒高處點平均 <= 此值 → 不在高處
constexpr double GETUP_HIGH = 0.4;     // 高處點平均 > 此值 → 站起來了
constexpr double FLOOR_CONFIRM = 0.3;  // 疑似期間地面點平均 >= 此值 → 確認跌倒
constexpr long T_ALARM = 3 * FPS;      // 疑似跌倒持續 3 秒 → 警報（展示用；實際浴室建議 30–60 秒）
constexpr long T_LONG_LIE = 30 * FPS;  // 沒看到倒下動作，但躺在地上 30 秒 → 也警報
constexpr long T_EMPTY = 3 * FPS;      // 3 秒完全沒有人的點 → 無人

enum State { EMPTY = 0, ACTIVE = 1, SUSPECT = 2, ALARM = 3 };
const char* const STATE_NAME[] = {"EMPTY", "ACTIVE", "SUSPECT", "ALARM"};

// 固定長度的滑動視窗（存整數，回傳總和與平均）
struct Window {
    long buf[HIGH_WIN];
    int cap, n, head;
    long sum;
    void init(int c) { cap = c; n = 0; head = 0; sum = 0; }
    void push(long v)
    {
        if (n == cap) sum -= buf[head];
        else n++;
        buf[head] = v;
        sum += v;
        head = (head + 1) % cap;
    }
    double avg() const { return n ? (double)sum / n : 0.0; }
};

struct FallDetector {
    State state;
    Window floorW, highW, highLong, moveW;
    long sinceBurst, sincePresence, suspectFrames, floorFrames;
    double suspectFloorSum;
    double f, hi;     // 最近一次的平均值（輸出用）
    long mv;

    void init()
    {
        state = EMPTY;
        floorW.init(WIN);
        highW.init(WIN);
        highLong.init(HIGH_WIN);
        moveW.init(WIN);
        sinceBurst = sincePresence = 1000000000L;
        suspectFrames = floorFrames = 0;
        suspectFloorSum = 0;
        f = hi = 0;
        mv = 0;
    }

    State update(long floorPts, long highPts, long movingPts)
    {
        floorW.push(floorPts);
        highW.push(highPts);
        highLong.push(highPts);
        moveW.push(movingPts);
        f = floorW.avg();
        hi = highW.avg();
        const double hiLong = highLong.avg();
        mv = moveW.sum;

        sinceBurst = (mv >= BURST_MOVE) ? 0 : sinceBurst + 1;
        const bool present = hi > PRESENCE_HIGH || mv >= PRESENCE_MOVE || f >= FLOOR_ON;
        const bool anything = f > 0 || hi > 0 || mv > 0;
        sincePresence = anything ? 0 : sincePresence + 1;
        const bool onFloor = f >= FLOOR_ON && hiLong <= HIGH_OFF;
        floorFrames = onFloor ? floorFrames + 1 : 0;

        State s = state;
        switch (s) {
        case EMPTY:
            if (present) s = ACTIVE;
            break;
        case ACTIVE:
            if (onFloor && sinceBurst <= BURST_MEMORY) {
                s = SUSPECT;
                suspectFrames = 0;
                suspectFloorSum = 0;
            } else if (floorFrames >= T_LONG_LIE) {
                s = ALARM;
            } else if (sincePresence >= T_EMPTY) {
                s = EMPTY;
            }
            break;
        case SUSPECT:
            suspectFrames++;
            suspectFloorSum += f;
            if (hi > GETUP_HIGH) {
                s = ACTIVE;                     // 站起來了
            } else if (sincePresence >= T_EMPTY) {
                s = EMPTY;                      // 人走出去了
            } else if (suspectFrames >= T_ALARM) {
                s = (suspectFloorSum / suspectFrames >= FLOOR_CONFIRM) ? ALARM : ACTIVE;
            }
            break;
        case ALARM:
            if (hi > GETUP_HIGH) s = ACTIVE;
            break;
        }
        state = s;
        return s;
    }
};

FallDetector detector;

// ---------- LED ----------
constexpr uint8_t PIN_OK_LED = LED_G;      // 綠：有人、正常
constexpr uint8_t PIN_ALARM_LED = LED_B;   // 藍：疑似跌倒（閃）/ 跌倒警報（亮）

void updateLeds(unsigned long now)
{
    const State s = detector.state;
    digitalWrite(PIN_OK_LED, s == ACTIVE ? HIGH : LOW);
    bool alarmOn = false;
    if (s == ALARM) alarmOn = true;
    else if (s == SUSPECT) alarmOn = (now / 250) % 2 == 0;
    digitalWrite(PIN_ALARM_LED, alarmOn ? HIGH : LOW);
}

// ---------- Wi-Fi + MQTT ----------
// 網路動作只在「一幀剛處理完」時執行：雷達每 100 ms 送一包（約 3 ms 傳完），
// 其餘約 95 ms 的空檔可以做網路 I/O，不會讓 128 bytes 的接收緩衝溢位。
char ssid[] = WIFI_SSID;
char pass[] = WIFI_PASS;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
char topicStatus[64], topicEvent[64], clientId[40];
unsigned long lastPublish = 0, lastMqttTry = 0, lastWifiTry = 0;
int lastPublishedState = -1;
unsigned long alarmCount = 0, mqttPublished = 0;

bool connectWiFi(int attempts)
{
    for (int i = 0; i < attempts; i++) {
        printf("WIFI: connecting to %s ...\r\n", ssid);
        const int st = (pass[0] == '\0') ? WiFi.begin(ssid) : WiFi.begin(ssid, pass);
        if (st == WL_CONNECTED) {
            IPAddress ip = WiFi.localIP();
            printf("WIFI: connected, IP %d.%d.%d.%d\r\n", ip[0], ip[1], ip[2], ip[3]);
            return true;
        }
    }
    printf("WIFI: not connected (fall detection keeps running offline)\r\n");
    return false;
}

void publishStatus(unsigned long now, uint32_t frameNo)
{
    char payload[200];
    snprintf(payload, sizeof(payload),
             "{\"state\":\"%s\",\"code\":%d,\"floor\":%ld,\"high\":%ld,\"move\":%ld,"
             "\"frame\":%lu,\"uptime\":%lu,\"alarms\":%lu}",
             STATE_NAME[detector.state], (int)detector.state,
             (long)(detector.f * 100 + 0.5), (long)(detector.hi * 100 + 0.5), detector.mv,
             (unsigned long)frameNo, now / 1000, alarmCount);
    if (mqtt.publish(topicStatus, payload, true)) mqttPublished++;   // retained：網頁一打開就拿到最新狀態
}

void publishEvent(unsigned long now, int from, int to)
{
    char payload[120];
    snprintf(payload, sizeof(payload), "{\"from\":\"%s\",\"to\":\"%s\",\"uptime\":%lu,\"alarms\":%lu}",
             STATE_NAME[from], STATE_NAME[to], now / 1000, alarmCount);
    mqtt.publish(topicEvent, payload);
}

// 每處理完一幀呼叫一次
void netService(unsigned long now, uint32_t frameNo, int prevState)
{
    if (WiFi.status() != WL_CONNECTED) {
        if (now - lastWifiTry > 60000) {    // 斷線時每 60 秒重試（重試會阻塞數秒，期間少收幾幀）
            lastWifiTry = now;
            connectWiFi(1);
        }
        return;
    }
    if (!mqtt.connected()) {
        if (now - lastMqttTry > 5000) {
            lastMqttTry = now;
            if (mqtt.connect(clientId)) {
                printf("MQTT: connected to %s, topic %s\r\n", MQTT_HOST, topicStatus);
                lastPublishedState = -1;    // 重新連上後立刻發布一次
            } else {
                printf("MQTT: connect failed, rc=%d\r\n", mqtt.state());
            }
        }
        return;
    }
    mqtt.loop();
    const int s = (int)detector.state;
    if (s != prevState) publishEvent(now, prevState, s);
    if (s != lastPublishedState || now - lastPublish >= PUBLISH_MS) {
        publishStatus(now, frameNo);
        lastPublish = now;
        lastPublishedState = s;
    }
}

// ---------- 資料埠：收完整封包再解析 ----------
const uint8_t MAGIC[8] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07};
constexpr int HEADER_LEN = 40;
constexpr int MAX_PACKET = 4096;
uint8_t pkt[MAX_PACKET];
uint32_t pktLen = 0;
uint32_t pktPos = 0;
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
        if (pktPos == 16) {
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

    long floorPts = 0, highPts = 0, movingPts = 0;
    int zone = 0, zoneMoving = 0;
    long nearest = -1;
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
                const long x = cm(readF32(p)), y = cm(readF32(p + 4)), z = cm(readF32(p + 8)), v = cm(readF32(p + 12));
                printf("Q,%lu,%ld,%ld,%ld,%ld\r\n", frameNo, x, y, z, v);
                // 淋浴區內的點：分地面 / 高處，計算移動點
                if (y >= RANGE_MIN_CM && y <= RANGE_MAX_CM && z >= -SIDE_HALF_CM && z <= SIDE_HALF_CM) {
                    const long h = H0_CM + x;
                    if (h >= FLOOR_BOTTOM_CM && h < FLOOR_TOP_CM) floorPts++;
                    else if (h >= HIGH_BOTTOM_CM && h < HIGH_TOP_CM) highPts++;
                    if (v != 0) movingPts++;
                    zone++;
                    if (v != 0) zoneMoving++;
                    if (nearest < 0 || y < nearest) nearest = y;
                }
            }
        }
        off += len;
    }

    const State before = detector.state;
    const State s = detector.update(floorPts, highPts, movingPts);
    if (s == ALARM && before != ALARM) alarmCount++;
    printf("S,%lu,%d,%s,%ld,%ld,%ld\r\n", frameNo, (int)s, STATE_NAME[s],
           (long)(detector.f * 100 + 0.5), (long)(detector.hi * 100 + 0.5), detector.mv);
    printf("P,%lu,%lu,%lu,%d,%d,%ld\r\n", now, frameNo, numObj, zone, zoneMoving, nearest);
    if (s != before) printf("EVENT,%lu,%s,%s\r\n", now, STATE_NAME[before], STATE_NAME[s]);
    netService(now, frameNo, (int)before);
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(CLI_BAUD);
    Serial2.begin(DATA_BAUD);
    pinMode(PIN_OK_LED, OUTPUT);
    pinMode(PIN_ALARM_LED, OUTPUT);
    digitalWrite(PIN_OK_LED, LOW);
    digitalWrite(PIN_ALARM_LED, LOW);
    detector.init();
    delay(1500);
    printf("==== fall_guard ====\r\n");

    // 先連網路（會阻塞數秒），再設定雷達，避免連線期間點雲資料塞爆接收緩衝
    snprintf(topicStatus, sizeof(topicStatus), "bathguard/%s/status", DEVICE_ID);
    snprintf(topicEvent, sizeof(topicEvent), "bathguard/%s/event", DEVICE_ID);
    snprintf(clientId, sizeof(clientId), "amb82-%s-%lu", DEVICE_ID, (unsigned long)(millis() % 100000));
    connectWiFi(3);
    lastWifiTry = millis();
    wifiClient.setNonBlockingMode();
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setSocketTimeout(2);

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
    printf("FALL RULE: alarm after %ld s on floor, empty after %ld s\r\n", T_ALARM / FPS, T_EMPTY / FPS);
}

void loop()
{
    pumpData();
    pumpCli();
    if (packetReady) {
        handlePacket(millis());
        packetReady = false;
    }
    updateLeds(millis());
}
