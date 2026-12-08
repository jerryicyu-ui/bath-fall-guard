/*
 * pin_probe：把 AMB82 當簡易電壓表，檢查 ICBOOST 的 P6（SOP0）與 3.3 V 供電。
 *
 * 接線（只接 3.3 V 以下的腳，絕對不要接 J5 pin 2 的 5 V）：
 *   A0（D11）← ICBOOST J6 pin 19（SOP0）
 *   A1（D10）← ICBOOST J5 pin 1（3V3）
 *   GND      ← ICBOOST J5 pin 4（原本的 GND 線不動）
 *
 * Serial Monitor（115200）每 0.5 秒印一行：
 *   A0 SOP0 mV: 平均 (最小-最大) | A1 3V3 mV: 平均 (最小-最大)
 * 最小與最大差很多（跳來跳去）代表那支腳沒接到東西（浮接）。
 */

constexpr int SAMPLES = 40;

static void measure(uint32_t pin, long& avg, long& mn, long& mx) {
    long sum = 0;
    mn = 100000;
    mx = -1;
    for (int i = 0; i < SAMPLES; i++) {
        const long mv = (long)analogRead(pin) * 3300L / 1024L;
        sum += mv;
        if (mv < mn) mn = mv;
        if (mv > mx) mx = mv;
        delay(2);
    }
    avg = sum / SAMPLES;
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    printf("==== pin_probe ====\r\n");
}

void loop() {
    long a0, a0min, a0max, a1, a1min, a1max;
    measure(A0, a0, a0min, a0max);
    measure(A1, a1, a1min, a1max);
    printf("A0 SOP0 mV: %ld (%ld-%ld) | A1 3V3 mV: %ld (%ld-%ld)\r\n", a0, a0min, a0max, a1, a1min, a1max);
    delay(400);
}
