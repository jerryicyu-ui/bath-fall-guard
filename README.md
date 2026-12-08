# 浴室跌倒守護者 Bath Fall Guard

物聯網概論與應用 期末專案：以 TI IWR6843ISK 毫米波雷達 + Ameba AMB82-MINI 偵測浴室跌倒，不使用攝影機。
跌倒判斷在 AMB82 板上執行，結果經 MQTT 送到網頁儀表板，手機可即時查看並發出警報音。

- 展示影片：https://youtu.be/BLbvLwWbayo
- 報告：`docs/final_report.html`

## 資料夾

| 路徑 | 內容 |
|---|---|
| `fall_guard/` | AMB82 主程式：設定雷達、解析點雲、跌倒狀態機（無人／活動中／疑似跌倒／跌倒警報）、LED、Wi-Fi + MQTT |
| `dashboard/index.html` | 網頁儀表板（MQTT over WebSocket，broker.emqx.io），手機、電腦皆可開 |
| `analysis/fall_gui.py` | 電腦監看介面，顯示 AMB82 的判斷結果（`--pc` 改由電腦計算） |
| `analysis/fall_rule_sim.py` | 電腦版狀態機，重跑紀錄檔並與 AMB82 逐幀比對 |
| `scripts/radar_log.ps1` | 資料錄製腳本（含倒下時間標記） |
| `test-data/` | 錄製資料集與正式測試紀錄 |
| `radar_link/`、`radar_zone/`、`pin_probe/` | 前期連線與除錯用程式 |

## 使用

1. 複製 `fall_guard/secrets.h.example` 為 `fall_guard/secrets.h`，填入 Wi-Fi 帳密。
2. 燒錄 `fall_guard` 到 AMB82。開機順序：雷達先上電並按 NRST，再重置 AMB82。
3. 開啟 `dashboard/index.html`，或執行 `python analysis/fall_gui.py`。
