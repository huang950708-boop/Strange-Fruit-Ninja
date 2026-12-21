# Strange Fruit Ninja｜STM32 體感切水果

把 STM32 開發板固定在劍身上，將劍尖指向螢幕中央，按下 **SPACE** 就能揮劍切水果。遊戲支援單人 Wi-Fi 體感操作，也能直接用滑鼠試玩。

STM32 透過 MotionFX 6X 估測姿態，將四元數（Quaternion）傳給電腦。Python 以劍尖指向決定畫面上的位置，以重力方向決定畫面的上下。無論握劍時板子朝左、朝上或朝右，校正後向上揮，游標就會往上移。

[滑鼠試玩](#滑鼠試玩) · [連接體感劍](#連接體感劍) · [操作與計分](#操作與計分) · [系統架構](#系統架構) · [常見問題](#常見問題)

## 滑鼠試玩

先準備 Python 3。以下指令以 Python 3.12 和 Pygame 2.6.1 為例，建議在虛擬環境中執行。

```bash
git clone https://github.com/huang950708-boop/Strange-Fruit-Ninja.git
cd Strange-Fruit-Ninja/fruit_ninja_game_python
python -m pip install pygame==2.6.1
python game.py
```

按空白鍵或點一下滑鼠開始，移動滑鼠切過水果。遊戲從目前工作目錄載入 `resource/` 下的背景、字型、音樂與音效，請在 `fruit_ninja_game_python/` 內啟動。

## 連接體感劍

### 1. 接好控制器

韌體專案使用 **B-L475E-IOT01A1**（STM32L475VGT6），搭配板載 LSM6DSL 六軸 IMU、Wi-Fi 模組與兩顆外接按鈕。

| 按鈕 | Arduino 排針 | STM32 GPIO | CubeMX 標籤 |
| --- | --- | --- | --- |
| SPACE | D2 | PD14 | `BTN_SPACE` |
| ESC | D3 | PB0 | `BTN_ESC` |

兩個輸入都啟用內部下拉，按下時為高電位。使用三線式 3.3 V 按鈕模組時，將 VCC 接 3V3、GND 接 GND，訊號腳接上表對應的排針。韌體在按下狀態穩定 30 ms 後送出一次事件，長按不連發。板載 USER 鍵未綁定遊戲操作。

目前的劍身長軸對應 MotionFX 機體座標的 **+Y 軸**。板子可以繞劍身長軸轉動，若改變長軸的安裝方向，請一併檢查 [controller.py](fruit_ninja_game_python/controller.py) 的 `BLADE_AXIS`。

### 2. 設定 Wi-Fi 與電腦 IP

電腦執行 TCP Server，STM32 主動連到電腦。兩端須在可互相連線的區域網路內。

1. 讓電腦連上要使用的 Wi-Fi，查詢該網路介面的 IPv4 位址。Windows 可執行 `ipconfig`。
2. 複製 [secrets.h.example](Fruit_Ninja_stm32/Core/Inc/secrets.h.example) 到同一個目錄，將副本命名為 `secrets.h`。
3. 保留標頭檔原有的 include guard，修改下列三個巨集。範例假設**電腦**的 IPv4 位址是 `192.168.1.42`。

```c
#define GAME_WIFI_SSID      "YOUR_WIFI_NAME"
#define GAME_WIFI_PASSWORD  "YOUR_WIFI_PASSWORD"
#define GAME_SERVER_IP      {192, 168, 1, 42}
```

`GAME_SERVER_IP` 使用四個整數，請勿填入路由器或 STM32 的 IP。`secrets.h` 已列入 [.gitignore](.gitignore)，請只提交範本。切換熱點或電腦取得新 IP 後，需更新設定、重新編譯並燒錄。

### 3. 編譯韌體並開始遊戲

1. 在 STM32CubeIDE 匯入現有專案，選擇 [Fruit_Ninja_stm32/](Fruit_Ninja_stm32/) 子目錄。儲存庫根目錄也有一份 `.project`，請確認匯入的是包含 `.cproject` 和 `.ioc` 的子目錄。
2. 選擇 **Debug** 組態並 Build。專案已包含 MotionFX 標頭檔與 Cortex-M4F 靜態函式庫，預設 `IMU_STANDALONE` 為 `0`。
3. 在電腦的 `fruit_ninja_game_python/` 目錄啟動遊戲，允許程式在使用中的區域網路接收 TCP 連線。

   ```bash
   python game.py --wifi
   ```

4. 透過 ST-LINK 將韌體燒錄到開發板並執行。若已燒錄，直接上電即可。
5. 等主畫面出現 **STM32 CONNECTED!**，確認接收頻率大於 0 Hz。將劍尖指向螢幕中央，按 **SPACE** 開始。每局會用下一筆可用的姿態自動校正。

預設使用 **TCP 8002**。若改用 `python game.py --wifi --port 9000`，請同步將 [wifi_task.c](Fruit_Ninja_stm32/Core/Src/wifi_task.c) 的 `GAME_TCP_PORT` 改為 `9000U`，再重新編譯與燒錄。

## 操作與計分

| 畫面 | SPACE | ESC |
| --- | --- | --- |
| 主畫面 | 開始新局並校正 | 離開程式 |
| 遊玩中 | 暫停 | 將目前指向設為螢幕中心 |
| 暫停中 | 繼續，保留原本的校正 | 回主畫面 |
| Game Over | 回主畫面，再按一次開始新局 | 離開程式 |

鍵盤也能使用上述按鍵。遊玩中可按 `P` 暫停，主畫面、暫停畫面與結算畫面也接受鍵盤 Enter。

- **生命值**：漏接一顆水果或切到一顆炸彈各扣一命。生命歸零時結算。
- **連擊**：在 0.5 秒內再切到水果可延續 Combo，倍率最高 5 倍。切到炸彈會中斷連擊。
- **難度**：分數越高，目標出現得越頻繁，重力和炸彈機率也會提高。
- **最高分**：High Score 在同一次執行期間跨局保留。關閉遊戲後清零，不寫入存檔。

## 系統架構

```mermaid
flowchart LR
    IMU["LSM6DSL"] --> Fusion["IMU Task<br/>MotionFX 6X"]
    Fusion -->|IMUSample| Input["Gesture Task"]
    Keys["SPACE / ESC"] --> Input
    Input -->|最新姿態| WiFi["WiFi Task"]
    Input -->|按鈕事件| WiFi
    WiFi -->|TCP 8002| PC["controller.py<br/>方向投影與校正"]
    PC --> Game["game.py<br/>碰撞、計分與畫面"]
```

| 處理階段 | 工作內容 |
| --- | --- |
| [imu_task.c](Fruit_Ninja_stm32/Core/Src/imu_task.c) | 以 200 Hz 為目標讀取加速度與角速度，以實際時間差呼叫 MotionFX，輸出正規化四元數與線性加速度。 |
| [gesture_task.c](Fruit_Ninja_stm32/Core/Src/gesture_task.c) | 每兩筆 IMU 樣本發布一次姿態，另行處理按鈕去彈跳。姿態佇列只保留最新一筆，按鈕事件獨立排隊。 |
| [wifi_task.c](Fruit_Ninja_stm32/Core/Src/wifi_task.c) | 每 10 ms 檢查一次姿態佇列，合併待送的按鈕事件，傳送失敗後嘗試重連。 |
| [controller.py](fruit_ninja_game_python/controller.py) | 背景執行緒接收 TCP 資料，將劍身方向投影為範圍 0 到 1 的畫面座標。 |
| [game.py](fruit_ninja_game_python/game.py) | 以 100 FPS 為目標更新遊戲，用前後兩個劍尖位置形成的線段判定碰撞。 |

主畫面的 Hz 統計最近一秒收到的有效姿態筆數。這個數字、IMU 更新率和遊戲 FPS 分別量測不同階段。

### 為什麼換握法仍能向上揮？

MotionFX 6X 用陀螺儀追蹤旋轉，再用加速度計估測重力方向。韌體保留 ENU 座標中的垂直參考，直接傳送四元數。Python 將劍身的 +Y 軸旋轉到這個座標系，得到劍尖方向。

校正時，程式用劍尖方向當作正前方，再用世界座標的 +Z 軸建立畫面的右方和上方。之後把每一筆劍尖方向投影到這兩個固定方向上。只繞劍身長軸旋轉（桶滾）時，劍尖指向不變，游標也會留在原位。

目前追蹤的是**指向**。保持劍身方向不變、只平移整把劍時，理想上游標會留在原位。6X 沒有磁力計提供絕對航向，長時間遊玩若發現水平偏移，可對準畫面中央按 ESC 重新校正。

### TCP 資料格式

STM32 向電腦傳送 ASCII 文字，每行以 `\n` 結束。TCP 一次接收可能包含半行或多行，接收端會保留不完整的行並略過空行。

```text
# ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<ax>,<ay>,<az>
# BTN,SPACE
# BTN,ESC
# PING
```

- `ATT` 包含 STM32 取樣時間（ms）、順序為 **x, y, z, w** 的四元數，以及三軸線性加速度（g）。目前僅保留加速度供觀察，游標位置不做加速度二次積分。
- `BTN` 只表示按鍵事件，由遊戲依當前畫面決定動作。
- `PING` 在一段時間沒有其他資料可送時用於檢查連線，不計入姿態接收率。目前未啟用震動回傳。

## 調整操作手感

修改 [config.py](fruit_ninja_game_python/config.py) 後重新啟動遊戲即可。

| 參數 | 預設值 | 調整方式 |
| --- | --- | --- |
| `SWEEP_RANGE_X` / `SWEEP_RANGE_Y` | `0.30` / `0.25` | 輕揮就碰到邊界時調大。需要揮得太遠時調小。 |
| `INVERT_X` / `INVERT_Y` | `False` / `False` | 左右或上下顛倒時，切換對應軸。 |
| `LIVES` | `100` | 每局初始生命值。 |
| `COMBO_WINDOW` | `0.5` | 連擊可間隔的秒數。 |

## 常見問題

| 現象 | 先檢查什麼 |
| --- | --- |
| 找不到字型、背景或音效 | 確認工作目錄是 `fruit_ninja_game_python/`，且保留完整的 `resource/`。 |
| 停在 `WAITING FOR STM32...` | 查看 USART1（115200 baud）。若顯示 `AP connection failed`，檢查 SSID 與密碼。若顯示 `Server unavailable`，檢查電腦 IPv4、TCP 埠、防火牆及熱點是否允許裝置互連。 |
| 已連線但顯示 0 Hz | 查看序列埠的 `att`、`invalid`、`max_send_ms`，分辨有沒有送出有效姿態、是否有格式錯誤，或單次傳送是否耗時過長。 |
| 校正時游標一直在中央 | 劍尖接近垂直向上或向下的 10° 範圍時，程式會等候可用方向。將劍尖指回螢幕中央再按 ESC。 |
| 找不到 MotionFX 函式庫 | 確認使用 Debug 組態，並檢查 `Middlewares/ST/STM32_MotionFX_Library/Lib/` 下的 `MotionFX_CM4F_wc32_ot_hard.a` 與連結器搜尋路徑。 |
| TCP 埠被占用或舊測試工具沒有輸出 | 關閉其他監聽 8002 的程式。`Host/receiver.py` 只解析舊版六欄 ATT，`mock_stm32_wifi.py` 使用 UDP 5005。測試目前的 TCP 協定請直接執行 `python game.py --wifi`。 |

硬體與姿態估測可參閱 ST 的 [B-L475E-IOT01A 使用手冊（UM2153）](https://www.st.com/resource/en/user_manual/dm00347848.pdf) 與 [MotionFX 使用手冊（UM2220）](https://www.st.com/resource/en/user_manual/dm00394369-getting-started-with-motionfx-sensor-fusion-library-in-xcubemems1-expansion-for-stm32cube-stmicroelectronics.pdf)。
