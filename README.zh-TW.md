[English](README.md) · **繁體中文**

# powermon

我家電表上的 LED 每 0.1 Wh 閃一次。用一顆光電二極體盯著它，ESP8266 數閃了幾下，三位數顯示器顯示瓦數，瓦數和 kWh 透過 MQTT 送進 Home Assistant。

會有這個專案，是因為原本的韌體（`Duco RF Gateway + Power Monitor v1.0`）把 broker 位址寫死在程式裡。後來 broker 換了位址，原始碼卻早就不見了，那個盒子沒辦法改連過去。我從 flash dump（2026-09-08）撈出來的字串加上自己的硬體筆記把它重寫一次，broker 改成設定值。Duco/CC1101 無線那一半沒有重做。

> 2026-10-27 起，我自己的電表改由 ESP32-C3 SuperMini 讀，跑的是 [`c3-port` 分支](https://github.com/Hydr0neFN/powermon/tree/c3-port)。這個分支是 ESP8266（ESP-12E）版。

## 在飄來飄去的訊號裡找閃光

光電二極體看到的閃光很小，底下的暗位準又會跟著室內光線和感測器貼的位置移動，固定門檻得一直重調。[`src/pulse.h`](src/pulse.h) 用緩慢的平均值追暗位準，用峰值追蹤器抓閃光高度，超過兩者之間 60 % 就算一下，掉回 35 % 以下才重新待命。閃光要先高出暗位準至少 36 個 count 才開始計數，兩個脈衝之間最少隔 15 ms。

![脈衝偵測器模擬：室內光慢慢變亮時 17 次閃光全部數到；突然變亮後只剩之前的 4 次](docs/img/threshold.png)

右圖呈現的是這個分支確實存在的弱點。暗位準只在訊號低於待命線時才更新，所以光線突然跳高超過閃光高度的一半左右，偵測器就卡住了，要等光線掉回去或板子重開。C3 分支會把持續太久的「閃光」當成光線變化，重新學習。

## 接線

| 零件 | ESP-12E 腳位 | 說明 |
|---|---|---|
| 光電二極體 | `A0` | 用類比讀，因為擺幅太小，推不動數位腳 |
| TM1637 CLK | `D3`（GPIO0） | 開機 strap 腳；TM1637 閒置時是高電位，所以沒事 |
| TM1637 DIO | `D4`（GPIO2） | 同上 |

## 跑起來

在原始碼旁邊放一個 `data/cfg.json`（`data/` 已 gitignore）：

```json
{"wifiSsid":"...","wifiPass":"...","mqttHost":"broker.local","mqttPort":1883,
 "mqttUser":"powermon","mqttPass":"...","prefix":"power","nodeId":"powermon",
 "pulsesPerKwh":10000,"energyOffsetKwh":0}
```

```bash
pio run -t uploadfs                              # 設定檔，走 USB
pio run -t upload                                # 韌體，走 USB
pio run -t upload --upload-port powermon.local   # 之後更新走 WiFi
```

之後同樣的設定可以在 `http://powermon.local/` 網頁上改。把電量偏移填成實體電表現在的讀數，兩邊就會一致（改這個值會讓脈衝數從頭算）。`uploadfs` 不要隨手再跑：它會把存下來的累計值一起洗掉。

Home Assistant 透過 MQTT discovery 會看到四個感測器：功率、電量、感測器訊號、WiFi 訊號。原始訊息是 `power/powermon/state`，每 10 秒一筆：

```json
{"watts":..,"total_kwh":..,"swing":..,"baseline":..,"rssi":..,"uptime_s":..}
```

`swing` 低於 12 個 ADC count 代表偵測器在用猜的：把感測器挪一下。

## 幾個看起來奇怪的決定

- **ADC 每 5 ms 讀一次，不是每 1 ms。** `analogRead()` 和射頻校正共用同一顆轉換器。用 1 kHz 讀，WiFi 連上約 20 秒就斷。
- **WiFi modem sleep 關掉。** 睡著的 station 可能程式還在跑、卻不再回應，反正這塊板子插市電。
- **瓦數取 10 秒平均。** 60 W 的燈泡六秒才一個脈衝。某個區間完全沒脈衝時，讀數的上限由「已經安靜多久」決定。
- **開機後顯示 `-1`**，等到可信的脈衝出現為止：先暖機 30 秒，在那之前什麼都不發佈。偵測器還沒穩定時曾經報出約 10 kW。
- **00:30 到 07:30（中歐時間）螢幕熄掉**，因為躺在床上看得到它。
- **累計值每 0.01 kWh 或每 10 分鐘才寫一次**，省 flash 壽命。斷電最多掉這麼多。
- **斷線原因會記進 log。** 802.11 代碼 8 是 AP 把我們踢掉，200 是 beacon timeout，15 是交握失敗；光看 `WiFi.status()` 分不出來。
- **MQTT keepalive 設 60 秒**，如果用函式庫預設的 15 秒，`loop()` 一卡就得重連。
- **沒有備援 AP。** 一顆射頻同時兼兩邊，偏偏會在連線最吃力的時候拖累它。WiFi 設定寫錯就接 USB 處理。

## 限制

網頁和 OTA **都沒有密碼**。同一個網路上的任何人都能改設定、刷韌體，請只放在信得過的區網。

授權 MIT，見 [LICENSE](LICENSE)。
