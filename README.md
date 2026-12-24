**English** · [繁體中文](README.zh-TW.md)

# powermon

My electricity meter blinks an LED once per 0.1 Wh. A photodiode watches it, an ESP8266 counts the blinks, shows the watts on a three-digit display and sends watts and kWh to Home Assistant over MQTT.

It exists because the firmware it replaced (`Duco RF Gateway + Power Monitor v1.0`) had the broker's address compiled in. The broker then moved; with the source no longer available, the box could not be pointed at the new address. I rebuilt it from strings recovered out of a flash dump (2026-09-08) and my hardware notes, and made the broker a setting. The Duco/CC1101 radio half is not reimplemented.

> Since 2026-10-27 my own meter is read by an ESP32-C3 SuperMini running the [`c3-port` branch](https://github.com/Hydr0neFN/powermon/tree/c3-port). This branch is the ESP8266 (ESP-12E) version.

## Finding a blink in a drifting signal

The flash seen by the photodiode is small and sits on a dark level that moves with room light and with how the sensor is seated, so a fixed threshold would need retuning. [`src/pulse.h`](src/pulse.h) tracks the dark level with a slow average and the flash height with a peak follower, counts above 60 % of the way between them and re-arms below 35 %. Nothing counts until a flash has stood at least 36 counts clear of the dark level, and two pulses cannot be closer than 15 ms.

![Simulation of the pulse detector: with room light creeping up, all 17 flashes are counted; after a sudden jump only the 4 before it are](docs/img/threshold.png)

The right panel is a real weakness of this branch. The dark level only adapts while the signal is below the re-arm line, so a sudden jump of more than about half the flash height leaves it stuck until the light drops again or the board reboots. The C3 branch treats a "flash" that lasts too long as a lighting change and relearns.

## Wiring

| Part | ESP-12E pin | Note |
|---|---|---|
| Photodiode | `A0` | analog, because the swing is too small to flip a digital input |
| TM1637 CLK | `D3` (GPIO0) | a boot strap pin; fine because the TM1637 idles high |
| TM1637 DIO | `D4` (GPIO2) | same |

## Running it

Put a `data/cfg.json` next to the sources (`data/` is gitignored):

```json
{"wifiSsid":"...","wifiPass":"...","mqttHost":"broker.local","mqttPort":1883,
 "mqttUser":"powermon","mqttPass":"...","prefix":"power","nodeId":"powermon",
 "pulsesPerKwh":10000,"energyOffsetKwh":0}
```

```bash
pio run -t uploadfs                              # config, over USB
pio run -t upload                                # firmware, over USB
pio run -t upload --upload-port powermon.local   # later updates, over WiFi
```

After that the same settings are on a web page at `http://powermon.local/`. Set the energy offset to what the physical meter reads and the two agree from then on (changing it restarts the pulse count). Run `uploadfs` again only if you mean it: it also wipes the stored count.

Home Assistant finds four sensors by MQTT discovery: power, energy, sensor signal and WiFi signal. The raw message is `power/powermon/state`, every 10 s:

```json
{"watts":..,"total_kwh":..,"swing":..,"baseline":..,"rssi":..,"uptime_s":..}
```

A `swing` under 12 ADC counts means the detector is guessing: move the sensor.

## Choices that look odd

- **The ADC is read every 5 ms, not every 1 ms.** `analogRead()` shares its converter with the radio calibration. At 1 kHz the WiFi association dropped about 20 s after it formed.
- **WiFi modem sleep is off.** A sleeping station can keep running and stop answering, and this one is mains powered.
- **Watts are averaged over 10 s.** A 60 W lamp makes one pulse every six seconds. With no pulse in a window the reading is capped by what that silence allows.
- **The display shows `-1` after boot** until a trusted pulse arrives: 30 s of warm-up, and nothing is published before then. An unsettled detector once reported about 10 kW.
- **The display is dark from 00:30 to 07:30** (Central European time) because it can be seen from bed.
- **The count is saved every 0.01 kWh or 10 minutes**, to spare the flash. A power cut loses at most that.
- **The disconnect reason is logged.** 802.11 code 8 means the access point let us go, 200 a beacon timeout, 15 a failed handshake; `WiFi.status()` cannot tell them apart.
- **MQTT keepalive is 60 s,** because with the library's 15 s any stall in `loop()` cost a reconnect.
- **No fallback access point.** One radio serving both would hurt the link exactly when it is struggling. Fix bad WiFi settings over USB.

## Limits

The web page and OTA have **no password**. Anyone on the network can reconfigure or reflash the board, so keep it on a LAN you trust.

MIT License. See [LICENSE](LICENSE).
