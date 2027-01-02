# ESP32-S3 Wi-Fi 隔空人体感知雷达（CSI Radar）

仅需**一块 ESP32-S3 裸板 + USB 数据线**（零传感器、零外设），利用 Wi-Fi 信道状态信息（CSI）实时感知空间中的挥手与人体移动，并通过内嵌网页展示动态雷达波纹、波形曲线和 32 路子载波频谱，同时联动板载全彩 RGB 灯报警。

## 功能特性

- **零外设隔空感知**：基于 ESP32-S3 底层 `esp_wifi_set_csi_*` 接口，采用单源 MAC 锁定、AGC 振幅归一化与自适应 EMA 静止基线算法。
- **开箱即用热点模式**：首次上电自动开启热点 `ESP32-S3-Radar`，手机/电脑直连打开 `http://192.168.4.1` 即可实时体验。
- **可选接入家庭 2.4G Wi-Fi**：网页内一键扫描并保存家庭 Wi-Fi，自动向路由器发送高频 ICMP 探针，实现全房间隔空感知，支持 `http://esp32-radar.local`。
- **板载 RGB 炫彩灯联动**：默认联动雷达报警（安静呼吸绿 → 移动爆闪红），也支持彩虹流光、赛博呼吸、警灯闪烁与取色盘控制，支持网页一键切换 `GPIO 48 / GPIO 38`。

## 硬件要求

- **ESP32-S3 开发板**（实测：ESP32-S3 N16R8，16MB Flash + 8MB PSRAM，带板载 WS2812 RGB 灯）
- 一根支持数据传输的 USB 线（建议使用板载 `UART / COM` 口）

## 编译与烧录（Arduino CLI）

```bash
# 1. 安装 arduino-cli 与 ESP32 核心包
brew install arduino-cli
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32

# 2. 编译并一键烧录（将端口替换为你的实际串口）
arduino-cli compile \
  --fqbn esp32:esp32:esp32s3:FlashMode=qio,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB \
  --upload --port /dev/cu.wchusbserial5D7E2550261 \
  .
```

## 快速上手

1. 烧录完成后，板载 RGB 灯亮起柔和呼吸绿光。
2. 手机连接热点 `ESP32-S3-Radar`（无密码），浏览器打开 `http://192.168.4.1`。
3. 静止 2 秒等待基线稳定，在手机与 ESP32-S3 之间挥手即可看到雷达波形飙升与红灯警报。
4. 如需全房间感应，在网页最下方选择并连接家中 2.4G Wi-Fi 即可。
