# ESP-GLASSES

AI 眼镜开发板，基于 ESP32-S3。

## 硬件配置

| 模块 | 型号/说明 | 引脚 |
| --- | --- | --- |
| 主控 | ESP32-S3 + 8 线 PSRAM | - |
| 扬声器 | 双 MAX98357AEWL（共用 I2S 输出） | BCLK=3, LRCLK=4, DIN=7, EN=43（低有效） |
| 麦克风 | 双 ZTS6872SE（PDM，共用 CLK/DATA） | CLK 复用 BCLK=3, DATA=6 |
| 摄像头 | GC2145（DVP，RGB565 QVGA） | XCLK=42, PCLK=18, VSYNC=16, HREF=21 |
| TF 卡 | SDMMC 1-bit | EN=10, CMD=38, CLK=47, D0=48 |
| 按键 | BOOT / POWER | 0 / 45 |
| 状态灯 | PWM 指示灯 | 5 |

ZTS6872SE 为 PDM 数字麦克风，本板 MIC CLK 与扬声器 BCLK 共用 GPIO3。
固件中扬声器走 I2S1 标准主模式并保持常开（持续输出 1.536 MHz BCLK），
麦克风走 I2S0 PDM 从模式，由 S3 硬件 PDM2PCM 解调为 24 kHz PCM，
再由 AudioService 重采样到 16 kHz。两路 MAX98357A 由同一路 I2S 数据驱动，
单声道数据会复制到左右 slot。

## 功能

- 语音对话（WebSocket）
- 按键拍照（POWER 键开关摄像头），照片以 JPEG 保存到 TF 卡
- MJPEG 录像保存到 TF 卡
- 摄像头状态灯指示

## 编译

```sh
python3 scripts/build.py main/boards/codesfish/esp-glasses --name esp-glasses
```

或选择 `ESP-GLASSES开发板` 后使用 `idf.py build`。
