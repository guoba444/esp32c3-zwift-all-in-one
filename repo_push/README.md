# ESP32-C3 Zwift 全能设备

基于 ESP32-C3 的一块板子，同时模拟 Zwift 所需的四种 BLE 外设：功率、踏频、心率、Sterzo 转向，并带 WiFi AP + Web 配置后台。

## 功能一览

| 服务 | UUID | 说明 |
|---|---|---|
| 功率 CPS | `0x1818` | 手动基础功率、定时自动变功率（正弦/阶梯/随机）、6 种爬坡场景预设 |
| 踏频 CSC | `0x1816` | 可调踏频 + 抖动 |
| 心率 HR | `0x180D` | 储备心率模型 + 一阶指数平滑（目标低通 + tanh 软限速 + HRV），曲线自然无折角 |
| Sterzo 转向 | 自定义 | 完整握手 `0x10/0x11/0x12/0x13` + 主动挑战重试，实时角度通知 |
| WiFi AP + Web | — | 连接 `PowerMeter` 热点访问 `192.168.4.1` 在线调参、查看实时状态 |

## 烧录设置（重要）

在 Arduino IDE 中务必按以下设置，否则 4MB 芯片会报 `partition ... exceeds flash chip size 0x400000` 并无限重启：

- **分区方案**：`Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)`
- **Erase All Flash Before Sketch Upload**：`Enabled`（务必先擦除旧的 8MB 分区表）
- 板型：ESP32C3 系列开发板

## 硬件引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| BOOT 按键 | GPIO9 | 双击切模式 / 短按长按操作 |
| LED1 (D4) | GPIO12 | BLE 连接状态：未连接常亮、已连接慢闪、切换模式快闪 |
| LED2 (D5) | GPIO13 | BOOT 键模式指示：灭 = 功率模式，常亮 = 转向模式 |

两灯均为高电平有效。

## BOOT 键操作

- **双击**：在「功率模式 / 转向模式」之间切换（LED 提示，网页同步显示，自动保存）
- **功率模式**：短按 +20W，长按每秒 -10W（可无限长按，不会误切模式；手动干预会退出定时自动功率）
- **转向模式**：短按右转一档、长按左转连续（网页「BOOT 键转向反转」开关可互换方向）
- 双击判定窗口 220ms；转向回正走网页「回正」按钮或「松开自动回正」

## 文件说明

```
zwift_allinone_c3_v13/zwift_allinone_c3_v13.ino   Arduino 固件源码（v13，最终版）
docs/ESP32-C3_Zwift全能设备_使用说明_v13.md        完整使用与代码说明文档
```

直接用 Arduino IDE 打开 `zwift_allinone_c3_v13/zwift_allinone_c3_v13.ino` 即可编译上传（文件夹名与 .ino 同名）。

完整参数表、心率平滑原理、自动回正触发条件、串口调试日志与版本演进，详见 `docs/ESP32-C3_Zwift全能设备_使用说明_v13.md`。
