# UNO / ESP32-C3 + MPU6050 + OLED 流体显示

工程支持 Arduino UNO R3 和 ESP32-C3-DevKitM-1，两者均使用 MPU6050 和四针 SSD1306 128×64 I²C OLED。固件模拟 20% 液量和 1.2g 重力，并将重力投影到屏幕平面。上电检测 OLED 地址 `0x3C` 和 `0x3D`，随后显示初始液体。

ESP32-C3 默认使用黄蓝屏的下方 48 行蓝区，共 36 个粒子。若更换为全蓝屏，将 [platformio.ini](platformio.ini) 中的 `FLUID_OLED_Y_OFFSET` 改为 `0`，`FLUID_OLED_ACTIVE_HEIGHT` 改为 `64`，即可使用整屏。UNO 默认使用整屏，共 48 个粒子。

## ESP32-C3-DevKitM-1 接线

[ESP32-C3 接线图](esp32c3-wiring.svg)包含 USB 供电、两块 I²C 模块和可选上拉电阻。

| ESP32-C3-DevKitM-1 | SSD1306 OLED | MPU6050 |
| --- | --- | --- |
| `3V3`（J1-2 或 J1-3） | `VCC` | `VCC` |
| `GND` | `GND` | `GND`、`AD0` |
| `GPIO4`（J3-11） | `SDA` | `SDA` |
| `GPIO5`（J3-10） | `SCL` | `SCL` |

按模块丝印接线。若模块没有板载上拉，SDA 和 SCL 各接一只 4.7 kΩ 电阻到 `3V3`。开发板的 Micro-USB 口接电脑可烧录和看串口。电池运行时，将该 USB 线换接到 PowerBoost 1000C 的 USB-A 输出。电池、充电器和开关按[电源图](battery-wiring.svg)连接。开发板的 USB 口和电源排针只选一种供电方式。

## Arduino UNO R3 接线

[UNO 接线图](wiring.svg)包含 UNO、MPU6050 和 OLED 的直接接线。

| Arduino UNO R3 | 连接 |
| --- | --- |
| 3.3V | MPU6050 VCC、OLED VCC |
| A4 / SDA | MPU6050 SDA、OLED SDA 并联 |
| A5 / SCL | MPU6050 SCL、OLED SCL 并联 |
| GND | MPU6050 GND、OLED GND 共地；MPU6050 AD0 接 GND |

MPU6050 的 INT、XDA、XCL 不接。OLED 按板上丝印连接 GND、VCC、SCL、SDA。MPU6050 的 AD0 接地后地址为 0x68。

程序会在 `Wire.begin()` 后关闭 UNO 的内部 5V 上拉，I²C 高电平由模块上的电阻拉到 3.3V。直接接线要求 MPU6050 和 OLED 模块带有 SDA、SCL 上拉电阻。照片看不清模块背面的电阻，如果两块板都没有上拉，SDA 和 SCL 各需一只 4.7 kΩ 电阻接到 3.3V。

UNO 的 3.3V 引脚额定电流有限，当前只给低功耗 OLED 和 MPU6050 供电。

## 编译和烧录

在 VS Code 打开 `uno_oled_fluid` 文件夹并安装 PlatformIO IDE。接上开发板后，在 PlatformIO 的 **Project Tasks** 中选择对应环境的 **Upload**，也可在项目终端运行对应命令。

```sh
pio run -e esp32c3 -t upload   # ESP32-C3-DevKitM-1
pio run -e uno -t upload       # Arduino UNO R3
```

串口监视器设为 115200。启动日志会报告 OLED 地址和 MPU6050 的 `WHO_AM_I`。出现 `Liquid ready` 后，串口会报告屏幕平面的重力分量 `gxy`、液体重心和刷新率。通信失败时会输出重连日志。

ESP32-C3 默认使用 100 kHz I²C，只传输像素发生变化的 16 列块。先用 100 kHz 做翻转测试。线路稳定后，可在 [platformio.ini](platformio.ini) 中将 `FLUID_I2C_HZ` 改为 `400000UL`，重新烧录验证。

## 传感器方向

从屏幕正面看，默认 MPU6050 的 `+X` 指向屏幕右侧，`+Y` 指向屏幕上侧。屏幕平放时重力的屏内分量接近零，立起时最大约为 1.2g，倒置时液体向屏幕上侧流动。如果安装方向不同，在 [main.cpp](src/main.cpp) 的 `updateGravity()` 中调整轴映射。
