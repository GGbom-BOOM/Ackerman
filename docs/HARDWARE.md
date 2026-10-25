# 硬件与设备名

目标平台：树莓派 4B，Ubuntu 20.04，ROS Noetic。

## 型号清单

| 项目 | 型号 / 规格 |
| --- | --- |
| 主控 | Raspberry Pi 4B |
| 底盘 | TarkBot R5 阿克曼底盘 |
| 底盘串口 | CH340 USB 串口，230400 8N1 |
| 激光雷达 | RPLIDAR C1，460800 8N1，10 Hz，Standard 模式 |
| 显示屏 | 淘晶驰 TJC3224T128_011N，320×240，9600 8N1 |

设备别名：

```text
/dev/tarkbot_base  CH340 USB 串口，底盘通信
/dev/rplidar       CP210x USB 串口，RPLIDAR
/dev/tjc_screen    GPIO UART ttyS0，TJC 串口屏，9600 8N1
```

默认导航端口参数：

```text
robot_port:=/dev/tarkbot_base
lidar_port:=/dev/rplidar
```

使用前确认用户属于 `dialout` 组。`scripts/udev/99-tarkbot.rules` 中的雷达
序列号是当前设备的序列号，换设备后需要重新确认。
