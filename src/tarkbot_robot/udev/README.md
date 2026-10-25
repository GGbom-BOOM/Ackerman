# 真机串口固定设备名

底盘和 RPLidar C1 都是 USB 转串口。`/dev/ttyUSB0`、`/dev/ttyUSB1`
的编号由内核枚举顺序决定，先插哪个、重新插拔、Pi 上电时序不同都会
让两个设备互换。launch 里默认用固定名字：

| 设备 | 固定名 | 波特率 |
|---|---|---|
| OpenCTR B20 下位机 | `/dev/tarkbot_base` | 230400 |
| RPLidar C1 | `/dev/rplidar` | 460800 |

## 1. 查 USB 标识

先只插底盘，再单独插雷达，分别执行（设备名按当时实际的 `ttyUSB*` 改）：

```bash
udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial|KERNELS'
```

重点看三行：

- `idVendor` / `idProduct`：转接芯片型号。常见 CH340 `1a86:7523`、
  CP210x `10c4:ea60`、FTDI `0403:6001`。雷达和底盘如果是同一种芯片，
  这两个值会完全一样，不能只靠它们区分。
- `ATTRS{serial}`：芯片出厂序列号，**最可靠**。有些廉价 CH340 没有
  序列号，或者两个都是空值。
- `KERNELS`：设备所在的 USB 端口路径（如 `1-1.2`）。换 USB 口就会变，
  但同一个口固定不动。

底盘和雷达的 `idVendor`/`idProduct` 不同时，各写一条就够；相同时优先
用 `ATTRS{serial}`；都没有序列号时，用 `KERNELS` 绑定物理 USB 口，
并把两个设备插到固定位置。

## 2. 写规则

把 `99-tarkbot.rules.example` 拷到 `/etc/udev/rules.d/99-tarkbot.rules`，
按上一步查到的值替换占位符：

```bash
sudo cp 99-tarkbot.rules.example /etc/udev/rules.d/99-tarkbot.rules
sudo nano /etc/udev/rules.d/99-tarkbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

重新插拔两个 USB 设备，然后确认：

```bash
ls -l /dev/tarkbot_base /dev/rplidar
udevadm info -q property -n /dev/tarkbot_base | grep -E 'ID_MODEL|ID_SERIAL'
```

`ls -l` 里应看到两个软链接分别指向不同的 `ttyUSB*`。如果两个固定名
指向同一个设备，说明规则条件写重了（通常是只写了 VID/PID）。

## 3. 权限

规则里已经设了 `MODE="0660", GROUP="dialout"`。当前用户还要在
`dialout` 组里：

```bash
sudo usermod -aG dialout $USER
```

执行后必须**重新登录**（或重启）才生效。验证：

```bash
groups | grep dialout
```

## 4. 不用 udev 时

可以退回按实际编号传参，但每次上电都要先确认哪个是哪个：

```bash
ls -l /dev/ttyUSB*
roslaunch tarkbot_robot real_bringup.launch \
  robot_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1
```

`real_bringup.launch` 的两个端口参数就是为此准备的。长期使用仍建议
配 udev，避免某次开机后底盘和雷达互换、驱动打开错误设备。
