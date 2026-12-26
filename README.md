# Microduck_bridge_mcucode

MicroDuck Bridge V1 的固件。主控为 AT32F402CBU7，外晶振 24 MHz，系统时钟 216 MHz。FreeRTOS 使用静态任务和 Cortex-M4F 硬件浮点。LSM6DSV16X 由数据就绪中断触发 SPI1 DMA，约 1 kHz 更新姿态。Linux 经 J1 获取 IMU、三路 S288 控制与诊断、版本和升级服务。

上电保持 PB12 低。普通查询、姿态读取和升级不会打开舵机电源。显式启动驱动会话后先探测各 ID、读取位置，再允许下发位置、目标速度、前馈力矩和增益。可在同一回执中取得所有关节状态及最新 IMU。控制程序由瑞莎主动运行，上电不会自动执行轨迹。

- [Linux 串口、舵机、标定与 OTA](docs/串口协议.md)
- [足式机器人观测与实测](docs/姿态与验证.md)
- [瑞莎双舵机实测、延迟定义和复测](docs/瑞莎联调.md)

## 瑞莎 Zero 3W

实测为 UART5 M1。可使用 `/dev/ttyS5`，或在使用 radxa 账号且确定接线相符时安装 `tools/99-microduck-bridge.rules`。规则只匹配 fe690000.serial 的 ttyS5，保留 dialout 组并允许 radxa 用户直接打开。不会启动服务。

```bash
sudo apt-get install python3-serial
sudo install -m 0644 tools/99-microduck-bridge.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --settle /sys/class/tty/ttyS5
python3 tools/bridge.py --port /dev/microduck-bridge version
python3 tools/bridge.py --port /dev/microduck-bridge sample
```

## 从干净检出构建

在本仓库根目录执行。两个编译器都用 `tools/dependencies.json` 中锁定的 AT32 SDK 及 FreeRTOS，首次联网按 SHA-256 校验，后续使用本地 `build/ci-deps`。修改锁文件后重新运行 `python tools/ci_deps.py`。生成的启动文件、链接脚本和 SDK 不进 Git。Python 建议 3.10 以上。

### Keil µVision 5 / Arm Compiler 6

```powershell
python tools/build.py prepare
python tools/keil_release.py
```

第一条命令适合在首次打开 `Microduck_bridge_mcucode.uvprojx` 前执行。第二条调用 µVision 依次重建应用 A、应用 B、Boot 并验证安装包。若 Keil 安装在其他位置，将环境变量 `UV4` 和 `FROMELF` 分别指向 `UV4.exe` 和 `fromelf.exe`。实测编译器为 AC6 6.23。

| µVision 目标 | 用途 | Flash 范围 |
|---|---|---|
| Boot | 12 KiB 引导程序 | `08000000–08002FFF` |
| Microduck_bridge_mcucode | 56 KiB 应用 A | `08003000–08010FFF` |
| SlotB | 56 KiB 应用 B | `08011000–0801EFFF` |
| 分区元数据 | 每槽独立 1 KiB | `0801F000–0801F7FF` |
| 标定数据 | 两份交替写入，各 1 KiB | `0801F800–0801FFFF` |

应用的堆栈与引导程序都避开 SRAM 最后 16 字节的复位请求区。仅编译一个应用目标可以检查代码。**只下载单个 AXF 或应用 HEX 不会刷新分区元数据**，可能导致启动器拒绝该镜像。首次安装使用配套的 `factory.hex`，之后使用 OTA 包。

### Ubuntu 24.04 / GNU Arm

```bash
sudo apt-get update
sudo apt-get install gcc gcc-arm-none-eabi libnewlib-arm-none-eabi python3 python3-serial git
PATH=/usr/bin:$PATH bash tools/ci.sh
```

本地已有依赖时可用 `bash tools/ci.sh --cached`。测试包含协议、Linux 伪终端、姿态与多姿态标定、NOR 中断写入、安装包和客户端升级。若仅需重编，执行 `python3 tools/build.py` 和 `python3 tools/package_ci.py`。

## 交付与更新

Keil 产物位于 `dist/keil`，GNU 产物位于 `dist/gcc`。两套构建检查同一批 C 源码、宏及分区映射，分别使用 MDK 和 GNU 的启动汇编、链接脚本与运行库。二进制散列、代码大小、栈高水位、浮点舍入及执行时间可以不同。以板上报告、实测和镜像校验为准。

| 文件 | 使用位置 |
|---|---|
| `factory.hex` | DAP 首装或维修。覆盖 Boot、两槽及元数据，确认 A 并清空备用槽。使用按扇区擦除以保留末尾标定页。 |
| `MicroDuck-vX.Y.Z-编译器.ota.zip` | 已有对应 Boot 的设备。原样交给 `bridge.py upgrade`，客户端选择非活动槽。不会覆盖 Boot。 |
| `manifest.json`、`SHA256SUMS`、`NOTICE.txt` | 版本、工具链、编译时提交、地址、大小、哈希与依赖说明。 |
| `bridge.py`、`bench_s288.py`、`串口协议.md` | 在 Linux 运行的工具和串口定义。 |

[GitHub Actions](.github/workflows/bridge.yml) 应部署在固件仓库。PR、推送 main、手动触发与 v 标签会编译和测试。普通构建留存 14 天的 Actions 产物。只有与 `src/link.h` 固件版本相符的 v 标签推送才会创建 Release 草稿。它不会发布到设备。下载 Actions 的外层压缩包后取出里面的 `.ota.zip` 即可。通过 Release 单独下载的 `.ota.zip` 无需解压。

升级前用可信来源取得客户端与固件。CRC、镜像哈希、板型和槽地址用于发现损坏或误选。当前无发布者签名、密钥认证或版本防降级，只适用于可信主机和物理串口。不要把维护口直接开放到公网。

## 来源

姿态估计从 [AT32F405_IMU](https://github.com/ZhangStudyLife/AT32F405_IMU/tree/e6c3a059f5506950658a913a40a348574ea0cd78/software) 的 Tilt 和标定程序移植。`src/calibration.c` 保留原始署名和 GPL-3.0-or-later 说明。CMSIS、FreeRTOS 和 Artery 的声明随安装包提供。见 [GPL v3](docs/licenses/GPL-3.0.txt) 与 [Apache 2.0](docs/licenses/Apache-2.0.txt)。
