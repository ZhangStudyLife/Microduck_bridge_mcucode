# MicroDuck Bridge V1 固件

瑞莎 Zero 3W 只连一条串口。板上的 AT32F402CBU7 负责读取 LSM6DSV16X、解算姿态、调度三路宇树 S288，并通过同一条线升级。上电时 PB12 关闭舵机供电，读取 IMU 或检查版本都不会让舵机动作。

- [硬件源文件 · 嘉立创 EDA 专业版](https://github.com/ZhangStudyLife/Microduck_bridge_V1/tree/jlc-production-20261221) · [打开 Microduck_bridge_V1.eprj3](https://github.com/ZhangStudyLife/Microduck_bridge_V1/blob/jlc-production-20261221/Microduck_bridge_V1.eprj3) · [原理图](https://github.com/ZhangStudyLife/Microduck_bridge_V1/blob/jlc-production-20261221/sch/Schematic1/P1.esch2) · [PCB](https://github.com/ZhangStudyLife/Microduck_bridge_V1/blob/jlc-production-20261221/pcb/PCB1.epcb2)
- [Zero 3W 的 C++ 库和使用示例](https://github.com/ZhangStudyLife/microduck-zero3w/tree/feat/bridge-v1/libs/bridge) · [串口协议 1.3](docs/串口协议.md) · [下载 GCC 固件](https://github.com/ZhangStudyLife/Microduck_bridge_mcucode/releases/latest)

## 接线和首次读取

断电接线。V1 电源输入按板上极性接 3S（9–12.6 V）。J1 使用 3.3 V 串口，8N1，无流控。瑞莎使用 UART5 M1，物理针脚如下。

| J1 | Zero 3W |
|---|---|
| 1 GND | 34 GND |
| 2 | 留空 |
| 3 PA0 TX | 33 RX |
| 4 PA1 RX | 32 TX |

在瑞莎安装上述 C++ 驱动和 BSP 后，由 `microduck-imu` 独占 `/dev/microduck-bridge`。其他程序通过本机 socket 调用。先读取版本，再查看姿态。

```sh
bridgectl version
bridgectl status
bridgectl sample
```

`version` 显示固件、提交、槽位、代次和确认状态。串口默认 3 Mbps，自动探测支持的八档波特率。`bridgectl rate 50` 或 `rate 100` 调整上报频率。板上 24 MHz 外晶振、216 MHz 主频，FreeRTOS 下由 SPI1 DMA 和数据就绪中断驱动约 1 kHz 姿态解算。

只在舵盘悬空、允许上电时运行 `bridgectl scan --power`。命令用零力矩寻址，读完关闭供电。控制时先读取当前位置，再以总线号和 ID 为键下发一整组目标，每次可同时取回关节反馈和 IMU。三路合计最多 15 个节点。停止用 `bridgectl stop`。

## 烧录与升级

| 文件 | 用途 |
|---|---|
| `factory.hex` | 空板首次通过 DAPLink/SWD 安装 Boot 和已确认的 A 槽。会重建槽位记录。保留标定时避免全片擦除。 |
| `MicroDuck-vX.Y.Z-gcc.ota.zip` | 已有 MDB1 Boot 的板用串口升级。内含 A、B 两份应用和清单，保留 Boot 与标定。 |
| `manifest.json`、`SHA256SUMS` | 核对板型、版本、Git 提交、大小和文件哈希。 |

从同一条可信 Release 下载升级包和校验文件。在下载目录执行，按目标版本替换文件名。

```sh
sha256sum --check --ignore-missing SHA256SUMS
bridgectl stop
bridgectl upgrade MicroDuck-v0.5.1-gcc.ota.zip --apply
bridgectl version
```

升级器先检查镜像，随后切到 115200 写非活动槽。试启动后核对版本、提交、槽位、镜像大小与 CRC32、IMU 和故障状态，确认后再次复位。以新版本、代次递增和 `confirmed=true` 为成功依据。中断后先查版本，未确认的候选在下次启动时回退。哈希和 CRC 用于检错，串口没有固件签名认证。

## 构建和发布

Ubuntu 24.04 使用 GNU Arm Embedded。以下命令与 GitHub Actions 走同一套构建及测试。Python 只用于开发机的构建、打包和测试。

```sh
sudo apt-get install gcc gcc-arm-none-eabi libnewlib-arm-none-eabi python3 python3-serial
export PATH=/usr/bin:$PATH
bash tools/ci.sh
```

依赖提交和 SHA256 固定在 [dependencies.json](tools/dependencies.json)。产物在 `dist/gcc/`。Boot 为 12 KiB，两个应用槽各 56 KiB，元数据和标定各占 2 KiB。

[CI/CD](.github/workflows/bridge.yml) 在 PR、main 和版本标签上验证通信、姿态、烧录布局及断点恢复。main 生成可下载的构建产物。推送与 `src/link.h` 版本相符的 `vX.Y.Z` 标签后，CI 校验同一次构建的文件并发布 Release。设备只有收到显式升级命令才会安装。
