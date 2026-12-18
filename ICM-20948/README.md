# ESP32-S3 + ICM-20948 + HC-05

本工程用 ESP32-S3 通过 I2C 读取 ICM-20948 的 DMP 姿态四元数，再通过 HC-05 蓝牙串口发送到手机/VOFA+。

## 硬件连接

### ICM-20948

| ICM-20948 引脚 | 接到 | 说明 |
|---|---|---|
| VCC | 3.3V | 不要接 5V |
| GND | GND | 共地 |
| SCL | GPIO39 | I2C 时钟，400kHz |
| SDA | GPIO40 | I2C 数据 |
| NCS | 3.3V | 固定高电平，使用 I2C 模式 |
| ADO | GND | 地址选择，7 位地址为 0x68 |
| FSY | GND | 不使用帧同步 |
| ACL / ADA | 悬空 | 辅助 I2C，不用 |

如果模块没有上拉电阻，SCL/SDA 各接一个 4.7k 上拉到 3.3V。

### HC-05

| ESP32-S3 | HC-05 | 说明 |
|---|---|---|
| GPIO17 (TX) | RX | ESP32 发送到 HC-05 |
| GPIO18 (RX) | TX | HC-05 发送到 ESP32 |
| GND | GND | 共地 |
| 3.3V/5V | VCC | 按模块标注供电 |

- 串口参数：115200，8N1，无流控。
- HC-05 进入 AT 模式的串口固定为 38400；配置数据波特率才用 `AT+UART_DEF=115200,0,0`。
- 手机和 HC-05 配对后，用“串口蓝牙终端”类 App 连接；手机 App 里通常不需要设置波特率，波特率只影响 HC-05 与 ESP32 之间。

## 数据格式

主循环每 20ms 读取一次 DMP，有 Quat9 数据时通过 HC-05 发送一行：

```text
q0:0.9999,q1:0.0000,q2:0.0000,q3:0.0000,yaw:0.00\r\n
```

- `q0..q3`：四元数，DMP 只给出 `Q1/Q2/Q3`，`q0` 由 `sqrt(1-q1²-q2²-q3²)` 算出。
- `yaw`：偏航角，单位为度。
- 行尾带 `\r\n`，VOFA+ 的 FireWater 需要换行才能识别新数据。
- 当前格式带字段名，适合串口终端阅读；如果 VOFA+ 只接受纯数字 CSV，把 `snprintf` 格式改成 `%.4f,%.4f,%.4f,%.4f,%.2f\r\n` 即可。

## 代码结构

- [main/main.c](main/main.c)：主程序，初始化 I2C、ICM-20948、DMP，读取四元数并通过 HC-05 发送。
- [components/ICM20948/icm_bus.c](components/ICM20948/icm_bus.c)：I2C 总线初始化，引脚 39/40、端口 0、400kHz。
- [components/ICM20948/icm20948.c](components/ICM20948/icm20948.c)：ICM-20948 驱动库。
- [components/HC05/HC05.c](components/HC05/HC05.c)：HC-05 的 UART1 驱动，115200、TX=GPIO17、RX=GPIO18。
- [components/WiFi_OTA](components/WiFi_OTA)：WiFi/OTA，具体说明见 [README_OTA.md](README_OTA.md)。

当前 `main.c` 只保留主流程：

1. 启动 WiFi/OTA 和 HC-05。
2. 初始化 I2C，绑定 ICM-20948 驱动对象。
3. 软件复位、设置连续采样、量程 ±2g/±250°/s、唤醒传感器。
4. 初始化 DMP，启用 Quat9 输出。
5. 循环读取 DMP 数据，计算 `q0` 和 `yaw`，通过 HC-05 发送。

为了缩短代码，当前版本去掉了 I2C 初始化、WHO_AM_I、DMP 初始化等错误检查，也没有保留 HC-05 的接收回显任务。如果后续需要手机发给 ESP32，使用 `HC05.c` 里的 `hc05_read()`/`hc05_handle_byte()` 再建一个接收任务；调试阶段建议临时加回错误日志。

## 重点看的函数和变量

| 名称 | 作用 | 位置 |
|---|---|---|
| `icm_bus_init()` | 初始化 I2C 总线 | [components/ICM20948/icm_bus.c](components/ICM20948/icm_bus.c) |
| `icm20948_init_i2c(&icm, &cfg)` | 把 I2C 接口绑定到 ICM 驱动对象 | [components/ICM20948/icm20948_i2c.c](components/ICM20948/icm20948_i2c.c) |
| `icm` | ICM-20948 驱动对象 | [main/main.c:40](main/main.c#L40) |
| `icm20948_sw_reset(&icm)` | 软件复位 | [main/main.c:43](main/main.c#L43) |
| `icm20948_set_sample_mode()` | 设置加速度计/陀螺仪连续采样 | [main/main.c:48](main/main.c#L48) |
| `icm20948_set_full_scale()` | 设置量程 ±2g、±250°/s | [main/main.c:51](main/main.c#L51) |
| `dmp_init()` | 初始化 DMP 并启用 Quat9 | [main/main.c:19](main/main.c#L19) |
| `inv_icm20948_read_dmp_data()` | 从 DMP FIFO 读一帧数据 | [main/main.c:60](main/main.c#L60) |
| `data.Quat9.Data.Q1/Q2/Q3` | DMP 输出的四元数分量 | [main/main.c:66](main/main.c#L66) |
| `hc05_init()`、`hc05_write()` | 初始化 HC-05 并发送数据 | [components/HC05/HC05.c](components/HC05/HC05.c) |
| `DMP_PERIOD_MS` | 主循环间隔，默认 20ms | [main/main.c:15](main/main.c#L15) |
| `QUAT_SCALE` | 四元数定点比例 2^30 | [main/main.c:16](main/main.c#L16) |

### 关于原始六轴数据

当前主程序读取的是 **DMP 的四元数**，不是原始加速度/陀螺仪。以后如果需要 `ax、ay、az、gx、gy、gz`：

- 直接读原始六轴：调用 `icm20948_get_agmt(&icm, &agmt)`，字段是：
  - `agmt.acc.axes.x / y / z`：加速度原始计数
  - `agmt.gyr.axes.x / y / z`：陀螺仪原始计数
- 当前量程下换算：
  - 加速度：`原始值 / 16384.0` 得到 g
  - 陀螺仪：`原始值 / 131.0` 得到 °/s
- 函数声明在 [components/ICM20948/icm20948.h:221](components/ICM20948/icm20948.h#L221)，实现在 [components/ICM20948/icm20948.c:1055](components/ICM20948/icm20948.c#L1055)。

DMP 路径也有原始数据字段 `data.Raw_Accel.Data.X/Y/Z` 和 `data.Raw_Gyro.Data.X/Y/Z`，但需要额外启用 `INV_ICM20948_SENSOR_RAW_ACCELEROMETER` 和 `INV_ICM20948_SENSOR_RAW_GYROSCOPE`，并检查 `DMP_header_bitmap_Accel`/`DMP_header_bitmap_Gyro`。当前 `main.c` 没有启用它们。

## 不需要逐行读的文件

`components/ICM20948` 是驱动库，大部分代码当作黑盒调用即可：

- `icm20948_img.dmp3a.h`：DMP 固件数组。
- `icm20948_dmp.c`：DMP 内部配置。
- `icm20948_spi.c`：SPI 驱动，本工程用 I2C，可忽略。
- `ak09916_*`：磁力计寄存器/枚举。
- `icm20948_registers.h`：底层寄存器定义，查寄存器时再看。
- `icm20948.c`：只需要关注 `icm20948_get_agmt()`、`icm20948_data_ready()`、复位、量程和 DMP 相关函数，其余内部函数不用逐行看。

## 编译和烧录

在 VS Code 中打开 `D:\ESP32-S3\ICM-20948` 文件夹：

1. 底部状态栏选择目标 `esp32s3` 和实际串口（本机配置为 `COM7`）。
2. 执行 `ESP-IDF: Build, Flash and Monitor`。
3. 或在 ESP-IDF Terminal 中执行：

```powershell
idf.py -p COM7 flash monitor
```

如果 `idf.py` 提示找不到 Python/CMake，先运行 ESP-IDF 的 `export.ps1` 初始化环境。新增或删除组件源文件后，如果出现链接错误，先执行 `idf.py fullclean` 再重新编译。

烧录后，HC-05 应工作在数据模式，波特率 115200、8N1。用 VOFA+ 时选择 HC-05 对应的蓝牙串口，不要选 ESP32 的 COM7；手机和电脑不要同时占用同一个 HC-05 连接。
