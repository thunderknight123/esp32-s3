# WiFiOTA_load ：OTA意为 Over The Air，直译为“通过空气”，即通过无线网络升级

ESP32-S3 的 WiFi OTA（push）示例：在 VS Code 里编译，然后把
`build/WiFiOTA_load.bin` 通过局域网直接上传给设备。设备带
`factory + ota_0 + ota_1` 分区，升级失败时可自动回滚。

## 工程结构

- `main/main.c`：只调用 `wifi_ota_start()`，以后自己的 FreeRTOS 任务也放在这里。
- `components/CMakeLists.txt`：整个 `components` 目录作为一个名为 `components` 的
  ESP-IDF 组件，一起编译 LED 和 WiFi_OTA 的源码。
- `components/WiFi_OTA/`：WiFi STA、HTTP OTA、令牌校验、UDP 发现、回滚标记都在这里
  - [wifi_ota.c](components/WiFi_OTA/wifi_ota.c)
  - [wifi_ota.h](components/WiFi_OTA/wifi_ota.h)
- `components/LED/`：LED 源码目录。
- `components/Kconfig.projbuild`：menuconfig 里的 WiFi OTA 配置菜单。

> 注意：ESP-IDF 默认是“一个组件目录对应一个 CMakeLists.txt”。如果把
> CMakeLists.txt 放在 `components` 根目录，整个 `components` 就会被当成**一个**
> 组件，子目录不会再被识别为独立组件；头文件路径、依赖和 Kconfig 都要由这个
> 组件统一管理。这样文件少、编译是通过的，但 LED 和 WiFi_OTA 不再是独立组件。
> 以后如果想把它们拆成独立组件，只需在各自目录放回 CMakeLists.txt，并删除
> components 根目录的 CMakeLists.txt，再把 Kconfig.projbuild 放回 WiFi_OTA 目录。
>
> main/CMakeLists.txt 故意没有写 REQUIRES，这样 main 会自动依赖所有组件；
> 如果以后给 main 加了 REQUIRES，记得把 `components` 也写进去，否则会找不到
> `wifi_ota.h` / `led.h`。

## 分区与硬件

- 芯片：ESP32-S3，16MB Flash（已用 esptool 实测）
- 分区表：[partitions.csv](partitions.csv)
  - `factory` 2MB（首次 USB 写入的基础固件）/ `ota_0` 4MB / `ota_1` 4MB
  - `storage` 约 5.9MB
- 已开启 `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`

### 分区表是什么（为什么必须选 Custom）

分区表就是 Flash 的“地图”：告诉 bootloader 哪块区域放 app、哪块放 OTA 数据。
本工程需要 `factory` + `ota_0` + `ota_1` + `otadata` + `storage`；其中
`ota_0` / `ota_1` 是两个轮换的升级槽，`otadata` 记录当前从哪个槽启动。

**只把 `partitions.csv` 放在工程根目录不会自动生效。** 必须在 menuconfig 中：

1. 选择 `Partition Table → Custom partition table CSV`，文件名填 `partitions.csv`；
2. 确认 `Serial flasher config → Flash size` 为 **16MB**（当前分区表按 16MB 设计，
   换 Flash 容量要同步改分区表）；
3. 确认 `sdkconfig` 里有类似配置：

```text
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
CONFIG_PARTITION_TABLE_FILENAME="partitions.csv"
```

如果没选 Custom，ESP-IDF 会使用默认的 `Single factory app, no OTA` 分区表，
里面只有 `factory`，没有 `ota_0` / `ota_1`。这时 WiFi OTA 虽然能上传成功，
设备却会因为找不到 OTA 分区而返回 `HTTP 500 no OTA partition`。
改完分区表后还要用 USB 完整烧录一次，因为 OTA 只能写 app 分区，
不能修改分区表本身。

### 回滚保护是什么

`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` 对应 menuconfig 的
**Bootloader config → Enable app rollback support**。

- 开启后，新固件写入并重启会先进入“待确认”状态；本工程在 WiFi 连上后调用
  `esp_ota_mark_app_valid_cancel_rollback()` 确认新固件有效。
- 如果新固件启动后崩溃或重启、没来得及确认，bootloader 会自动回到上一个正常槽位。
- 不开这个选项，OTA 仍能工作，但新固件有问题时不会自动回退，可能需要 USB 重刷。

回滚开关不是 `no OTA partition` 的原因；它是防止升级后变砖的额外保护，
移植或重新创建工程时也要检查。

## 一次性配置

1. 手机热点设为 **2.4GHz**（ESP32-S3 不支持 5GHz）；安全性可选
   **WPA2/WPA3-Personal（兼容模式）** 或 **WPA3-Personal**。固件已启用
   WPA3-SAE 和 PMF，AP 支持时会自动使用 WPA3，不必为了 ESP32 降级到 WPA2；
   如果电脑连纯 WPA2 失败，用 WPA3-Personal 或 WPA2/WPA3 混合即可。
2. 在 VS Code 命令面板运行 `ESP-IDF: SDK Configuration Editor (Menuconfig)`。
3. 进入 **WiFi OTA (push) Configuration**，填写：
   - `WiFi SSID (2.4 GHz)`
   - `WiFi password`
   - `OTA upload token`（不要保留默认值；建议只用字母、数字、`-`、`_`）
4. 保存退出。

也可以使用终端里的 `idf.py menuconfig`。

**SSID 是什么**：SSID 就是手机热点的名字。先在手机热点设置里填好“热点名称”
和密码，再把同一个名字原样填到 `WiFi SSID (2.4 GHz)`；密码就是热点密码。
ESP32 在 STA 模式下不会自己创建热点。

SSID、密码和令牌保存在 `sdkconfig`（已被 `.gitignore` 忽略），并编译进
固件二进制，请不要提交到公开仓库。

## 首次烧录（USB）

第一次必须用 USB 把带 OTA 功能的固件烧进去：

```
idf.py -p COM7 flash
```

也可以在 VS Code 里使用 ESP-IDF 扩展的 Flash 命令，串口选 COM7。
上电后串口（115200）会打印 `Device IP` 和
`OTA endpoint ready: http://IP:8080/ota`。首次烧录写入 `factory`。

> 如果之后修改了 WiFi 或 OTA 令牌，正在运行的固件使用的还是旧值。
> 请先用 USB 重新烧录一次，再做 WiFi OTA；否则上传会返回 401，
> 或新固件连不上热点并被回滚。

## 每次 WiFi OTA

1. 电脑连接与 ESP32 相同的 2.4GHz 手机热点。
2. VS Code：`终端 → 运行任务 → WiFi OTA`，或命令面板
   `Tasks: Run Task → WiFi OTA`。
3. 任务会自动：`idf.py build` → UDP 广播发现设备 → 带令牌上传
   `POST /ota` → 设备校验并重启。
4. 如果广播发现不到设备，任务会提示输入串口打印的 IP。
5. 成功后可访问 `http://设备IP:8080/status` 查看当前固件与分区；
   第一次 OTA 后分区应从 `factory` 变为 `ota_0`。

## 手动上传

使用 ESP-IDF 虚拟环境的 Python：

```
python tools\ota_upload.py
python tools\ota_upload.py --ip 192.168.43.120
python tools\ota_upload.py --file build\WiFiOTA_load.bin
```

## 接口

- `POST /ota`：请求头 `X-OTA-Token`，请求体为原始 app `.bin`
- `GET /status`：返回版本、构建时间、运行分区和 IP
- UDP 发现：端口 3232，发送 `ESP32_OTA_DISCOVER`，设备回复
  `ESP32_OTA <http端口> <版本>`
- HTTP 端口默认 8080；以上端口可在 menuconfig 中修改

## 注意

- 传输是局域网 HTTP，令牌不会加密；适合本地学习，公开网络请改用
  HTTPS 或其他加密方案。
- 如果手机热点打开了“客户端隔离/AP 隔离”，电脑和 ESP32 无法互访；
  换一个热点/路由器，或把固件改成 AP 模式。
- 如果电脑连 WPA2 热点失败，可改用 WPA3-Personal 或 WPA2/WPA3 兼容模式；
  这不需要改固件。
- Windows 防火墙首次可能询问是否允许 Python 访问网络，请允许专用网络。
- 状态主要通过串口和 `/status` 查看，没有使用板载 LED。
