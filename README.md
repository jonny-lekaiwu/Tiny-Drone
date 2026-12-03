# Tiny-Drone 探秘者开源无人机

简体中文 · [English](README_EN.md)

![手持 Tiny-Drone 开源微型四轴](assets/TinyDrone/hero.webp)

Tiny-Drone 是基于 **ESP32-S3** 的开源微型四轴。连接无人机热点后，可以用手机浏览器、Android App 或配套实体遥控器操控。安装兼容摄像头后可查看 Wi-Fi 图传。项目公开固件、原理图和 PCB 工程，带有气压计、测距等扩展接口。

## 从这里开始

- **还没有做板**：[查看 BOM 清单](docs/BOM.md) · [打开立创原理图与 PCB 工程](https://oshwhub.com/xiaochen_study/project_wsijdhkn) · [看焊接教程](https://www.lekaiwu.cn/tiny-drone/#solder-video)。
- **手上已有焊好的飞控板**：查看[六步组装](#焊接完成后六步组装)。空白板还要[烧录固件](#如何烧录固件)。
- **已经装好了**：先对照桨位图检查，再连接手机。起不来、连不上或没有画面，可直接查[新手答疑](#新手答疑与故障排查)。

## 先看它飞起来

[观看室内飞行](https://www.lekaiwu.cn/tiny-drone/#flight) · [看套件焊接与组装](https://www.lekaiwu.cn/tiny-drone/#solder-video) · [看调试版组装和试飞](https://www.lekaiwu.cn/tiny-drone/#setup)


![Tiny-Drone 实机飞行、手机操控与带屏遥控器演示](assets/TinyDrone/demo.webp)

<p>
  <img src="assets/TinyDrone/tiny-drone-photo-1.webp" alt="手持实物" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-2.webp" alt="机身正面" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-3.webp" alt="机身背面" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-4.webp" alt="电池安装完成" width="23%">
</p>

## 备料、打板和焊接

1. 按 [BOM](docs/BOM.md) 核对元件和机械件。ZY-MPU6050 与 OV2640 优先选测试过的模块。
2. 打开立创硬件工程并导出制板文件。PCB 板厚选 **1.6 mm**，便于电机胶圈固定。
3. 按贴片图焊板。使用 ZY-MPU6050 模块可降低手焊难度。FPC 和 16Pin Type-C 座注意虚焊、漏焊和连锡，首次上电前确认 VBUS 和 GND 没有短路。

[查看物料实拍](assets/TinyDrone/components-and-materials.webp)

![Tiny-Drone 硬件组装图](assets/TinyDrone/hardware-assembly.webp)

![Tiny-Drone SMT 贴片图](assets/TinyDrone/SMT.webp)

## 焊接完成后六步组装

断开电源。先确认电机、A / B 桨、底座、固定板和电池齐全，再按箭头顺序组装。

[![Tiny-Drone 六步折返组装图，上排从左至右为 1、2、3，下排从右至左为 4、5、6](assets/TinyDrone/assembly-flow.webp)](assets/TinyDrone/assembly-flow.webp)

1. **焊接好待组装**。核对飞控板、电机、桨叶、底座、电池与固定件。
2. **安装电机**。确认四个电机固定，导线接点可靠。
3. **安装桨叶**。对照下方桨位图安装 A / B 桨。
4. **安装底座**。确认电机底部和脚座留有间隙。
5. **安装排针和固定板**。确认固定板装牢、导线不碰桨叶。
6. **安装电池并上电**。把机身水平放稳，通电前确认桨叶、接线和电池固定。

**用魔术贴固定电池**：装好底座后，可用魔术贴固定电池。先贴好，再贴合并轻拉确认固定，最后上电。[看组装细节和魔术贴固定实拍](docs/Tiny-Drone%20实名登记与组装指南.md#电池也可以用魔术贴固定)

**桨叶方向与间隙**：以机头朝前为准，左前 **A–M4**、右前 **B–M1**、左后 **B–M3**、右后 **A–M2**。桨叶与电机顶部之间保留约 **2 mm**，并检查电机底部与脚座的间隙。装桨时托住电机底部，断电轻拨每片桨，确认没有擦碰。

![四个桨位与机头方向](assets/TinyDrone/propeller-positions.webp)

[看桨叶间隙实拍](assets/TinyDrone/propeller-clearance-detail.webp) · [看电机与脚座间隙实拍](assets/TinyDrone/motor-clearance.webp) · [看组装和起飞视频](https://www.lekaiwu.cn/tiny-drone/#setup)

## 如何烧录固件

用电脑端 Chrome 或 Edge 打开[乐开物在线烧录工具](https://www.lekaiwu.cn/tools/firmware/)。准备一根 USB 数据线，并关闭串口助手或 ESP-IDF Monitor 等占用串口的软件。

### 1. 点左侧的 Tiny-Drone 卡片

飞控板对应左边红框内的 **Tiny-Drone**。右边的 **Tiny-Drone Controller** 是配套遥控器的烧录入口。

[![图 1：红框标示左侧 Tiny-Drone 烧录入口](assets/TinyDrone/flash-open.webp)](assets/TinyDrone/flash-open.webp)

### 2. 选版本，再打开串口窗口

点上方红框打开固件版本下拉框。室内组装调试默认选 **「无 RID 版」**，版本号以当时页面为准。

> [!CAUTION]
> **注意 · 室外飞行前**：务必切换到 **「标准版（RID）」**，完成 **实名登记**，并按所在地和空域要求完成 **飞行报备或申请**。[打开实名登记与组装指南](https://www.lekaiwu.cn/tiny-drone/#guide)。

1. 先给飞控接好电池。
2. 点下方红框内的 **「选择 COM 口」**，按当前连接状态操作。
   - **新板 USB 已焊好，设备管理器已显示正常 COM 号**：直接选中与设备管理器相同的 COM 号，无需重新拔插。
   - **USB 还未接入**：保持选择窗口打开，再插 USB 数据线，等对应 COM 号出现后选中。

两种情况都按图 3 选中端口并授权。

[![图 2：上方红框是无 RID 版，下方红框是选择 COM 口](assets/TinyDrone/flash-version.webp)](assets/TinyDrone/flash-version.webp)

### 3. 在浏览器窗口选中端口并连接

弹出串口授权窗口后，先点上方红框的串口行。图中显示 `USB JTAG/serial debug unit (COM5)`，请以你电脑设备管理器显示的 COM 号为准。再点右下角红框里的 **「连接」**，授权后网页会自动开始烧录。

[![图 3：上方红框标示示例端口 COM5，下方红框标示连接按钮](assets/TinyDrone/flash-port.webp)](assets/TinyDrone/flash-port.webp)

### 4. 等烧录完成，再重启设备

烧录中保持 USB 连接。页面显示 **「烧录完成，请重启设备」** 后，重启飞控。手机能搜到无人机热点后，进入连接与首飞步骤。

如果串口一闪而过，保持浏览器的串口窗口打开，拔插 USB 后及时选中。仍然找不到时，看 [USB 串口排障](docs/Tiny-Drone_使用与排障.md#usb-插上后找不到-com-口无法烧录)。

## 连接与首飞

1. **连接操控**：连接 `TINY-DRONE_XXXXXXXXXXXX`，默认热点密码 `87654321`。浏览器打开 `http://192.168.26.28`，也可用 [Android App](https://www.pgyer.com/tinydrone) 或 [ESP32-C3 实体遥控器](https://www.lekaiwu.cn/tiny-drone-controller/)。带屏遥控器可查看兼容图传。用手机首次连接时，先确认控制页能显示虚拟摇杆。
2. **首飞检查**：在室内留出足够净空，机身水平放稳。断电时先检查桨位、间隙、电池固定和接线。基础飞行正常后，再尝试定高或其他扩展功能。


<p>
  <img src="assets/TinyDrone/mobile-browser-control.webp" alt="浏览器操控界面" width="32%">
  <img src="assets/TinyDrone/android-app-control.webp" alt="Android App 操控界面" width="32%">
  <img src="assets/TinyDrone/tiny-drone-controller.webp" alt="配套开源遥控器" width="32%">
</p>

## 新手答疑与故障排查

### 选购、备料和打板

<details>
<summary>Q1. 拿到的是散件还是调试版，我该从哪开始？</summary>

**A.** 手里是元器件和空 PCB，从 BOM、打板和焊接看起。飞控板已经焊接调试好的，直接看六步组装与桨位图。已安装电池、可以上电的，先按「连接手机」进入控制界面，再做首飞检查。

</details>

<details>
<summary>Q2. 买调试好的版本，还要自己烧录吗？</summary>

**A.** 已带可用固件的调试版可以跳过烧录。是否已烧录、是否需要配合登记和激活，以当前订单说明为准。

</details>

<details>
<summary>Q3. 电池、充电器怎么选？</summary>

**A.** 电池可参考 GNB6501S70A（1S 3.7 V、650 mAh、70C、Molex 51005 小白插头）。按实物核对插头和正负极。充电器要支持这种 1S 锂聚合物电池。多路充电可选各路独立的款式，核对插头、极性和充电电流。

</details>

<details>
<summary>Q4. PCB 板厚选多少，免费打样券怎么用？</summary>

**A.** 板厚选 **1.6 mm**，便于胶圈固定。若免费券不可选，检查板框和脚座、电池固定板、摄像头固定板处的邮票孔（板件接处的小孔列）。如需改槽，先复制到自己的 EDA 工程，核对板件外形和固定孔，再导出制板文件。核对 OSP 表面处理与券的适用条件，最终以订单页面和审核为准。

</details>

<details>
<summary>Q5. 为什么 5 片 PCB 的报价比预期高？</summary>

**A.** 核对板框、制板工艺、是否分板以及优惠券适用条件。评论中的价格是当时的下单经验，实际费用看当前报价。

</details>

<details>
<summary>Q6. PCB 上疑似有一处要飞线，怎么办？</summary>

**A.** 先对照对应版本的原理图和 PCB 工程，标出具体焊盘与网络。旧评论中的回复只针对当时的提问位置。仍无法确定时，附上板号和清晰截图，避免在不明连接上直接补线。

</details>

### 烧录、USB 和手机连接

<details>
<summary>Q7. 固件怎么烧录，什么时候需要烧录？</summary>

**A.** 空白板或需要刷写整机固件时，用电脑 Chrome 或 Edge 打开[在线烧录工具](https://www.lekaiwu.cn/tools/firmware/)，室内组装调试默认选择 Tiny-Drone 的「无 RID 版」。室外飞行前参照「如何烧录固件」中的红色提醒办理。检查短路后先接电池。设备管理器已显示正常 COM 号时，点「选择 COM 口」后直接选同一个端口。USB 还未接入时，可以先打开选择窗口再插线。选中并连接后自动烧录，完成后按提示重启。已正常使用的调试版可跳过首次烧录。

</details>

<details>
<summary>Q8. 电脑一直响，或者烧录页里找不到 COM 口？</summary>

**A.** 先换确认能传数据的线，确认已接电池。在 Windows「设备管理器」拔插一次后看列表。**正常 COM 口短暂出现**，先打开烧录页，出现时及时选中。**显示未知 USB 设备或枚举失败**，自焊板重点查 Type-C 虚焊、漏焊和连锡。**列表完全没变化**，可把 Type-C 插头翻面。只有一面能识别时，重点查接口两侧的数据引脚。

</details>

<details>
<summary>Q9. USB 接口怎么用万用表查，补焊后怎么验？</summary>

**A.** 拔掉 **USB 和电池**，用通断档确认 VBUS（USB 电源脚）与 GND 无短路。两个 D+ 应互相导通，两个 D− 也应互相导通，D+ 与 D− 之间应无短路。再对照原理图分别测两条数据线到主控引脚的导通。虚焊是焊点接触不可靠，连锡是本应分开的脚被锡连在一起。补焊让引脚与焊盘都吃锡。用加热台时可选约 183°C 熔点的中温锡膏。断电复测无短路再接电池和 USB，看系统能否识别。

</details>

<details>
<summary>Q10. 手机怎么连，iPhone 能用吗？</summary>

**A.** 先连接 `TINY-DRONE_XXXXXXXXXXXX`，默认热点密码为 `87654321`。Android 可用 [Tiny-Drone App](https://www.pgyer.com/tinydrone)，Android 和 iPhone 也都可以用浏览器打开 `http://192.168.26.28`。手机若提示该 Wi-Fi 无互联网，选择保持连接，再进入控制页面。

</details>

<details>
<summary>Q11. 连上 Wi-Fi 还是没有操控界面？</summary>

**A.** 确认手机仍连无人机的热点，并在浏览器地址栏输入完整 `http://192.168.26.28`。若热点本身搜不到，先确认电池有电、设备已经启动，再按撞击后 USB 和 Wi-Fi 都失效的问答核对相应症状。

</details>

### 组装、上电与试飞

<details>
<summary>Q12. 四个 A / B 桨怎么放，按多深？</summary>

**A.** 先断开电池。以机头朝前为准，左前 **A–M4**、右前 **B–M1**、左后 **B–M3**、右后 **A–M2**。桨叶到电机顶部留约 **2 mm**，四个尽量一致。装桨时托住电机底部轻压，轻拨每片桨确认无擦碰。同时检查电机底部与脚座的间隙。

</details>

<details>
<summary>Q13. 打开电源，拉油门没有反应？</summary>

**A.** 让飞机静置在水平面，观察状态灯。如果状态灯慢闪，优先检查 MPU6050 是否通过自检以及模块连接。

</details>

<details>
<summary>Q14. 撞到物体后，再拉油门怎么没反应？</summary>

**A.** 设备可能检测到跌落并进入急停。先断电，检查桨叶、电机和电池固定情况。确认无明显问题，放平后重新上电。

</details>

<details>
<summary>Q15. 只有一个桨叶不转？</summary>

**A.** 先断电检查卡桨、电机线和焊点。撞击后可换已知正常的电机交叉检查。换电机仍有问题，再查主控到相应电机驱动通道的焊点与连通性。

</details>

<details>
<summary>Q16. 桨叶都转还是飞不起来？</summary>

**A.** 先对照桨位图检查 A / B 桨的安装方向和位置，再看电池是否太重或电量太低。发现桨装错时先断电再调换。

</details>

<details>
<summary>Q17. 刚一离地就侧翻？</summary>

**A.** 先降油门、断电，逐个核对四个 A / B 桨的位置和转动是否擦碰。检查四个桨叶到电机顶部的间隙，约 2 mm 可作参考。

</details>

<details>
<summary>Q18. 机头方向稳定，但飞机往前后或左右偏？</summary>

**A.** 先检查装配，再用 App 的 Trim 小幅微调。比如向左偏可小幅调大 Roll Trim（左右微调），每调一次再观察。

</details>

<details>
<summary>Q19. 飞机机头一直自己转向？</summary>

**A.** 断电检查四个电机高度和角度。从上方看机头持续逆时针时，可以试着略抬左前电机。每次只改一处，再对照变化。

</details>

### 摄像头、碰撞与功能扩展

<details>
<summary>Q20. 摄像头不识别，或者已经初始化但没有画面？</summary>

**A.** 先看摄像头初始化日志。**初始化失败**，检查 FPC 插座、排线和 **1.3 V 与 2.8 V** 两路供电。可以断电换一颗已知正常的 **OV2640** 交叉测试，排障文档也列有 **OV3660**。**已初始化但仍无图**，断电检查信号线焊点，以及信号线对地、电源或相邻脚是否短路。

</details>

<details>
<summary>Q21. 画面有横纹，或者 XC6206P132MR 只有约 1.3 V？</summary>

**A.** 低电量或电机干扰可能让横纹更明显，先确认电池状态。XC6206P132MR 约 1.3 V 是预期输出。无图传时仍应核对摄像头另一支供电及 FPC。

</details>

<details>
<summary>Q22. 摄像头有固定购买链接吗？</summary>

**A.** 现有文档没有固定购买入口。优先选经过测试、且排线和接口与该板相匹配的 OV2640，收到后先通电验证图传。

</details>

<details>
<summary>Q23. 猛烈撞击后灯不亮、USB 和热点同时消失？</summary>

**A.** 如果具备板级测量条件，先检查主控 EN（使能引脚）对 GND 上电后是否长期为低电平。拔掉电源与 USB，再查 EN 对 GND 是否短路。确认 EN 持续低且未查到短路时，可按原排障记录考虑换一颗同规格的 EN 附近电容，再复测 EN、状态灯、USB 与热点。

</details>

<details>
<summary>Q24. 气压计、测距和悬停扩展一定要装吗？能一直定点吗？</summary>

**A.** 可以先完成基础飞行。扩展板可用于定高、测距或定点悬停。现有定点悬停软件仍在优化，效果随传感器、环境和调试情况变化。

</details>

<details>
<summary>Q25. 能改 1503 无刷电机，加 GPS 吗？</summary>

**A.** 现有项目文档没有确认适配方案。请以公开原理图、驱动和固件已支持的功能为复刻基线。

</details>

<details>
<summary>Q26. 最远能飞多远？固件和 App 在哪里？</summary>

**A.** 当前没有最大 Wi-Fi 控制距离的实测数据。项目公开 [固件](https://github.com/jonny-lekaiwu/Tiny-Drone)、[Android 源码](https://github.com/jonny-lekaiwu/ESP-Drone-Android)和 [iOS 源码](https://github.com/jonny-lekaiwu/ESP-Drone-iOS)。

</details>

### 遇到这里没列出的问题？

先记下卡在哪一步，再准备 PCB 版本、固件版本、状态灯现象、设备管理器截图或串口日志，以及已经试过的操作。可以带着这些信息到 [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues)或[立创项目评论区](https://oshwhub.com/xiaochen_study/project_wsijdhkn)求助。


## 硬件和开发资料

- **主控与电源**：[ESP32-S3 与 ADC](assets/TinyDrone/esp32s3-and-adc.webp) · [电源电路](assets/TinyDrone/power-supply.webp) · [电源与状态指示灯](assets/TinyDrone/status-and-power-led.webp)。
- **姿态、动力与图传**：[ZY-MPU6050](assets/TinyDrone/zy-mpu6050-sensor.webp) · [电机驱动](assets/TinyDrone/motor-driver.webp) · [摄像头电路](assets/TinyDrone/camera-circuit.webp) · [扩展模块](assets/TinyDrone/expansion-modules.webp)。
- **开源工程**：[Tiny-Drone 固件](https://github.com/jonny-lekaiwu/Tiny-Drone) · [原理图与 PCB](https://oshwhub.com/xiaochen_study/project_wsijdhkn) · [实体遥控器固件](https://github.com/jonny-lekaiwu/Tiny-Drone-Controller) · [实体遥控器硬件](https://oshwhub.com/xiaochen_study/project_nchmaogv)。
- **自行编译**：固件基于 [Espressif ESP-Drone](https://github.com/espressif/esp-drone)，按 [GPL-3.0](LICENSE) 发布。当前源码版本为 **01.00.04**，包含 LegacyVideo 图传实现和 Combined 的固件配置。Windows 使用 [ESP-IDF v5.5.3](https://dl.espressif.cn/dl/esp-idf/?idf=5.5.3)。

  ```powershell
  .\build.bat tiny-drone               # 无 RID 版
  .\build.bat tiny-drone --variant rid # 标准版（RID）
  .\build.bat tiny-drone --variant both # 构建两个版本
  ```

  自行刷写前，请在 ESP-IDF 环境中指定所选版本的构建目录和配置。例如无 RID 版使用 `idf.py -B tiny-drone-main-build/build -DSDKCONFIG=tiny-drone-main-build/sdkconfig -p COMX flash monitor`。RID 版的目录和配置使用 `tiny-drone-rid-build`。COMX 换成实际端口。

  如果电脑同时装有多套 Xtensa 编译器，构建脚本会选 `IDF_TOOLS_PATH` 下排序靠后的版本。ESP-IDF 5.5.3 需匹配 Xtensa GCC 14.2 工具链。遇到版本不匹配时，使用只含相应工具的 ESP-IDF 5.5.3 工具目录。

## 更新记录

| 日期 | 更新 |
| --- | --- |
| 2026-10-28 | 优化排版 |
| 2026-10-08 | 加入在线烧录工具 |
| 2026-09-20 | 加入扩展模块 |
| 2026-09-01 | 发布初始版本 |

## 学习交流

[GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues) · QQ 群：`1121665218` · [乐开物完整图文文档](https://www.lekaiwu.cn/tiny-drone/)

<img src="assets/TinyDrone/official-account-qr.webp" alt="乐开物公众号二维码" width="120">
