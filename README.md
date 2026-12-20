# Tiny-Drone

**简体中文** | [English](README_EN.md)

<a name="features"></a>
<a name="-tiny-drone-能做什么"></a>

<p align="center">
  <a href="#start">
    <picture>
      <source media="(max-width: 600px)" srcset="assets/tiny-drone/hero-readme-zh-mobile.webp">
      <img src="assets/tiny-drone/hero-readme-zh.webp" alt="Tiny-Drone：ESP32-S3 · 手机/遥控器双控 · Wi-Fi 图传 · 广播式RID。开始复刻" width="960">
    </picture>
  </a>
</p>

Tiny-Drone（探秘者）是一款基于 **ESP32-S3** 开发的开源微型无人机。项目主要代码源自 Espressif [ESP-Drone](https://github.com/espressif/esp-drone)，并在此基础上加入 Wi-Fi 实时图传、浏览器控制、广播式 RID 及扩展传感器等功能。

软件遵循 [GPL-3.0 License](LICENSE)，[硬件工程已开源](https://oshwhub.com/xiaochen_study/project_wsijdhkn)。

<a name="photos"></a>
<a name="-实物展示"></a>

<a name="展示图"></a>

## 📸 实物展示

<p align="center">
  <a href="assets/tiny-drone/gallery/front-right.webp"><img src="assets/tiny-drone/gallery/front-right-readme-frame.webp" width="19%" alt="整机斜视"></a>
  <a href="assets/tiny-drone/gallery/side-view.webp"><img src="assets/tiny-drone/gallery/side-view-readme-frame.webp" width="19%" alt="侧面细节"></a>
  <a href="assets/tiny-drone/gallery/phone-control.webp"><img src="assets/tiny-drone/gallery/phone-control-readme-frame.webp" width="19%" alt="手机操控"></a>
  <a href="assets/tiny-drone/gallery/handheld.webp"><img src="assets/tiny-drone/gallery/handheld-readme-frame.webp" width="19%" alt="手持对比"></a>
  <a href="assets/tiny-drone/gallery/flight.webp"><img src="assets/tiny-drone/gallery/flight-readme-frame.webp" width="19%" alt="飞行实拍"></a>
</p>

<a name="start"></a>

## 从这里开始

<p align="left">
  <a href="#build"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/zh-build-light.webp"><img src="assets/tiny-drone/start-cards/zh-build-dark.webp" width="268" height="100" alt="从零复刻：物料清单、打板与焊接"></picture></a>
  <a href="#assembly"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/zh-assembly-light.webp"><img src="assets/tiny-drone/start-cards/zh-assembly-dark.webp" width="268" height="100" alt="手上已有飞控板：组装、烧录与连接"></picture></a>
  <a href="#control"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/zh-control-light.webp"><img src="assets/tiny-drone/start-cards/zh-control-dark.webp" width="268" height="100" alt="已经装好了：首飞检查与故障排查"></picture></a>
</p>

[BOM 物料清单](#bom) · [在线烧录](#flash) · [实名登记](#guide) · [常见问题](#troubleshoot)

<a name="videos"></a>
<a name="-看它飞起来"></a>

## 先看它飞起来

先看真机，再按套件的组装进度选择教程。

<a name="position-hold-demo"></a>
<a name="video-position-hold"></a>
<details open>
<summary><strong>Tiny-Drone 定点悬停改进版</strong></summary>

<p align="center">
  <a href="https://www.bilibili.com/video/BV1MkmUzREvT/">
    <img src="assets/tiny-drone/position-hold-demo.gif" alt="Tiny-Drone 定点悬停改进版演示" width="798">
  </a>
</p>

[播放视频](https://www.lekaiwu.cn/tiny-drone/#video-position-hold) · [B 站观看](https://www.bilibili.com/video/BV1MkmUzREvT/)

</details>

### 手机与遥控器操控实拍

<p align="center">
  <img src="assets/tiny-drone/demo.webp" alt="Tiny-Drone 室内飞行、网页操控和遥控操作演示" width="798">
</p>

<a name="flight"></a>
<a name="室内飞行"></a>
<a name="video-indoor-flight"></a>
<a name="视频-室内飞行演示"></a>
<details open>
<summary><strong>室内飞行演示</strong></summary>

看真机短距离试飞和操控效果。

[播放视频](https://www.lekaiwu.cn/tiny-drone/#video-indoor-flight)

</details>

<a name="solder-video"></a>
<a name="套件焊接及组装教程"></a>
<a name="video-kit-soldering"></a>
<a name="视频-套件焊接及组装教程"></a>
<details>
<summary><strong>套件焊接及组装教程</strong></summary>

适合拿到散件、需要自行焊板的读者。

[播放视频](https://www.lekaiwu.cn/tiny-drone/#video-kit-soldering)

</details>

<a name="setup"></a>
<a name="调试好的-组装和起飞操作教程"></a>
<a name="video-setup-and-first-flight"></a>
<a name="视频-调试版组装和起飞"></a>
<details>
<summary><strong>调试版组装和起飞</strong></summary>

适合已有焊接调试好的飞控板、准备组装和首飞的读者。

[播放视频](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight)

</details>

想日后回来复刻，可以在 [GitHub 仓库](https://github.com/jonny-lekaiwu/Tiny-Drone)点 Star，或在[立创开源广场](https://oshwhub.com/xiaochen_study/project_wsijdhkn)收藏项目。

<a name="️-复刻-tiny-drone"></a>

<a name="build"></a>

## 备料、打板与焊接

<p align="left">
  <a href="#bom"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/zh-bom-light.webp"><img src="assets/tiny-drone/build-step-cards/zh-bom-dark.webp" width="164" height="86" alt="准备元器件：BOM / 物料包"></picture></a>
  <a href="#pcb"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/zh-pcb-light.webp"><img src="assets/tiny-drone/build-step-cards/zh-pcb-dark.webp" width="164" height="86" alt="PCB 打板：板厚 1.6 mm"></picture></a>
  <a href="#solder"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/zh-solder-light.webp"><img src="assets/tiny-drone/build-step-cards/zh-solder-dark.webp" width="164" height="86" alt="焊接组装：锡膏 / 加热台"></picture></a>
  <a href="#assembly"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/zh-assembly-light.webp"><img src="assets/tiny-drone/build-step-cards/zh-assembly-dark.webp" width="164" height="86" alt="组装机身：六步实拍"></picture></a>
  <a href="#flash"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/zh-flash-light.webp"><img src="assets/tiny-drone/build-step-cards/zh-flash-dark.webp" width="164" height="86" alt="在线烧录：浏览器串口"></picture></a>
</p>

<a name="01--准备元器件"></a>

<a name="bom"></a>

### 01 · 准备元器件

先按照 **[BOM 物料清单](docs/BOM.md)** 购买元器件，也可以直接购买[物料包](https://item.taobao.com/item.htm?ft=t&id=1080586148318)。ZY-MPU6050 和 OV2640 建议选择经过测试的产品。

[查看仓库 BOM](docs/BOM.md) · [下载 CSV 物料清单](assets/tiny-drone/tiny-drone-bom.csv)

<div align="center"><img src="assets/tiny-drone/components-and-materials.webp" alt="元器件与物料" width="720" /></div>

<a name="02--pcb-打板与硬件组装"></a>

<a name="pcb"></a>

### 02 · PCB 打板与硬件组装

打开[立创原理图与 PCB 工程](https://oshwhub.com/xiaochen_study/project_wsijdhkn)，导出 PCB 文件后下单。**PCB 厚度请选择 1.6 mm**，否则胶圈与 PCB 之间可能产生间隙，影响电机固定。

<table>
<tr>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/hardware-assembly.webp"><img src="assets/tiny-drone/hardware-assembly.webp" alt="硬件组装" width="390"></a><br><b>硬件组装</b></td>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/SMT.webp"><img src="assets/tiny-drone/SMT.webp" alt="SMT 贴片图" width="390"></a><br><b>SMT 贴片图</b></td>
</tr>
</table>

<a name="03--焊接"></a>

<a name="solder"></a>

### 03 · 焊接

- 使用 ZY-MPU6050 模块，降低陀螺仪手工焊接难度。
- FPC 座建议使用刀型 USB 电烙铁；连锡时可配合助焊剂拖锡。
- TYPE-C 16Pin 接口可使用中温锡膏配合小体积刀型电烙铁焊接。
- 刚焊完的板，先在断电状态下用万用表检查 VBUS 与 GND，确认没有短路后再上电。

<a name="焊接完成后--六步组装"></a>

<a name="assembly"></a>

## 焊接完成后 · 六步组装

装配时先断开电源。准备好四个电机、A / B 桨、底座、固定板和电池，按箭头顺序安装。

<table>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-1.webp"><img src="assets/tiny-drone/assembly-1.webp" alt="1. 焊接好待组装" width="220"></a><br><b>1. 焊接好待组装</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-2.webp"><img src="assets/tiny-drone/assembly-2.webp" alt="2. 安装电机" width="220"></a><br><b>2. 安装电机</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-3.webp"><img src="assets/tiny-drone/assembly-3.webp" alt="3. 安装桨叶" width="220"></a><br><b>3. 安装桨叶</b></td>
</tr>
<tr>
<td colspan="4"></td>
<td align="center" valign="middle"><b>↓</b></td>
</tr>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-6.webp"><img src="assets/tiny-drone/assembly-6.webp" alt="6. 安装电池并上电" width="220"></a><br><b>6. 安装电池并上电</b></td>
<td width="5%" align="center" valign="middle"><b>←</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-5.webp"><img src="assets/tiny-drone/assembly-5.webp" alt="5. 安装排针和固定板" width="220"></a><br><b>5. 安装排针和固定板</b></td>
<td width="5%" align="center" valign="middle"><b>←</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-4.webp"><img src="assets/tiny-drone/assembly-4.webp" alt="4. 安装底座" width="220"></a><br><b>4. 安装底座</b></td>
</tr>
</table>

第 3 步按[桨位图](#install)核对 A / B 桨。第 6 步上电前，检查桨叶、导线和电池固定情况。

<a name="电池也可以用魔术贴固定"></a>

### 电池也可以用魔术贴固定

完成第 4 步后，如选用魔术贴，先贴好魔术贴，再贴合并固定电池，固定完成后上电。

<table>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-7.webp"><img src="assets/tiny-drone/assembly-7.webp" alt="贴好魔术贴" width="220"></a><br><b>贴好魔术贴</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-8.webp"><img src="assets/tiny-drone/assembly-8.webp" alt="贴合并固定电池" width="220"></a><br><b>贴合并固定电池</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-9.webp"><img src="assets/tiny-drone/assembly-9.webp" alt="固定完成后上电" width="220"></a><br><b>固定完成后上电</b></td>
</tr>
</table>

通电前先检查桨叶、接线和电池固定情况。[观看调试版组装和起飞教程](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight)。

<a name="assembly-closeups"></a>

<a name="assembly-closeups"></a>
<a name="组装镜头视频"></a>

### 组装视频

按顺序查看手部操作和零件安装细节。点击播放后，可在播放器内开启声音。

<a name="assembly-video-1"></a>
<a name="video-install-motors"></a>
<a name="组装视频-安装电机"></a>
#### 01 · 安装电机

https://github.com/user-attachments/assets/92fed5b8-a20b-402b-a7c9-0670890a4c80

<a name="assembly-video-2"></a>
<a name="video-check-propellers"></a>
<a name="组装视频-安装前观察桨叶"></a>
#### 02 · 安装前观察桨叶

https://github.com/user-attachments/assets/52467c3a-bc7b-4ee6-ac33-fc963b91ccd3

<a name="assembly-video-3"></a>
<a name="video-install-propeller-a"></a>
<a name="组装视频-安装A桨叶"></a>
#### 03 · 安装 A 桨叶

https://github.com/user-attachments/assets/1eb168c7-cdb2-4fbf-8423-f55840df166f

<a name="assembly-video-4"></a>
<a name="video-install-propeller-b"></a>
<a name="组装视频-安装B桨叶"></a>
#### 04 · 安装 B 桨叶

https://github.com/user-attachments/assets/a4c7e31d-77c6-4a4e-b9eb-02fb1e349ace

<a name="assembly-video-5"></a>
<a name="video-adjust-propeller-clearance"></a>
<a name="组装视频-调整桨叶与电机间距"></a>
#### 05 · 调整桨叶与电机间距

https://github.com/user-attachments/assets/43515179-89aa-4711-bee4-0d6e0f620839

<a name="assembly-video-6"></a>
<a name="video-install-landing-feet"></a>
<a name="组装视频-安装脚座"></a>
#### 06 · 安装脚座

https://github.com/user-attachments/assets/5d7c412b-3005-4195-829a-b7bf0ad962ce

<a name="assembly-video-7"></a>
<a name="video-install-camera"></a>
<a name="组装视频-安装摄像头"></a>
#### 07 · 安装摄像头

https://github.com/user-attachments/assets/7501262d-1cfb-4f0f-a73c-475222eac878

<a name="assembly-video-8"></a>
<a name="video-apply-hook-and-loop"></a>
<a name="组装视频-贴魔术贴"></a>
#### 08 · 贴魔术贴

https://github.com/user-attachments/assets/497bd67b-893b-4bb8-a0cb-5a915efecc61

<a name="assembly-video-9"></a>
<a name="video-install-battery"></a>
<a name="组装视频-安装电池"></a>
#### 09 · 安装电池

https://github.com/user-attachments/assets/06140b7f-51a1-4e74-b459-188933abf024

<a name="assembly-video-10"></a>
<a name="video-full-assembly"></a>
<a name="组装视频-完整视频"></a>
#### 10 · 完整视频

https://github.com/user-attachments/assets/026d7a1f-e145-47b4-bd9a-b95bf9644508

<a name="电池和充电器选购"></a>

### 电池和充电器选购

- **推荐电池**为高能 GNB 6501S70A，1S 3.7 V、650 mAh、70C、Molex 51005 小白插头。可多备几块轮换，购买前核对插头和正负极。
- **建议配多路 1S 锂电池充电器**，例如各路独立充电的一拖四款式。购买前确认支持这款 1S 3.7 V 锂聚合物电池，并核对充电插头、极性和充电电流。

<table>
<tr>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/guide/battery.webp"><img src="assets/tiny-drone/guide/battery-aligned.webp" alt="高能 GNB 6501S70A 电池" width="390"></a></td>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/guide/charger.webp"><img src="assets/tiny-drone/guide/charger-aligned.webp" alt="多路锂电池充电器" width="390"></a></td>
</tr>
<tr>
<td width="50%" align="center"><strong>高能 GNB 6501S70A 电池</strong></td>
<td width="50%" align="center"><strong>多路锂电池充电器</strong></td>
</tr>
</table>

<a name="04--在线烧录"></a>

<a name="flash"></a>

## 如何烧录固件

在电脑上使用 Chrome 或 Edge，准备 USB 数据线，并关闭占用串口的工具。[打开乐开物在线烧录工具](https://www.lekaiwu.cn/tools/firmware/)。

<table>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-open.webp"><img src="assets/tiny-drone/flash-open.webp" alt="在线烧录首页，红框标出左侧 Tiny-Drone 卡片" width="420"></a><br><sub>图 1 · 飞控板烧录入口</sub>
</td>
<td width="52%" valign="top">
<p><strong>1. 打开 Tiny-Drone</strong></p>
<p>点左侧红框里的 <strong>Tiny-Drone</strong> 卡片。右侧的 <strong>Tiny-Drone Controller</strong> 是配套遥控器的烧录入口。</p>
</td>
</tr>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-version.webp"><img src="assets/tiny-drone/flash-version.webp" alt="烧录窗口上方红框标出无 RID 版，下方红框标出选择 COM 口" width="420"></a><br><sub>图 2 · 选择固件版本，打开串口窗口</sub>
</td>
<td width="52%" valign="top">
<p><strong>2. 选固件版本</strong></p>
<p>点上方红框打开下拉框。室内组装调试默认选<strong>「无 RID 版」</strong>，版本号以页面显示为准。</p>
<p><strong>注意 · 室外飞行前</strong>：务必切换到<strong>「标准版（RID）」</strong>，完成<strong>实名登记</strong>，并按所在地和空域要求完成<strong>飞行报备或申请</strong>。<a href="#guide">打开实名登记与组装指南</a></p>
<p><strong>3. 打开「选择 COM 口」</strong></p>
<p>飞控先接好电池。如果新板 USB 已焊好，Windows 设备管理器已经显示正常 COM 号，点下方红框的「选择 COM 口」，直接选中同一个端口，无需重新拔插。</p>
<p>如果 USB 还没接入，先打开串口选择窗口，再插 USB 数据线，等对应端口出现后选中。</p>
</td>
</tr>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-port.webp"><img src="assets/tiny-drone/flash-port.webp" alt="浏览器授权窗口，上方红框标出示例端口 COM5，下方红框标出连接按钮" width="420"></a><br><sub>图 3 · 选对应的 COM 号，再点「连接」</sub>
</td>
<td width="52%" valign="top">
<p><strong>4. 选中端口并连接</strong></p>
<p>先点上方红框的串口行。图中是 <code>USB JTAG/serial debug unit (COM5)</code>，以本机设备管理器显示的 COM 号为准。再点下方红框的<strong>「连接」</strong>，授权后网页会自动开始烧录。</p>
<p><strong>5. 等烧录完成，再重启</strong></p>
<p>烧录期间保持 USB 连接。看到<strong>「烧录完成，请重启设备」</strong>后，重启飞控。手机能搜到无人机热点后，继续<a href="#control">连接和操控</a>。</p>
</td>
</tr>
</table>

> **找不到 COM 口？** 如果串口一闪而过，先保持选择窗口打开，再拔插 USB，端口出现时就选中。仍然找不到，可以按 [USB 串口排障](#usb)检查。

<details>
<summary>开发者 · 自行编译和烧录</summary>

项目使用 [ESP-IDF v5.5.3](https://dl.espressif.cn/dl/esp-idf/?idf=5.5.3)。在 Windows 的 ESP-IDF PowerShell 中进入项目根目录，按需要选一条命令：

| 要构建的版本 | 命令 | 根目录输出 |
| --- | --- | --- |
| 无 RID 版（默认） | `.\build.bat tiny-drone` | `flash_all.bin` |
| 标准版（RID） | `.\build.bat tiny-drone --variant rid` | `flash_all_rid.bin` |
| 两个版本 | `.\build.bat tiny-drone --variant both` | 上述两个文件 |

`both` 先编译 RID，再编译无 RID。两个合并文件都包含启动程序、分区表、初始 OTA 数据和应用，可用支持整包烧录的工具从地址 `0x0` 写入。**要烧 RID 版时，选 `flash_all_rid.bin`。** 无 RID 版用于室内组装调试，室外飞行前请看[实名登记与组装指南](#guide)。

也可通过命令行烧录。下例烧录已编译的 **RID 版** 并打开串口日志，`COMX` 换成 Windows 设备管理器显示的实际端口：

```powershell
idf.py -B tiny-drone-rid-build/build -DSDKCONFIG=tiny-drone-rid-build/sdkconfig -p COMX flash monitor
```

烧录无 RID 版时，把命令里的两处 `tiny-drone-rid-build` 换成 `tiny-drone-main-build`。编译两个版本后，根目录的 `build` 会指向最后成功编译的无 RID 版，因此这里显式指定构建目录和配置。

本机用 **Xtensa GCC 14.2** 验证过两种构建。如果同时装有 GCC 15.2，脚本可能选到较新的工具链并报版本不匹配。此时应使用 ESP-IDF 5.5.3 对应的工具目录。

</details>

<a name="-三种控制方式"></a>

<a name="control"></a>

## 用手机或实体遥控器连接

先给 Tiny-Drone 上电，再连接无人机的 Wi-Fi。手机提示热点没有互联网时，选择保持连接。

| 项目 | 内容 |
| --- | --- |
| 无人机热点 | `TINY-DRONE_XXXXXXXXXXXX` |
| 默认热点密码 | `87654321` |
| 手机浏览器地址 | `http://192.168.26.28` |

<table>
<tr>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/mobile-browser-control.webp"><img src="assets/tiny-drone/mobile-browser-control.webp" alt="Tiny-Drone 浏览器操控界面" width="260"></a><br><b>手机浏览器 · Android 和 iPhone 都可以用</b></td>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/android-app-control.webp"><img src="assets/tiny-drone/android-app-control.webp" alt="Tiny-Drone Android App 操控界面" width="260"></a><br><b>Android App · 操控、图传与参数</b></td>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/tiny-drone-controller.webp"><img src="assets/tiny-drone/tiny-drone-controller.webp" alt="Tiny-Drone 双摇杆实体遥控器" width="260"></a><br><b>实体遥控器 · 双摇杆与彩屏</b></td>
</tr>
</table>

手机浏览器打开上述地址，能看到操控界面后再准备首飞。Android 也可使用 [Tiny-Drone App](https://www.pgyer.com/tinydrone)。

<a name="实体遥控器"></a>

### 实体遥控器

[遥控器使用、解锁与固件更新](docs/Tiny-Drone-Controller_README_解锁更新.md)

配套的 ESP32-C3 遥控器有双摇杆和 320 × 240 彩屏，可以连接无人机热点，查看兼容图传与飞行状态。[打开配套遥控器文档](https://www.lekaiwu.cn/tiny-drone-controller/)。

<details>
<summary><strong>扫码下载 Android App</strong></summary>
<br>
<img src="assets/android_app.webp" alt="Android App 下载二维码" width="160" />
</details>

<a name="test-flight"></a>
<a name="05--调整并试飞"></a>

<a name="️-飞行前请注意"></a>

## 首次试飞前逐项检查

在室内留出足够净空。调整电机、桨叶以及接线之前，先断开电池。

> [!请注意]
> 本套件仅供室内电子技术学习、程序开发、组装调试和实验验证。整套产品尚未完成适用的合规性评估及系统性安全、可靠性验证，当前 RID 支持广播式运行识别，尚未实现网络式运行识别。购买及室外飞行前请先查看[实名登记与组装指南](https://www.lekaiwu.cn/tiny-drone/#guide)并核对适用要求。

<a name="安装注意事项"></a>

<a name="install"></a>

### 安装注意事项

断开电池后，按图确认机头方向。左前 **A–M4**、右前 **B–M1**、左后 **B–M3**、右后 **A–M2**。

<a href="assets/tiny-drone/propeller-positions.webp"><img src="assets/tiny-drone/propeller-positions.webp" alt="四个桨位与机头方向" width="440" /></a>

桨叶底面到电机顶部以约 **2 mm** 为参考，四个桨叶间距尽量一致，电机底部与脚座之间也要留出间隙。通电前用手轻拨桨叶，确认转动时没有擦碰。

<table>
<tr>
<td width="50%" align="center" valign="top">
<a href="assets/tiny-drone/propeller-clearance.webp">
<img src="assets/tiny-drone/propeller-clearance-display.webp" alt="红圈标出桨叶与电机顶部间隙" width="369">
</a><br>
<b>桨叶与电机顶部间隙</b>
</td>
<td width="50%" align="center" valign="top">
<a href="assets/tiny-drone/motor-clearance.webp">
<img src="assets/tiny-drone/motor-clearance-display.webp" alt="橙圈标出电机底部与脚座间隙" width="369">
</a><br>
<b>电机底部与脚座间隙</b>
</td>
</tr>
</table>

<a name="注意事项"></a>
<a name="safety"></a>

### 上电前检查

- 电机尽量垂直，四个电机安装高度接近。装桨时托住电机底部轻压，再断电手拨每个桨叶，确认没有擦碰。
- 检查电池已固定，机身平放，导线不会碰桨叶。先确认基础飞行正常，再尝试定高或定点等扩展功能。
- 图传有横纹时，先检查电池状态。电机干扰或低电量可能让画面异常更明显。[查看摄像头和图传排障](#camera)。
- 室外飞行前请查看[实名登记与组装指南](#guide)。

<a name="故障排除"></a>

<a name="troubleshoot"></a>

<a name="-故障排除"></a>

## 新手答疑与故障排查

按看到的现象找问题，展开后按步骤检查。

<table>
<tr>
<td width="25%" align="center"><a href="#usb"><strong>电脑找不到 COM 口</strong></a></td>
<td width="25%" align="center"><a href="#takeoff-faq"><strong>无法起飞或侧翻</strong></a></td>
<td width="25%" align="center"><a href="#camera"><strong>摄像头没画面</strong></a></td>
<td width="25%" align="center"><a href="#pcb-coupon"><strong>打板券不可用</strong></a></td>
</tr>
</table>

<a name="评论区补充问答"></a>
<a name="faq"></a>

### 选购、备料和打板

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 拿到的是散件还是调试版，我该从哪开始？</strong></summary>

**A.** 手里是元器件和空 PCB，从 BOM、打板和焊接看起。飞控板已经焊接调试好的，直接看六步组装与桨位图。已安装电池、可以上电的，先按「连接手机」进入控制界面，再做首飞检查。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 买调试好的版本，还要自己烧录吗？</strong></summary>

**A.** 已带可用固件的调试版可以跳过烧录。是否已烧录、是否需要配合登记和激活，以当前订单说明为准。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 电池、充电器怎么选？</strong></summary>

**A.** 电池可参考 GNB 6501S70A（1S 3.7 V、650 mAh、70C、Molex 51005 小白插头）。按实物核对插头和正负极。充电器要支持这种 1S 锂聚合物电池；多路充电可选各路独立的款式，核对插头、极性和充电电流。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="pcb-coupon"></a>
<a name="打板时用不了免费打样券怎么办"></a>
<details open>
<summary><strong>Q. PCB 板厚选多少，免费打样券怎么用？</strong></summary>

**A.** 板厚选 **1.6 mm**，便于胶圈固定。若免费券不可选，检查板框和脚座、电池固定板、摄像头固定板处的邮票孔（板件接处的小孔列）。如需改槽，先复制到自己的 EDA 工程，核对板件外形和固定孔，再导出制板文件。核对 OSP 表面处理与券的适用条件，最终以订单页面和审核为准。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 为什么 5 片 PCB 的报价比预期高？</strong></summary>

**A.** 核对板框、制板工艺、是否分板以及优惠券适用条件。评论中的价格是当时的下单经验，实际费用看当前报价。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. PCB 上疑似有一处要飞线，怎么办？</strong></summary>

**A.** 先对照对应版本的原理图和 PCB 工程，标出具体焊盘与网络。旧评论中的回复只针对当时的提问位置。仍无法确定时，附上板号和清晰截图，避免在不明连接上直接补线。

</details>
</td>
</tr>
</tbody>
</table>

### 烧录、USB 和手机连接

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 固件怎么烧录，什么时候需要烧录？</strong></summary>

**A.** 空白板或需要刷写整机固件时，用电脑 Chrome 或 Edge 打开[在线烧录工具](https://www.lekaiwu.cn/tools/firmware/)，室内组装调试默认选择 Tiny-Drone 的「无 RID 版」。室外飞行前按如何烧录固件的红色提醒办理。检查短路后先接电池。设备管理器已显示正常 COM 号时，点「选择 COM 口」后直接选同一个端口；USB 还未接入时，可以先打开选择窗口再插线。选中并连接后自动烧录，完成后按提示重启。已正常使用的调试版可跳过首次烧录。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="usb"></a>
<a name="usb-插上后找不到-com-口无法烧录"></a>
<details open>
<summary><strong>Q. 电脑一直响，或者烧录页里找不到 COM 口？</strong></summary>

**A.** 先换确认能传数据的线，确认已接电池。在 Windows「设备管理器」拔插一次后看列表。**正常 COM 口短暂出现**，先打开烧录页，出现时及时选中。**显示未知 USB 设备或枚举失败**，自焊板重点查 Type-C 虚焊、漏焊和连锡。**列表完全没变化**，可把 Type-C 插头翻面；只有一面能识别时，重点查接口两侧的数据引脚。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. USB 接口怎么用万用表查，补焊后怎么验？</strong></summary>

**A.** 拔掉 **USB 和电池**，用通断档确认 VBUS（USB 电源脚）与 GND 无短路。两个 D+ 应互相导通，两个 D− 也应互相导通，D+ 与 D− 之间应无短路。再对照原理图分别测两条数据线到主控引脚的导通。虚焊是焊点接触不可靠，连锡是本应分开的脚被锡连在一起。补焊让引脚与焊盘都吃锡；用加热台时可选约 183°C 熔点的中温锡膏。断电复测无短路再接电池和 USB，看系统能否识别。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 手机怎么连，iPhone 能用吗？</strong></summary>

**A.** 先连接 `TINY-DRONE_XXXXXXXXXXXX`，默认热点密码为 `87654321`。Android 可用 [Tiny-Drone App](https://www.pgyer.com/tinydrone)，Android 和 iPhone 也都可以用浏览器打开 `http://192.168.26.28`。手机若提示该 Wi-Fi 无互联网，选择保持连接，再进入控制页面。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 连上 Wi-Fi 还是没有操控界面？</strong></summary>

**A.** 确认手机仍连无人机的热点，并在浏览器地址栏输入完整 `http://192.168.26.28`。若热点本身搜不到，先确认电池有电、设备已经启动，再按撞击后 USB 和 Wi-Fi 都失效的问答核对相应症状。

</details>
</td>
</tr>
</tbody>
</table>

### 组装、上电与试飞

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 四个 A / B 桨怎么放，按多深？</strong></summary>

**A.** 先断开电池。以机头朝前为准，左前 **A–M4**、右前 **B–M1**、左后 **B–M3**、右后 **A–M2**。桨叶到电机顶部留约 **2 mm**，四个尽量一致。装桨时托住电机底部轻压，轻拨每片桨确认无擦碰；同时检查电机底部与脚座的间隙。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 打开电源，拉油门没有反应？</strong></summary>

**A.** 让飞机静置在水平面，观察状态灯。如果状态灯慢闪，优先检查 MPU6050 是否通过自检以及模块连接。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 撞到物体后，再拉油门怎么没反应？</strong></summary>

**A.** 设备可能检测到跌落并进入急停。先断电，检查桨叶、电机和电池固定情况。确认无明显问题，放平后重新上电。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 只有一个桨叶不转？</strong></summary>

**A.** 先断电检查卡桨、电机线和焊点。撞击后可换已知正常的电机交叉检查。换电机仍有问题，再查主控到相应电机驱动通道的焊点与连通性。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="takeoff-faq"></a>
<details open>
<summary><strong>Q. 桨叶都转还是飞不起来？</strong></summary>

**A.** 先对照桨位图检查 A / B 桨的安装方向和位置，再看电池是否太重或电量太低。发现桨装错时先断电再调换。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 刚一离地就侧翻？</strong></summary>

**A.** 先降油门、断电，逐个核对四个 A / B 桨的位置和转动是否擦碰。检查四个桨叶到电机顶部的间隙，约 2 mm 可作参考。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 机头方向稳定，但飞机往前后或左右偏？</strong></summary>

**A.** 先检查装配，再用 App 的 Trim 小幅微调。比如向左偏可小幅调大 Roll Trim（左右微调），每调一次再观察。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 飞机机头一直自己转向？</strong></summary>

**A.** 断电检查四个电机高度和角度。从上方看机头持续逆时针时，可以试着略抬左前电机。每次只改一处，再对照变化。

</details>
</td>
</tr>
</tbody>
</table>

### 摄像头、碰撞与功能扩展

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<a name="camera"></a>
<a name="无法识别摄像头"></a>
<details open>
<summary><strong>Q. 摄像头不识别，或者已经初始化但没有画面？</strong></summary>

**A.** 先看摄像头初始化日志。**初始化失败**，检查 FPC 插座、排线和 **1.3 V 与 2.8 V** 两路供电；可以断电换一颗已知正常的 **OV2640** 交叉测试，排障文档也列有 **OV3660**。**已初始化但仍无图**，断电检查信号线焊点，以及信号线对地、电源或相邻脚是否短路。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 画面有横纹，或者 XC6206P132MR 只有约 1.3 V？</strong></summary>

**A.** 低电量或电机干扰可能让横纹更明显，先确认电池状态。XC6206P132MR 约 1.3 V 是预期输出。无图传时仍应核对摄像头另一支供电及 FPC。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 摄像头有固定购买链接吗？</strong></summary>

**A.** 现有文档没有固定购买入口。优先选经过测试、且排线和接口与该板相匹配的 OV2640，收到后先通电验证图传。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 猛烈撞击后灯不亮、USB 和热点同时消失？</strong></summary>

**A.** 如果具备板级测量条件，先检查主控 EN（使能引脚）对 GND 上电后是否长期为低电平。拔掉电源与 USB，再查 EN 对 GND 是否短路。确认 EN 持续低且未查到短路时，可按原排障记录考虑换一颗同规格的 EN 附近电容，再复测 EN、状态灯、USB 与热点。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 气压计、测距和悬停扩展一定要装吗？能一直定点吗？</strong></summary>

**A.** 可以先完成基础飞行。扩展板可用于定高、测距或定点悬停；现有定点悬停软件仍在优化，效果随传感器、环境和调试情况变化。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 能改 1503 无刷电机，加 GPS 吗？</strong></summary>

**A.** 现有项目文档没有确认适配方案。请以公开原理图、驱动和固件已支持的功能为复刻基线。

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. 最远能飞多远？固件和 App 在哪里？</strong></summary>

**A.** 当前没有最大 Wi-Fi 控制距离的实测数据。项目公开 [固件](https://github.com/jonny-lekaiwu/Tiny-Drone)、[Android 源码](https://github.com/jonny-lekaiwu/ESP-Drone-Android)和 [iOS 源码](https://github.com/jonny-lekaiwu/ESP-Drone-iOS)。

</details>
</td>
</tr>
</tbody>
</table>

### 遇到这里没列出的问题？

先记下卡在哪一步，再准备 PCB 版本、固件版本、指示灯状态、设备管理器截图或串口日志，以及试过的操作。可以带着这些信息到 [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues) 或 [立创项目评论区](https://oshwhub.com/xiaochen_study/project_wsijdhkn) 求助。

<a name="相关教程与物料清单"></a>

### 相关教程与物料清单

[试飞演示](https://www.lekaiwu.cn/tiny-drone/#video-indoor-flight) · [焊接教程](https://www.lekaiwu.cn/tiny-drone/#video-kit-soldering) · [调试版组装](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight) · [下载 BOM](assets/tiny-drone/tiny-drone-bom.csv)

<a name="-tiny-drone-内部硬件"></a>

## 内部硬件与原理图

ESP32-S3 负责飞控、无线通信和图传。ZY-MPU6050 提供六轴姿态感知，四路驱动带动空心杯电机。气压计、VL53L1X 测距和定点悬停模块可按需要安装。

<details open>
<summary>ESP32-S3 主控与 ADC</summary>
<a href="assets/tiny-drone/esp32s3-and-adc.webp"><img class="circuit-diagram" src="assets/tiny-drone/esp32s3-and-adc.webp" alt="ESP32-S3 主控及 ADC 电量采集" /></a>
</details>

<details>
<summary>电源和状态指示灯</summary>
<a href="assets/tiny-drone/power-supply.webp"><img class="circuit-diagram" src="assets/tiny-drone/power-supply.webp" alt="电源系统原理图" /></a>
<a href="assets/tiny-drone/status-and-power-led.webp"><img class="circuit-diagram" src="assets/tiny-drone/status-and-power-led.webp" alt="电源与状态指示灯电路" /></a>
</details>

<details>
<summary>六轴传感器与四路电机驱动</summary>
<a href="assets/tiny-drone/zy-mpu6050-sensor.webp"><img class="circuit-diagram" src="assets/tiny-drone/zy-mpu6050-sensor.webp" alt="ZY-MPU6050 传感器电路" /></a>
<a href="assets/tiny-drone/motor-driver.webp"><img class="circuit-diagram" src="assets/tiny-drone/motor-driver.webp" alt="四路电机驱动电路" /></a>
</details>

<details>
<summary>摄像头与扩展接口</summary>
<a href="assets/tiny-drone/camera-circuit.webp"><img class="circuit-diagram" src="assets/tiny-drone/camera-circuit.webp" alt="摄像头电路" /></a>
<a href="assets/tiny-drone/expansion-modules.webp"><img class="circuit-diagram" src="assets/tiny-drone/expansion-modules.webp" alt="气压计及测距等扩展接口" /></a>
</details>

[查看完整原理图和 PCB 工程](https://oshwhub.com/xiaochen_study/project_wsijdhkn)。

<a name="guide"></a>

## 实名登记与组装指南

> **焊接调试版**：需要焊接调试好的，请先联系订单客服配合实名登记和设备激活。首次飞行前，请先完成实名登记。客服微信:nopray3693。

<a name="购买前须知"></a>

### 购买前须知

本套件仅供室内电子技术学习、程序开发、组装调试和实验验证，由具备相关知识和操作能力的人员使用。

整套产品尚未完成适用的合规性评估及系统性安全、可靠性验证，目前无法提供整套产品的完整合规证明或第三方检测报告。展示功能和演示效果仅对应当时的测试条件。如果采购需要完整检测报告、认证文件或特定使用资质，请在下单前核对要求。

当前版本的 RID 支持广播式运行识别，尚未实现网络式运行识别。

<a name="实名登记操作流程"></a>

### 实名登记操作流程

1. **准备账号**。买家注册[工信部备案](https://ythzxfw.miit.gov.cn/bssx/alx/bafw/wrjshkq/art/2025/art_4a3ac0d2a1334fda9891ff861325335b.html)和[民航 UOM](https://uom.caac.gov.cn/)账号。进入工信部备案页后，点击「在线办理」。
2. **获取序列号**。客服发无人机照片。买家在工信部备案页面上传照片，取得 `DY00` 开头、后跟 16 位字符的识别码，再私发给客服。
3. **贴标回传**。客服打印序列号标签并贴到机身背面，再拍照发给买家。
4. **实名登记**。买家登录[民航 UOM](https://uom.caac.gov.cn/)，准备无人机正面和贴标后的背面照片。

   <table><tbody><tr><td width="50%" align="center"><img src="assets/tiny-drone/registration/registration-front.webp" alt="正面示例" width="220" /><br /><strong>正面示例</strong></td><td width="50%" align="center"><img src="assets/tiny-drone/registration/registration-back.webp" alt="背面示例" width="220" /><br /><strong>背面示例</strong></td></tr></tbody></table>

5. **填写注册信息**。买家按系统提示填写并上传照片。字段和参数以办理页面及设备实际情况为准。[查看填写示例表](assets/tiny-drone/registration/registration-form.webp)。
6. **私发登记码原图**。买家把 UOM 生成的登记二维码原图通过订单客服私发。下图用于展示二维码弹窗的样式。

   <img src="assets/tiny-drone/registration/registration-qr-example.webp" alt="登记二维码弹窗示意" width="260" />

7. **激活设备**。卖家打开[设备激活工具](https://www.lekaiwu.cn/tools/device-activation/)，上传登记码，连接设备并完成激活。

   <img src="assets/tiny-drone/registration/activation-tool.webp" alt="设备激活工具界面" width="720" />

<a name="source"></a>
<a name="开源链接"></a>

<a name="-相关项目与资源"></a>

## 开源资源与更新

固件基于乐鑫 [ESP-Drone](https://github.com/espressif/esp-drone)，按 [GPL-3.0](https://github.com/jonny-lekaiwu/Tiny-Drone/blob/main/LICENSE) 发布。

- [固件源码](https://github.com/jonny-lekaiwu/Tiny-Drone) · [Tiny-Drone 硬件工程](https://oshwhub.com/xiaochen_study/project_wsijdhkn)
- [Android 源码](https://github.com/jonny-lekaiwu/ESP-Drone-Android) · [iOS 源码](https://github.com/jonny-lekaiwu/ESP-Drone-iOS)
- [实体遥控器文档](https://www.lekaiwu.cn/tiny-drone-controller/) · [遥控器源码](https://github.com/jonny-lekaiwu/Tiny-Drone-Controller) · [遥控器硬件工程](https://oshwhub.com/xiaochen_study/project_nchmaogv)

- [完整网站文档](https://www.lekaiwu.cn/tiny-drone/) · [在线烧录工具](https://www.lekaiwu.cn/tools/firmware/) · [仓库使用与排障指南](docs/Tiny-Drone_使用与排障.md)
- [BOM 物料清单](docs/BOM.md) · [遥控器使用、解锁与固件更新](docs/Tiny-Drone-Controller_README_解锁更新.md)

### 项目更新

| 日期 | 更新 |
| --- | --- |
| 2026-12-20 | 发布 01.00.06 固件（无 RID 版）：修复部分设备（含 N16R8）Wi-Fi 热点偶发搜不到与图传横纹问题，同步定点悬停/定高稳定、全局摇杆柔化与一键电机体检等优化 |
| 2026-12-03 | 更新推荐电池并完善故障排除 |
| 2026-10-28 | 优化排版 |
| 2026-10-08 | 加入在线烧录工具 |
| 2026-09-20 | 加入扩展模块 |
| 2026-09-01 | 发布初始版本 |

<a name="group"></a>
<a name="交流群"></a>

<a name="-学习交流"></a>

### 学习交流

<table><tr><td valign="middle"><img src="assets/tiny-drone/official-account-qr.webp" alt="乐开物公众号关注二维码" width="120" height="120"></td><td valign="middle"><strong>乐开物公众号</strong><br>扫码看项目更新与技术分享。QQ 学习交流群：1121665218。</td></tr></table>

[官网评论区](https://www.lekaiwu.cn/tiny-drone/#交流群) · [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues)
