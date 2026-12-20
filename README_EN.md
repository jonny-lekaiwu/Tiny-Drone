# Tiny-Drone

[简体中文](README.md) | **English**

<a name="features"></a>
<a name="-tiny-drone-能做什么"></a>

<p align="center">
  <a href="#start">
    <picture>
      <source media="(max-width: 600px)" srcset="assets/tiny-drone/hero-readme-en-mobile.webp">
      <img src="assets/tiny-drone/hero-readme-en.webp" alt="Tiny-Drone: ESP32-S3 · Phone / remote control · Live Wi-Fi video · Broadcast RID — Start building" width="960">
    </picture>
  </a>
</p>

Tiny-Drone is an open-source micro quadcopter based on the **ESP32-S3**. Its firmware builds on Espressif's [ESP-Drone](https://github.com/espressif/esp-drone), adding live Wi-Fi video streaming, browser-based control, Broadcast Remote ID (RID), and support for additional sensors.

The software is released under the [GPL-3.0 License](LICENSE), and the [hardware design is open source](https://oshwhub.com/xiaochen_study/project_wsijdhkn).

<a name="photos"></a>
<a name="-实物展示"></a>

<a name="product-photos"></a>

## 📸 Product Photos

<p align="center">
  <a href="assets/tiny-drone/gallery/front-right.webp"><img src="assets/tiny-drone/gallery/front-right-readme-frame.webp" width="19%" alt="Front three-quarter view"></a>
  <a href="assets/tiny-drone/gallery/side-view.webp"><img src="assets/tiny-drone/gallery/side-view-readme-frame.webp" width="19%" alt="Side view"></a>
  <a href="assets/tiny-drone/gallery/phone-control.webp"><img src="assets/tiny-drone/gallery/phone-control-readme-frame.webp" width="19%" alt="Phone controls"></a>
  <a href="assets/tiny-drone/gallery/handheld.webp"><img src="assets/tiny-drone/gallery/handheld-readme-frame.webp" width="19%" alt="Handheld view"></a>
  <a href="assets/tiny-drone/gallery/flight.webp"><img src="assets/tiny-drone/gallery/flight-readme-frame.webp" width="19%" alt="In flight"></a>
</p>

<a name="start"></a>

## Start Here

<p align="left">
  <a href="#build"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/en-build-light.webp"><img src="assets/tiny-drone/start-cards/en-build-dark.webp" width="268" height="100" alt="Build from scratch：BOM, PCB fabrication and soldering"></picture></a>
  <a href="#assembly"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/en-assembly-light.webp"><img src="assets/tiny-drone/start-cards/en-assembly-dark.webp" width="268" height="100" alt="Have a flight controller?：Assembly, flashing and connection"></picture></a>
  <a href="#control"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/start-cards/en-control-light.webp"><img src="assets/tiny-drone/start-cards/en-control-dark.webp" width="268" height="100" alt="Already assembled?：Preflight checks and troubleshooting"></picture></a>
</p>

[Bill of materials (BOM)](#bom) · [Online flashing](#flash) · [Registration](#guide) · [FAQ](#troubleshoot)

<a name="videos"></a>
<a name="-看它飞起来"></a>

## See It Fly

Watch the drone in action, then choose the tutorial that matches your current stage of assembly.

<a name="position-hold-demo"></a>
<a name="video-position-hold"></a>
<details open>
<summary><strong>Tiny-Drone Position-Hold Improvement (Chinese video)</strong></summary>

<p align="center">
  <a href="https://www.bilibili.com/video/BV1MkmUzREvT/">
    <img src="assets/tiny-drone/position-hold-demo.gif" alt="Tiny-Drone position-hold demo" width="798">
  </a>
</p>

[Play video](https://www.lekaiwu.cn/tiny-drone/#video-position-hold) · [Watch on Bilibili](https://www.bilibili.com/video/BV1MkmUzREvT/)

</details>

### Phone and Remote Controller Demo

<p align="center">
  <img src="assets/tiny-drone/demo.webp" alt="Tiny-Drone indoor flight, browser control and dedicated controller demonstrations" width="798">
</p>

<a name="flight"></a>
<a name="室内飞行"></a>
<a name="video-indoor-flight"></a>
<a name="视频-室内飞行演示"></a>
<details open>
<summary><strong>Indoor flight demo</strong></summary>

See actual short-range indoor flight and control performance.

[Play video](https://www.lekaiwu.cn/tiny-drone/#video-indoor-flight)

</details>

<a name="solder-video"></a>
<a name="套件焊接及组装教程"></a>
<a name="video-kit-soldering"></a>
<a name="视频-套件焊接及组装教程"></a>
<details>
<summary><strong>Kit soldering and assembly</strong></summary>

For builders starting with loose components who need to solder the PCB themselves.

[Play video](https://www.lekaiwu.cn/tiny-drone/#video-kit-soldering)

</details>

<a name="setup"></a>
<a name="调试好的-组装和起飞操作教程"></a>
<a name="video-setup-and-first-flight"></a>
<a name="视频-调试版组装和起飞"></a>
<details>
<summary><strong>Assembly and takeoff with a pre-tested board</strong></summary>

For builders with a soldered and tested flight controller who are ready to assemble and fly.

[Play video](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight)

</details>

Want to return to this project later? Star the [GitHub repository](https://github.com/jonny-lekaiwu/Tiny-Drone) or bookmark the project on [OSHWHub](https://oshwhub.com/xiaochen_study/project_wsijdhkn).

<a name="️-复刻-tiny-drone"></a>

<a name="build"></a>

## Parts, PCB Fabrication and Soldering

<p align="left">
  <a href="#bom"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/en-bom-light.webp"><img src="assets/tiny-drone/build-step-cards/en-bom-dark.webp" width="164" height="86" alt="Prepare components：BOM / Parts kit"></picture></a>
  <a href="#pcb"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/en-pcb-light.webp"><img src="assets/tiny-drone/build-step-cards/en-pcb-dark.webp" width="164" height="86" alt="Fabricate the PCB：1.6 mm board"></picture></a>
  <a href="#solder"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/en-solder-light.webp"><img src="assets/tiny-drone/build-step-cards/en-solder-dark.webp" width="164" height="86" alt="Solder components：Paste / Hot plate"></picture></a>
  <a href="#assembly"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/en-assembly-light.webp"><img src="assets/tiny-drone/build-step-cards/en-assembly-dark.webp" width="164" height="86" alt="Assemble the drone：Six illustrated steps"></picture></a>
  <a href="#flash"><picture><source media="(prefers-color-scheme: light)" srcset="assets/tiny-drone/build-step-cards/en-flash-light.webp"><img src="assets/tiny-drone/build-step-cards/en-flash-dark.webp" width="164" height="86" alt="Flash online：Browser serial port"></picture></a>
</p>

<a name="01--准备元器件"></a>

<a name="bom"></a>

### 01 · Prepare the Components

Purchase the components listed in the **[bill of materials (BOM)](docs/BOM.md)**, or order a [parts kit](https://item.taobao.com/item.htm?ft=t&id=1080586148318). Tested ZY-MPU6050 and OV2640 modules are recommended.

[View the repository BOM](docs/BOM.md) · [Download the BOM as CSV](assets/tiny-drone/tiny-drone-bom.csv)

<div align="center"><img src="assets/tiny-drone/components-and-materials.webp" alt="Components and assembly materials" width="720" /></div>

<a name="02--pcb-打板与硬件组装"></a>

<a name="pcb"></a>

### 02 · PCB Fabrication and Hardware Assembly

Open the [OSHWHub schematic and PCB project](https://oshwhub.com/xiaochen_study/project_wsijdhkn), export the PCB files, and place an order. **Select a PCB thickness of 1.6 mm**. Other thicknesses may leave a gap between the rubber motor grommets and the PCB, making the motors less secure.

<table>
<tr>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/hardware-assembly.webp"><img src="assets/tiny-drone/hardware-assembly.webp" alt="Hardware assembly" width="390"></a><br><b>Hardware assembly</b></td>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/SMT.webp"><img src="assets/tiny-drone/SMT.webp" alt="SMT component placement diagram" width="390"></a><br><b>SMT placement diagram</b></td>
</tr>
</table>

<a name="03--焊接"></a>

<a name="solder"></a>

### 03 · Soldering

- Use the ZY-MPU6050 module to make hand-soldering the gyroscope easier.
- A USB soldering iron with a knife tip is recommended for the FPC connector. Use flux and drag soldering to remove solder bridges.
- For the 16-pin USB Type-C connector, use medium-temperature solder paste with a compact knife-tip soldering iron.
- After soldering, keep the board unpowered and use a multimeter to check for a short circuit between VBUS and GND before applying power.

<a name="焊接完成后--六步组装"></a>

<a name="assembly"></a>

## After Soldering · Six-Step Assembly

Disconnect the power supply before assembly. Prepare the four motors, A/B propellers, landing feet, retaining board and battery, then follow the arrows below.

<table>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-1.webp"><img src="assets/tiny-drone/assembly-1.webp" alt="1. Soldered board ready for assembly" width="220"></a><br><b>1. Ready to assemble</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-2.webp"><img src="assets/tiny-drone/assembly-2.webp" alt="2. Install the motors" width="220"></a><br><b>2. Install motors</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-3.webp"><img src="assets/tiny-drone/assembly-3.webp" alt="3. Install the propellers" width="220"></a><br><b>3. Install propellers</b></td>
</tr>
<tr>
<td colspan="4"></td>
<td align="center" valign="middle"><b>↓</b></td>
</tr>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-6.webp"><img src="assets/tiny-drone/assembly-6.webp" alt="6. Install the battery and power on" width="220"></a><br><b>6. Fit battery and power on</b></td>
<td width="5%" align="center" valign="middle"><b>←</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-5.webp"><img src="assets/tiny-drone/assembly-5.webp" alt="5. Install the pin headers and retaining board" width="220"></a><br><b>5. Fit headers and retaining board</b></td>
<td width="5%" align="center" valign="middle"><b>←</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-4.webp"><img src="assets/tiny-drone/assembly-4.webp" alt="4. Install the landing feet" width="220"></a><br><b>4. Fit landing feet</b></td>
</tr>
</table>

In Step 3, check the A/B propellers against the [propeller layout diagram](#install). Before powering on in Step 6, check the propellers, wires, and battery mounting.

<a name="电池也可以用魔术贴固定"></a>

### Alternative Battery Mount: Hook-and-Loop Tape

After Step 4, if you prefer hook-and-loop tape, attach the tape first, press the battery into place, and power on once the battery is secure.

<table>
<tr>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-7.webp"><img src="assets/tiny-drone/assembly-7.webp" alt="Attach the hook-and-loop tape" width="220"></a><br><b>Attach the tape</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-8.webp"><img src="assets/tiny-drone/assembly-8.webp" alt="Press the battery into place and secure it" width="220"></a><br><b>Secure the battery</b></td>
<td width="5%" align="center" valign="middle"><b>→</b></td>
<td width="30%" align="center" valign="middle"><a href="assets/tiny-drone/assembly-9.webp"><img src="assets/tiny-drone/assembly-9.webp" alt="Power on after securing the battery" width="220"></a><br><b>Power on</b></td>
</tr>
</table>

Check the propellers, wiring, and battery mounting before applying power. [Watch the assembly and takeoff tutorial for the pre-tested board](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight).

<a name="assembly-closeups"></a>

<a name="assembly-closeups"></a>
<a name="assembly-close-up-videos"></a>

### Assembly Videos

Follow the clips in order to see the hand movements and part placement. Enable sound in the player if needed.

<a name="assembly-video-1"></a>
<a name="video-install-motors"></a>
<a name="组装视频-安装电机"></a>
#### 01 · Install the motors

https://github.com/user-attachments/assets/92fed5b8-a20b-402b-a7c9-0670890a4c80

<a name="assembly-video-2"></a>
<a name="video-check-propellers"></a>
<a name="组装视频-安装前观察桨叶"></a>
#### 02 · Check the propellers before installation

https://github.com/user-attachments/assets/52467c3a-bc7b-4ee6-ac33-fc963b91ccd3

<a name="assembly-video-3"></a>
<a name="video-install-propeller-a"></a>
<a name="组装视频-安装A桨叶"></a>
#### 03 · Install A propellers

https://github.com/user-attachments/assets/1eb168c7-cdb2-4fbf-8423-f55840df166f

<a name="assembly-video-4"></a>
<a name="video-install-propeller-b"></a>
<a name="组装视频-安装B桨叶"></a>
#### 04 · Install B propellers

https://github.com/user-attachments/assets/a4c7e31d-77c6-4a4e-b9eb-02fb1e349ace

<a name="assembly-video-5"></a>
<a name="video-adjust-propeller-clearance"></a>
<a name="组装视频-调整桨叶与电机间距"></a>
#### 05 · Adjust propeller clearance

https://github.com/user-attachments/assets/43515179-89aa-4711-bee4-0d6e0f620839

<a name="assembly-video-6"></a>
<a name="video-install-landing-feet"></a>
<a name="组装视频-安装脚座"></a>
#### 06 · Install the landing feet

https://github.com/user-attachments/assets/5d7c412b-3005-4195-829a-b7bf0ad962ce

<a name="assembly-video-7"></a>
<a name="video-install-camera"></a>
<a name="组装视频-安装摄像头"></a>
#### 07 · Install the camera

https://github.com/user-attachments/assets/7501262d-1cfb-4f0f-a73c-475222eac878

<a name="assembly-video-8"></a>
<a name="video-apply-hook-and-loop"></a>
<a name="组装视频-贴魔术贴"></a>
#### 08 · Apply hook-and-loop tape

https://github.com/user-attachments/assets/497bd67b-893b-4bb8-a0cb-5a915efecc61

<a name="assembly-video-9"></a>
<a name="video-install-battery"></a>
<a name="组装视频-安装电池"></a>
#### 09 · Install the battery

https://github.com/user-attachments/assets/06140b7f-51a1-4e74-b459-188933abf024

<a name="assembly-video-10"></a>
<a name="video-full-assembly"></a>
<a name="组装视频-完整视频"></a>
#### 10 · Full assembly video

https://github.com/user-attachments/assets/026d7a1f-e145-47b4-bd9a-b95bf9644508

<a name="电池和充电器选购"></a>

### Choosing a Battery and Charger

- **Recommended battery:** GNB6501S70A (Gaoneng/GNB), 1S 3.7 V, 650 mAh, 70C, with a small white Molex 51005 connector. Consider keeping several batteries to swap between flights. Check connector type and polarity before purchasing.
- **A multi-port 1S lithium battery charger is recommended**, such as a four-port model with independent charging channels. Before purchasing, confirm support for this 1S 3.7 V LiPo battery and check the connector, polarity, and charging current.

<table>
<tr>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/guide/battery.webp"><img src="assets/tiny-drone/guide/battery-aligned.webp" alt="GNB 6501S70A battery" width="390"></a></td>
<td width="50%" align="center" valign="top"><a href="assets/tiny-drone/guide/charger.webp"><img src="assets/tiny-drone/guide/charger-aligned.webp" alt="Multi-port lithium battery charger" width="390"></a></td>
</tr>
<tr>
<td width="50%" align="center"><strong>GNB 6501S70A battery</strong></td>
<td width="50%" align="center"><strong>Multi-port lithium battery charger</strong></td>
</tr>
</table>

<a name="04--在线烧录"></a>

<a name="flash"></a>

## How to Flash the Firmware

Use Chrome or Edge on a computer, prepare a USB data cable, and close any tools that are using the serial port. [Open the Lekaiwu online firmware flasher](https://www.lekaiwu.cn/tools/firmware/).

<table>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-open.webp"><img src="assets/tiny-drone/flash-open.webp" alt="Online flashing home page with the Tiny-Drone card on the left outlined in red" width="420"></a><br><sub>Fig. 1 · Flight controller flashing entry</sub>
</td>
<td width="52%" valign="top">
<p><strong>1. Open Tiny-Drone</strong></p>
<p>Click the <strong>Tiny-Drone</strong> card outlined in red on the left. <strong>Tiny-Drone Controller</strong> on the right is the flashing entry for the dedicated remote controller.</p>
</td>
</tr>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-version.webp"><img src="assets/tiny-drone/flash-version.webp" alt="Firmware dialog with the No RID version and Select COM Port button outlined in red" width="420"></a><br><sub>Fig. 2 · Select firmware and open the serial port dialog</sub>
</td>
<td width="52%" valign="top">
<p><strong>2. Choose a firmware version</strong></p>
<p>Click the upper red box to open the drop-down menu. For indoor assembly and testing, select the <strong>No RID version (无 RID 版)</strong> by default. Refer to the version number shown on the page.</p>
<p><strong>Before outdoor flight:</strong> Switch to the <strong>Standard version (RID)</strong>, complete <strong>real-name registration</strong>, and file or obtain flight approval as required for your location and airspace. <a href="#guide">Registration and assembly guide</a></p>
<p><strong>3. Open Select COM Port (选择 COM 口)</strong></p>
<p>Connect the battery to the flight controller first. If the USB connector on the new board is already soldered and Windows Device Manager shows a valid COM port, click Select COM Port in the lower red box and select that same port. There is no need to unplug and reconnect USB.</p>
<p>If USB is not connected yet, open the port selection dialog first, then plug in the USB data cable and select the corresponding port when it appears.</p>
</td>
</tr>
<tr>
<td width="48%" valign="top" align="center">
<a href="assets/tiny-drone/flash-port.webp"><img src="assets/tiny-drone/flash-port.webp" alt="Browser permission dialog with example port COM5 above and the Connect button below, both outlined in red" width="420"></a><br><sub>Fig. 3 · Select the correct COM port, then click Connect</sub>
</td>
<td width="52%" valign="top">
<p><strong>4. Select the port and connect</strong></p>
<p>Click the serial port in the upper red box. The example shows <code>USB JTAG/serial debug unit (COM5)</code>; select the actual COM port shown in your Device Manager. Click <strong>Connect (连接)</strong> in the lower red box. Flashing starts automatically after permission is granted.</p>
<p><strong>5. Wait for flashing to finish, then restart</strong></p>
<p>Keep USB connected during flashing. When the page shows <strong>Flashing complete, please restart the device (烧录完成，请重启设备)</strong>, restart the flight controller. Once your phone can find the drone's Wi-Fi hotspot, continue to <a href="#control">connection and control</a>.</p>
</td>
</tr>
</table>

> **Can't find the COM port?** If the serial port appears only briefly, keep the selection dialog open, unplug and reconnect USB, then select the port as soon as it appears. If it still does not show up, follow the [USB serial troubleshooting guide](#usb).

<details>
<summary>For developers · Build and flash from the command line</summary>

Use [ESP-IDF v5.5.3](https://dl.espressif.cn/dl/esp-idf/?idf=5.5.3). In Windows ESP-IDF PowerShell, open the project root and choose a command:

| Firmware | Command | Output in the project root |
| --- | --- | --- |
| No RID (default) | `.\build.bat tiny-drone` | `flash_all.bin` |
| Standard (RID) | `.\build.bat tiny-drone --variant rid` | `flash_all_rid.bin` |
| Both versions | `.\build.bat tiny-drone --variant both` | Both files |

`both` builds RID first, then No RID. The merged files include the bootloader, partition table, initial OTA data and app. A compatible tool can flash them from `0x0`. For the RID version, choose `flash_all_rid.bin`. The No RID version is for indoor assembly and debugging; see the [registration and assembly guide](#guide) before outdoor flight.

To flash the compiled RID version and open serial logs, substitute the actual Windows COM port for `COMX`:

```powershell
idf.py -B tiny-drone-rid-build/build -DSDKCONFIG=tiny-drone-rid-build/sdkconfig -p COMX flash monitor
```

For No RID, replace both occurrences of `tiny-drone-rid-build` with `tiny-drone-main-build`. After compiling both versions, the root `build` points to the last successful No RID build, so the command specifies the build directory and config explicitly.

Both builds were checked with Xtensa GCC 14.2. If GCC 15.2 is also installed and the script selects it, use the tool directory for ESP-IDF 5.5.3.

</details>

<a name="-三种控制方式"></a>

<a name="control"></a>

## Connect with a Phone or Dedicated Controller

Power on Tiny-Drone and connect to its Wi-Fi hotspot. If your phone reports that the network has no internet access, choose to stay connected.

| Item | Value |
| --- | --- |
| Drone Wi-Fi hotspot | `TINY-DRONE_XXXXXXXXXXXX` |
| Default Wi-Fi password | `87654321` |
| Browser address | `http://192.168.26.28` |

<table>
<tr>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/mobile-browser-control.webp"><img src="assets/tiny-drone/mobile-browser-control.webp" alt="Tiny-Drone browser control interface" width="260"></a><br><b>Web browser · Android and iPhone</b></td>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/android-app-control.webp"><img src="assets/tiny-drone/android-app-control.webp" alt="Tiny-Drone Android app control interface" width="260"></a><br><b>Android app · Control, video and settings</b></td>
<td width="33%" align="center" valign="top"><a href="assets/tiny-drone/tiny-drone-controller.webp"><img src="assets/tiny-drone/tiny-drone-controller.webp" alt="Tiny-Drone dedicated dual-stick controller" width="260"></a><br><b>Dedicated controller · Dual sticks and color screen</b></td>
</tr>
</table>

Open the address above in your phone browser and make sure the control interface appears before preparing for the first flight. Android users can also use the [Tiny-Drone App](https://www.pgyer.com/tinydrone).

<a name="实体遥控器"></a>

### Dedicated Remote Controller

[Controller operation, unlocking, and firmware updates](docs/Tiny-Drone-Controller_README_解锁更新.md)

The companion ESP32-C3 controller features dual sticks and a 320 × 240 color display. It connects to the drone's hotspot and can display compatible video streams and flight status. [Open the controller documentation](https://www.lekaiwu.cn/tiny-drone-controller/).

<details>
<summary><strong>Scan to download the Android app</strong></summary>
<br>
<img src="assets/android_app.webp" alt="Android app download QR code" width="160" />
</details>

<a name="test-flight"></a>
<a name="05--调整并试飞"></a>

<a name="️-飞行前请注意"></a>

## Preflight Checklist

Allow sufficient clear space indoors. Disconnect the battery before adjusting motors, propellers, or wiring.

> [!IMPORTANT]
> This kit is intended only for indoor electronics education, software development, assembly, debugging, and experimental validation. The complete product has not yet undergone applicable conformity assessment or comprehensive safety and reliability validation. The current RID implementation supports Broadcast Remote ID, but not Network Remote ID. Before purchasing or flying outdoors, consult the [registration and assembly guide](https://www.lekaiwu.cn/tiny-drone/#guide) and check the applicable requirements.

<a name="安装注意事项"></a>

<a name="install"></a>

### Installation Notes

Disconnect the battery and use the diagram to identify the front of the drone. The propeller positions are: front left **A–M4**, front right **B–M1**, rear left **B–M3**, and rear right **A–M2**.

<a href="assets/tiny-drone/propeller-positions.webp"><img src="assets/tiny-drone/propeller-positions.webp" alt="Four propeller positions and front direction" width="440" /></a>

Leave approximately **2 mm** between the underside of each propeller and the top of its motor. Keep the gaps as consistent as possible across all four propellers, and also leave clearance between the bottom of each motor and its landing foot. Before applying power, gently turn each propeller by hand to make sure nothing rubs.

<table>
<tr>
<td width="50%" align="center" valign="top">
<a href="assets/tiny-drone/propeller-clearance-display.webp">
<img src="assets/tiny-drone/propeller-clearance-display.webp" alt="Red circle marks the clearance between the propeller and the top of the motor" width="369">
</a><br>
<b>Propeller-to-motor clearance</b>
</td>
<td width="50%" align="center" valign="top">
<a href="assets/tiny-drone/motor-clearance-display.webp">
<img src="assets/tiny-drone/motor-clearance-display.webp" alt="Orange circle marks the clearance between the motor bottom and the landing foot" width="369">
</a><br>
<b>Motor-to-landing-foot clearance</b>
</td>
</tr>
</table>

<a name="注意事项"></a>
<a name="safety"></a>

### Checks Before Power-On

- Keep the motors as vertical as possible, with similar mounting heights. Support the bottom of each motor while gently pressing on its propeller. With power disconnected, turn each propeller by hand to check for rubbing.
- Make sure the battery is secure, the drone is level, and the wires cannot contact the propellers. Confirm basic flight is working before trying additional functions such as altitude hold or position hold.
- If horizontal lines appear in the video stream, check the battery first. Motor interference or low battery voltage may make image artifacts more noticeable. [See camera and video troubleshooting](#camera).
- Before outdoor flight, consult the [registration and assembly guide](#guide).

<a name="故障排除"></a>

<a name="troubleshoot"></a>

<a name="-故障排除"></a>

## Beginner FAQ and Troubleshooting

Find the symptom you are experiencing, then expand the corresponding question and follow the checks.

<table>
<tr>
<td width="25%" align="center"><a href="#usb"><strong>COM port not found</strong></a></td>
<td width="25%" align="center"><a href="#takeoff-faq"><strong>Takeoff or flips</strong></a></td>
<td width="25%" align="center"><a href="#camera"><strong>No camera image</strong></a></td>
<td width="25%" align="center"><a href="#pcb-coupon"><strong>PCB coupon</strong></a></td>
</tr>
</table>

<a name="评论区补充问答"></a>
<a name="faq"></a>

### Purchasing, Parts and PCB Fabrication

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. I have loose parts or a pre-tested board. Where should I start?</strong></summary>

**A.** If you have components and a bare PCB, start with the BOM, PCB fabrication, and soldering. If your flight controller is already soldered and tested, go straight to the six-step assembly guide and propeller layout diagram. If the battery is already fitted and the drone can power on, follow the phone connection instructions to open the control interface, then perform the preflight checks.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Do I need to flash firmware on a pre-tested version?</strong></summary>

**A.** A pre-tested version supplied with working firmware can skip flashing. Refer to your order details to confirm whether firmware has been installed and whether registration and activation are required.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Which battery and charger should I choose?</strong></summary>

**A.** Refer to the GNB6501S70A battery (1S 3.7 V, 650 mAh, 70C, small white Molex 51005 connector). Check the connector and polarity against the actual hardware. Choose a charger that supports this 1S LiPo battery. For multi-port charging, consider a charger with independent channels, and verify the connectors, polarity, and charging current.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="pcb-coupon"></a>
<a name="打板时用不了免费打样券怎么办"></a>
<details open>
<summary><strong>Q. What PCB thickness should I use, and how do I use a free PCB prototyping coupon?</strong></summary>

**A.** Choose a **1.6 mm** PCB to ensure the rubber grommets fit securely. If the coupon is unavailable, check the board outline and the mouse-bite holes (rows of small perforations between board sections) around the landing feet, battery retaining board, and camera mount. If you need to change the slots, first copy the design to your own EDA project, verify the part outlines and mounting holes, then export the fabrication files. Check the OSP surface finish and coupon eligibility conditions. The order page and final review determine eligibility.

[See detailed repository troubleshooting (Chinese)](docs/Tiny-Drone_使用与排障.md#打板时用不了免费打样券怎么办)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why is the quote for five PCBs higher than expected?</strong></summary>

**A.** Check the board outline, fabrication process, panel separation, and coupon eligibility. Prices mentioned in the comments reflect orders placed at that time; refer to the current quote for actual costs.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. A PCB connection looks like it needs a jumper wire. What should I do?</strong></summary>

**A.** Compare the schematic and PCB project for the matching revision, and identify the exact pads and nets involved. Replies in older comments refer only to the specific locations discussed at the time. If you are still unsure, provide the board revision and a clear screenshot rather than adding a jumper to an unidentified connection.

</details>
</td>
</tr>
</tbody>
</table>

### Firmware Flashing, USB and Phone Connection

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. How and when should I flash the firmware?</strong></summary>

**A.** For a blank board or a full firmware reflash, open the [online flashing tool](https://www.lekaiwu.cn/tools/firmware/) in Chrome or Edge on a computer. For indoor assembly and testing, select Tiny-Drone's No RID version (无 RID 版) by default. Before outdoor flight, follow the outdoor flight notice in the firmware flashing section. After checking for shorts, connect the battery first. If Device Manager shows a valid COM port, click Select COM Port and choose the same port. If USB is not connected, you can open the dialog first and then plug in the cable. Flashing begins automatically after selecting the port and connecting; restart when prompted. A pre-tested board that is already working can skip initial flashing.

[Full illustrated flashing instructions](#flash) · [Repository flashing troubleshooting (Chinese)](docs/Tiny-Drone_使用与排障.md#怎么烧录固件)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="usb"></a>
<a name="usb-插上后找不到-com-口无法烧录"></a>
<details open>
<summary><strong>Q. Why does my computer keep making USB connection sounds, or why is there no COM port in the flashing page?</strong></summary>

**A.** Try a known-good USB data cable and make sure the battery is connected. Open Windows Device Manager and unplug and reconnect USB once to observe the list. **If a valid COM port appears only briefly**, open the flashing page first and select it as soon as it appears. **If an unknown USB device or enumeration failure is reported**, inspect the USB Type-C connector on a hand-soldered board for poor joints, unsoldered pins, and bridges. **If the list does not change at all**, try reversing the Type-C plug. If only one orientation is recognized, inspect the data pins on both sides of the connector.

[Detailed USB troubleshooting in the repository (Chinese)](docs/Tiny-Drone_使用与排障.md#usb-插上后找不到-com-口无法烧录)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. How can I check the USB connector with a multimeter and verify it after rework?</strong></summary>

**A.** Disconnect **both USB and the battery**. Use continuity mode to verify there is no short between VBUS (USB power) and GND. The two D+ pins should be connected to each other, as should the two D− pins, with no short between D+ and D−. Refer to the schematic and check continuity from both data lines to the MCU pins. A poor solder joint makes unreliable contact; a solder bridge connects pins that should be separate. During rework, ensure solder wets both the pin and pad. For hot-plate soldering, medium-temperature paste with a melting point of around 183°C can be used. With power disconnected, recheck for shorts, then reconnect the battery and USB to see whether the system recognizes the board.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. How do I connect my phone? Does iPhone work?</strong></summary>

**A.** Connect to `TINY-DRONE_XXXXXXXXXXXX` using the default Wi-Fi password `87654321`. Android users can use the [Tiny-Drone App](https://www.pgyer.com/tinydrone). Both Android and iPhone users can open `http://192.168.26.28` in a browser. If your phone reports that the Wi-Fi network has no internet connection, choose to stay connected before opening the control page.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. I'm connected to Wi-Fi, but the control interface does not appear. Why?</strong></summary>

**A.** Make sure your phone is still connected to the drone's hotspot and enter the full address `http://192.168.26.28` in the browser address bar. If the hotspot itself is not available, first confirm the battery has charge and the device has started. Then compare the symptoms with the FAQ about USB and Wi-Fi both failing after a collision.

</details>
</td>
</tr>
</tbody>
</table>

### Assembly, Power-On and First Flight

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Where do the four A/B propellers go, and how far should I press them on?</strong></summary>

**A.** Disconnect the battery first. With the front of the drone facing forward, the positions are: front left **A–M4**, front right **B–M1**, rear left **B–M3**, and rear right **A–M2**. Leave approximately **2 mm** between each propeller and the top of its motor, keeping all four gaps as consistent as possible. Support the motor bottom while gently pressing on the propeller, then turn each propeller by hand to check for rubbing. Also check the gap between the motor bottom and the landing foot.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. The drone is powered on, but there is no response to the throttle. Why?</strong></summary>

**A.** Leave the drone stationary on a level surface and observe the status LED. If the LED flashes slowly, check whether the MPU6050 passes its self-test and verify the module connections first.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why is there no throttle response after a collision?</strong></summary>

**A.** The drone may have detected a fall and entered emergency-stop mode. Disconnect the power and check the propellers, motors, and battery mounting. If nothing appears damaged, place the drone on a level surface and power it on again.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why does one propeller fail to spin?</strong></summary>

**A.** Disconnect power and check for a jammed propeller, damaged motor wires, and poor solder joints. After a collision, try a known-good motor to isolate the fault. If replacing the motor does not help, check the solder joints and continuity from the MCU to the corresponding motor driver channel.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<a name="takeoff-faq"></a>
<details open>
<summary><strong>Q. All the propellers spin, but the drone won't take off. Why?</strong></summary>

**A.** Check the A/B propeller orientation and positions against the layout diagram. Then check whether the battery is too heavy or has insufficient charge. If a propeller is installed incorrectly, disconnect power before swapping it.

[Check the propeller layout](#install) · [Detailed takeoff troubleshooting (Chinese)](docs/Tiny-Drone_使用与排障.md#起飞问题)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why does the drone flip over as soon as it lifts off?</strong></summary>

**A.** Reduce throttle and disconnect power. Check the position of each A/B propeller and make sure it rotates without rubbing. Inspect the gaps between the propellers and motor tops, using approximately 2 mm as a reference.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. The heading is stable, but the drone drifts forward, backward, left, or right. What should I do?</strong></summary>

**A.** Check the assembly first, then use the app's Trim settings for small adjustments. For example, if the drone drifts to the left, slightly increase Roll Trim (left/right trim). Observe the result after each adjustment.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why does the drone keep rotating on its own?</strong></summary>

**A.** Disconnect power and inspect the mounting heights and angles of all four motors. If the nose keeps turning counterclockwise when viewed from above, try raising the front-left motor slightly. Change only one thing at a time and observe the result.

</details>
</td>
</tr>
</tbody>
</table>

### Camera, Collisions and Expansion

<table width="100%">
<tbody>
<tr>
<td width="100%" valign="top">
<a name="camera"></a>
<a name="无法识别摄像头"></a>
<details open>
<summary><strong>Q. Why is the camera not detected, or why is there no image even after initialization?</strong></summary>

**A.** Check the camera initialization log first. **If initialization fails**, check the FPC connector, ribbon cable, and both the **1.3 V and 2.8 V** supply rails. Disconnect power and try a known-good **OV2640** for comparison; the troubleshooting guide also lists the **OV3660**. **If initialization succeeds but there is still no image**, disconnect power and inspect signal-line solder joints and check for shorts to ground, power, or adjacent pins.

[Camera ribbon cable, power supply and replacement checks (Chinese)](docs/Tiny-Drone_使用与排障.md#无法识别摄像头)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Why are there horizontal lines in the image, or why does XC6206P132MR output only about 1.3 V?</strong></summary>

**A.** Low battery voltage or motor interference can make horizontal lines more visible; check the battery first. Approximately 1.3 V is the expected output of XC6206P132MR. If video is still unavailable, check the other camera supply rail and the FPC connector as well.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Is there a specific purchase link for the camera?</strong></summary>

**A.** The current documentation does not specify a fixed supplier link. Choose a tested OV2640 with a ribbon cable and interface matching this board, then verify the video stream after receiving it.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. After a hard crash, the LEDs are off and both USB and the Wi-Fi hotspot disappear. What should I check?</strong></summary>

**A.** If you have the equipment and skills for board-level measurements, check whether the MCU's EN (enable) pin remains low relative to GND after power-on. Disconnect the battery and USB, then check for a short between EN and GND. If EN stays low and no short is found, the original troubleshooting record suggests considering replacement of a nearby EN capacitor with one of the same specification, then checking EN, the status LED, USB, and the hotspot again.

[USB and Wi-Fi troubleshooting after a collision (Chinese)](docs/Tiny-Drone_使用与排障.md#猛烈撞击后上电usb-和-wi-fi-都没反应)

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Are the barometer, range sensor and position-hold modules required? Can the drone maintain a fixed position continuously?</strong></summary>

**A.** You can start with basic flight. The expansion board can be used for altitude hold, range sensing, or position hold. The existing position-hold software is still being optimized, and performance depends on the sensors, environment, and tuning.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. Can I convert it to 1503 brushless motors or add GPS?</strong></summary>

**A.** The current project documentation does not confirm a compatible implementation. Use the functions supported by the published schematics, drivers, and firmware as your build baseline.

</details>
</td>
</tr>
<tr>
<td width="100%" valign="top">
<details>
<summary><strong>Q. What is the maximum flight distance, and where are the firmware and app sources?</strong></summary>

**A.** There is currently no measured maximum Wi-Fi control range. The project publishes the [firmware](https://github.com/jonny-lekaiwu/Tiny-Drone), [Android source code](https://github.com/jonny-lekaiwu/ESP-Drone-Android), and [iOS source code](https://github.com/jonny-lekaiwu/ESP-Drone-iOS).

</details>
</td>
</tr>
</tbody>
</table>

### Still Having a Problem?

Note which step you are stuck on, then collect the PCB revision, firmware version, LED status, Device Manager screenshots or serial logs, and the steps you have already tried. Share this information when requesting help on [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues) or in the [OSHWHub project comments](https://oshwhub.com/xiaochen_study/project_wsijdhkn).

<a name="相关教程与物料清单"></a>

### Related Tutorials and BOM

[Flight demo](https://www.lekaiwu.cn/tiny-drone/#video-indoor-flight) · [Soldering tutorial](https://www.lekaiwu.cn/tiny-drone/#video-kit-soldering) · [Pre-tested board assembly](https://www.lekaiwu.cn/tiny-drone/#video-setup-and-first-flight) · [Download BOM](assets/tiny-drone/tiny-drone-bom.csv)

<a name="-tiny-drone-内部硬件"></a>

## Internal Hardware and Schematics

The ESP32-S3 handles flight control, wireless communication, and video streaming. The ZY-MPU6050 provides six-axis motion sensing, and four motor driver channels control the coreless brushed motors. A barometer, VL53L1X range sensor, and position-hold module can be installed as needed.

<details open>
<summary>ESP32-S3 MCU and ADC</summary>
<a href="assets/tiny-drone/esp32s3-and-adc.webp"><img src="assets/tiny-drone/esp32s3-and-adc.webp" alt="ESP32-S3 MCU and battery voltage ADC circuit" /></a>
</details>

<details>
<summary>Power Supply and Status LEDs</summary>
<a href="assets/tiny-drone/power-supply.webp"><img src="assets/tiny-drone/power-supply.webp" alt="Power supply schematic" /></a>
<a href="assets/tiny-drone/status-and-power-led.webp"><img src="assets/tiny-drone/status-and-power-led.webp" alt="Power and status LED circuits" /></a>
</details>

<details>
<summary>Six-Axis Sensor and Four-Channel Motor Driver</summary>
<a href="assets/tiny-drone/zy-mpu6050-sensor.webp"><img src="assets/tiny-drone/zy-mpu6050-sensor.webp" alt="ZY-MPU6050 sensor circuit" /></a>
<a href="assets/tiny-drone/motor-driver.webp"><img src="assets/tiny-drone/motor-driver.webp" alt="Four-channel motor driver circuit" /></a>
</details>

<details>
<summary>Camera and Expansion Interfaces</summary>
<a href="assets/tiny-drone/camera-circuit.webp"><img src="assets/tiny-drone/camera-circuit.webp" alt="Camera circuit" /></a>
<a href="assets/tiny-drone/expansion-modules.webp"><img src="assets/tiny-drone/expansion-modules.webp" alt="Expansion interfaces for the barometer and range sensor" /></a>
</details>

[View the full schematic and PCB project](https://oshwhub.com/xiaochen_study/project_wsijdhkn).

<a name="guide"></a>

## Registration and Assembly Guide

> **Pre-soldered and tested edition.** Contact order support for real-name registration and device activation. Complete registration before the first flight. Support on WeChat: nopray3693.

<a name="购买前须知"></a>

### Before You Buy

This kit is intended for indoor electronics education, software development, assembly, debugging, and experimental validation by people with the necessary knowledge and skills.

The complete kit has not undergone applicable conformity assessment or comprehensive safety and reliability validation. Full conformity documents or third-party test reports are not currently available. Demonstrations reflect the conditions of the original tests only. If your purchase requires test reports, certification, or particular qualifications, check those requirements before ordering.

The current firmware supports Broadcast Remote ID, but not Network Remote ID.

<a name="实名登记操作流程"></a>

### Real-Name Registration Steps

1. **Set up your accounts.** Register with the [MIIT filing portal](https://ythzxfw.miit.gov.cn/bssx/alx/bafw/wrjshkq/art/2025/art_4a3ac0d2a1334fda9891ff861325335b.html) and [CAAC UOM](https://uom.caac.gov.cn/). Select the online service on the MIIT page.
2. **Get the serial number.** Order support sends a photo of the drone. Upload it to the MIIT page to obtain the identifier beginning with `DY00` followed by 16 characters. Send the identifier privately to order support.
3. **Apply the label.** Order support prints the serial label, attaches it to the back, and sends a photo back to the buyer.
4. **Register with UOM.** Sign in and prepare photographs of the front and the labeled back of the drone.

   <table><tbody><tr><td width="50%" align="center"><img src="assets/tiny-drone/registration/registration-front.webp" alt="Example front photo" width="220"><br><strong>Front example</strong></td><td width="50%" align="center"><img src="assets/tiny-drone/registration/registration-back.webp" alt="Example labeled back photo" width="220"><br><strong>Back example</strong></td></tr></tbody></table>

5. **Complete the form.** Follow the portal instructions and upload the photos. Use the fields requested by the portal and the actual device specifications. [See a sample form](assets/tiny-drone/registration/registration-form.webp).
6. **Send the original QR image privately.** Send the UOM registration QR image directly to order support. The image below illustrates the dialog.

   <img src="assets/tiny-drone/registration/registration-qr-example.webp" alt="Example registration QR dialog" width="260">

7. **Activate the device.** The seller opens the [device activation tool](https://www.lekaiwu.cn/tools/device-activation/), uploads the registration code, connects the device, and completes activation.

   <img src="assets/tiny-drone/registration/activation-tool.webp" alt="Device activation tool" width="720">

<a name="source"></a>
<a name="开源链接"></a>

<a name="-相关项目与资源"></a>

## Open-Source Resources and Updates

The firmware is based on Espressif's [ESP-Drone](https://github.com/espressif/esp-drone) and released under the [GPL-3.0](https://github.com/jonny-lekaiwu/Tiny-Drone/blob/main/LICENSE) license.

- [Firmware source code](https://github.com/jonny-lekaiwu/Tiny-Drone) · [Tiny-Drone hardware project](https://oshwhub.com/xiaochen_study/project_wsijdhkn)
- [Android source code](https://github.com/jonny-lekaiwu/ESP-Drone-Android) · [iOS source code](https://github.com/jonny-lekaiwu/ESP-Drone-iOS)
- [Controller documentation](https://www.lekaiwu.cn/tiny-drone-controller/) · [Controller source code](https://github.com/jonny-lekaiwu/Tiny-Drone-Controller) · [Controller hardware project](https://oshwhub.com/xiaochen_study/project_nchmaogv)

- [Full website documentation](https://www.lekaiwu.cn/tiny-drone/) · [Online firmware flasher](https://www.lekaiwu.cn/tools/firmware/) · [Repository operation and troubleshooting guide (Chinese)](docs/Tiny-Drone_使用与排障.md)
- [Bill of materials (BOM)](docs/BOM.md) · [Controller operation, unlocking, and firmware updates](docs/Tiny-Drone-Controller_README_解锁更新.md)

### Project Updates

| Date | Update |
| --- | --- |
| 2026-12-20 | Released firmware 01.00.06 (No-RID): fixed intermittent Wi-Fi hotspot visibility on some modules (including N16R8), reduced video horizontal banding, and synced position-hold/altitude-hold stability, softer stick expo, and one-tap motor check |
| 2026-12-03 | Updated the recommended battery and expanded troubleshooting |
| 2026-10-28 | Improved documentation layout |
| 2026-10-08 | Added the online firmware flasher |
| 2026-09-20 | Added expansion modules |
| 2026-09-01 | Initial release |

<a name="community"></a>
<a name="group"></a>
<a name="交流群"></a>

<a name="-学习交流"></a>

### Community and Support

<table><tr><td valign="middle"><img src="assets/tiny-drone/official-account-qr.webp" alt="Lekaiwu WeChat official account QR code" width="120" height="120"></td><td valign="middle"><strong>Lekaiwu WeChat official account</strong><br>Scan for project updates and technical articles. QQ community group: 1121665218.</td></tr></table>

[Website discussion](https://www.lekaiwu.cn/tiny-drone/#交流群) · [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues)
