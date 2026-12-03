# Tiny-Drone

[简体中文](README.md) | **English**

Tiny-Drone is an open-source, palm-sized quadcopter built around the **ESP32-S3**. It supports phone-based control, Wi-Fi video, and a dedicated dual-stick controller. The firmware, schematic, and PCB design are available to build and inspect.

![Tiny-Drone held in one hand](assets/TinyDrone/hero.webp)

## Start here

- **Starting with parts and a bare PCB?** Read the [parts list](docs/BOM.md) and [board fabrication and soldering guide](#prepare-the-pcb-and-parts).
- **Already have an assembled flight controller?** Follow the [six assembly steps](#assemble-the-airframe) and [online flashing guide](#flash-the-firmware-online).
- **Already assembled the drone?** [Connect a controller](#connect-and-control) and follow the [first-flight checks](#first-flight-checks).
- **Something isn't working?** Find the matching symptom in [Troubleshooting and FAQ](#troubleshooting-and-faq).

## See it fly

![Indoor flight and examples of browser and controller operation](assets/TinyDrone/demo.webp)

- [Indoor flight demo](https://www.bilibili.com/video/BV1u4Y46LE1L/)
- [Solder and assemble a kit from parts](https://www.bilibili.com/video/BV1CBtU6UEvK/)
- [Assemble and fly a kit with a prepared flight controller](https://www.bilibili.com/video/BV1zZeU64EGF/)

<p>
  <img src="assets/TinyDrone/tiny-drone-photo-1.webp" alt="Tiny-Drone held in one hand" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-2.webp" alt="Front of Tiny-Drone" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-3.webp" alt="Back of Tiny-Drone" width="23%">
  <img src="assets/TinyDrone/tiny-drone-photo-4.webp" alt="Tiny-Drone with the battery installed" width="23%">
</p>

## Prepare the PCB and parts

1. Check the [BOM](docs/BOM.md) before ordering. Tested ZY-MPU6050 and OV2640 modules are recommended.
2. Open the [schematic and PCB project on OSHWHub](https://oshwhub.com/xiaochen_study/project_wsijdhkn) and export the fabrication files. Use a **1.6 mm PCB** so the rubber motor mounts fit securely.
3. Solder the board. The ZY-MPU6050 module is easier to hand-solder. Inspect the FPC and USB Type-C connectors for unwetted pins and solder bridges.
4. With the battery and USB disconnected, check for a short between VBUS and GND before powering the board.

<p>
  <img src="assets/TinyDrone/hardware-assembly.webp" alt="Hardware assembly diagram" width="48%">
  <img src="assets/TinyDrone/SMT.webp" alt="SMT component placement" width="48%">
</p>

## Assemble the airframe

Disconnect power. Prepare four motors, A/B propellers, the stand, the battery plate, and the battery.

![Six-step Tiny-Drone assembly sequence, from the soldered board to the battery installation](assets/TinyDrone/assembly-flow.webp)

1. **Start with the soldered and inspected flight controller.**
2. **Install the four motors.**
3. **Install the A/B propellers.** Match the positions in [First-flight checks](#first-flight-checks).
4. **Fit the bottom stand.**
5. **Fit the pin headers and mounting plate.** If you use hook-and-loop tape, you can attach the battery with it after fitting the stand.
6. **Secure the battery and power on.** Make sure the propellers turn freely and that the wiring and battery cannot move into their path before applying power.

The recommended battery is a **GNB6501S70A** or a compatible **1S 3.7 V, 650 mAh** LiPo with a **Molex 51005** connector. Check the connector and polarity on the actual battery. Use a charger rated for 1S LiPo and check its connector, polarity, and charge current.

## Flash the firmware online

Use desktop Chrome or Edge and a USB data cable. Close any serial terminal or monitor using the port. Open the [Lekaiwu online flasher](https://www.lekaiwu.cn/tools/firmware/).

### 1. Open the Tiny-Drone flasher

Click the **Tiny-Drone** card on the left. The **Tiny-Drone Controller** card opens the separate remote controller flasher.

![Flasher home page with the Tiny-Drone card highlighted](assets/TinyDrone/flash-open.webp)

### 2. Pick a firmware version and open the serial chooser

Open the firmware dropdown. For indoor assembly and testing, select **No RID (无 RID 版)**. Use the available version shown on the page.

> [!CAUTION]
> Before flying outdoors, switch to **Standard (RID)**, complete the required registration, and file a flight notification or application as required for the location and airspace. See the [registration and assembly guide](https://www.lekaiwu.cn/tiny-drone/#guide).

Connect the battery first. If Windows Device Manager already shows a normal COM port, click **Select COM Port (选择 COM 口)** and choose that port. If USB is still unplugged, open the chooser, plug in the USB data cable, and wait for the port to appear.

![Flasher dialog highlighting the firmware dropdown and the Select COM Port button](assets/TinyDrone/flash-version.webp)

### 3. Authorize the port, flash, and restart

Select the entry that matches your system, then click **Connect (连接)**. The screenshot shows COM5 as an example. The browser starts flashing after authorization. Keep USB connected until the flasher reports completion and asks you to restart the drone.

![Browser serial chooser highlighting the example COM5 port and the Connect button](assets/TinyDrone/flash-port.webp)

If the port appears only briefly, keep the chooser open, reconnect the USB cable, and select the port as soon as it appears. If it still does not show up, see [Troubleshooting and FAQ](#troubleshooting-and-faq).

<details>
<summary>Build and flash from an ESP-IDF terminal</summary>

In a Windows terminal configured for [ESP-IDF v5.5.3](https://dl.espressif.cn/dl/esp-idf/?idf=5.5.3):

```powershell
.\build.bat tiny-drone               # main / no-RID profile
.\build.bat tiny-drone --variant rid  # RID profile
.\build.bat tiny-drone --variant both # build both profiles
```

The build script writes to `tiny-drone-main-build/build` and `tiny-drone-rid-build/build` and points the project's `build` directory at the last successful profile. The merged images are `flash_all.bin` for main and `flash_all_rid.bin` for RID. Select the profile explicitly when flashing. For example, replace `COMX` with the actual port to flash the main profile:

```powershell
idf.py -B tiny-drone-main-build/build -DSDKCONFIG=tiny-drone-main-build/sdkconfig -p COMX flash monitor
```

</details>

## Connect and control

Power on Tiny-Drone, connect to its Wi-Fi network, and choose **stay connected** if the phone warns that the network has no internet access.

| Setting | Value |
| --- | --- |
| Wi-Fi network | `TINY-DRONE_XXXXXXXXXXXX` |
| Factory Wi-Fi password | `87654321` |
| Browser control page | `http://192.168.26.28` |

Use the browser on Android or iPhone, the [Tiny-Drone Android app](https://www.pgyer.com/tinydrone), or the [ESP32-C3 dual-stick controller](https://www.lekaiwu.cn/tiny-drone-controller/). The dedicated controller has a 320 × 240 color display for compatible video and flight status. On the first phone connection, check that the control page shows the virtual sticks.

<p>
  <img src="assets/TinyDrone/mobile-browser-control.webp" alt="Mobile browser control interface" width="31%">
  <img src="assets/TinyDrone/android-app-control.webp" alt="Tiny-Drone Android app" width="31%">
  <img src="assets/TinyDrone/tiny-drone-controller.webp" alt="Dedicated Tiny-Drone controller" width="31%">
</p>

<details>
<summary>Scan to download the Android app</summary>

<img src="assets/TinyDrone/android_app.webp" alt="Tiny-Drone Android app download QR code" width="150">

</details>

## First-flight checks

Find a clear indoor area and start with the airframe level. Disconnect the battery before adjusting motors, propellers, or wiring.

- With the nose pointing forward, use **A–M4 front left**, **B–M1 front right**, **B–M3 rear left**, and **A–M2 rear right**.
- Support the bottom of each motor as you press the propeller on. Leave about **2 mm** from the underside of the propeller to the top of the motor, with similar clearance on all four. Check the gap between the bottom of the motor and the stand as well.
- With power off, turn each propeller gently by hand to check that it clears nearby parts. Secure the battery and wiring. Confirm that basic flight is working before trying altitude hold or positioning expansions.

<p>
  <img src="assets/TinyDrone/propeller-positions.webp" alt="Motor and A/B propeller positions with the nose pointing forward" width="48%">
  <img src="assets/TinyDrone/propeller-clearance-detail.webp" alt="Propeller-to-motor clearance" width="23%">
  <img src="assets/TinyDrone/motor-clearance.webp" alt="Motor-to-stand clearance" width="23%">
</p>

## Troubleshooting and FAQ

For the same answers in Chinese, see the [Chinese README](README.md). For more USB and board-level checks, see the [detailed troubleshooting guide](docs/Tiny-Drone_使用与排障.md).

### Parts and PCB fabrication

<details>
<summary><strong>Q1. Where should I start if I have a kit or a tested board?</strong></summary>

**A.** Start with the BOM, PCB and soldering guide for loose parts. For a soldered flight controller, start with the six-step assembly and propeller diagram. If the drone is already assembled and powered, connect a controller and do the first-flight checks.

</details>

<details>
<summary><strong>Q2. Does a tested unit need flashing?</strong></summary>

**A.** A unit with working firmware can skip initial flashing. Check the order details for its firmware and any registration or activation requirements.

</details>

<details>
<summary><strong>Q3. Which battery and charger fit?</strong></summary>

**A.** Use the recommended GNB6501S70A or a compatible 1S 3.7 V LiPo with the matching connector and polarity. Use a 1S LiPo charger, and check the charge current and connector. For multiple batteries, use a charger with independent channels.

</details>

<details>
<summary><strong>Q4. What PCB thickness should I choose, and why won't my fabrication coupon apply?</strong></summary>

**A.** Choose **1.6 mm** for the motor mounts. If a coupon is unavailable, check the board outline, breakaway tabs, and surface finish against the order conditions. Check the mechanical outline and mounting holes before changing slots, and export fabrication files from a copy of the EDA project.

</details>

<details>
<summary><strong>Q5. Why does the PCB order cost more than expected?</strong></summary>

**A.** Check the outline, fabrication process, panel separation settings, and coupon terms. Old price reports show what earlier orders cost. Use the current fabrication quote.

</details>

<details>
<summary><strong>Q6. What if a spot on the PCB appears to require a jumper wire?</strong></summary>

**A.** Check the schematic and PCB files for your board revision and identify the pads and nets. If it isn't clear, share the board revision and a readable photo before adding a wire.

</details>

### Flashing and connectivity

<details>
<summary><strong>Q7. When and how should I flash firmware?</strong></summary>

**A.** Use the [online flashing walkthrough](#flash-the-firmware-online) for a blank board or when you need to rewrite the full image. A tested board with working firmware can skip initial flashing.

</details>

<details>
<summary><strong>Q8. Windows keeps chiming or the flasher can't see a COM port</strong></summary>

**A.** Try a known USB data cable and confirm the battery is connected. Watch Device Manager while reconnecting USB. If a normal COM port appears briefly, keep the chooser open and select it when it appears. An unknown device or failed enumeration on a hand-soldered board points to the USB-C joints. If the list doesn't change, reverse the USB-C plug. If only one orientation works, inspect the data pins on both sides.

</details>

<details>
<summary><strong>Q9. How do I check the USB connector with a multimeter?</strong></summary>

**A.** Unplug USB and the battery. Check that VBUS and GND are not shorted. Check continuity between the two D+ pins and between the two D− pins, and make sure D+ isn't shorted to D−. Use the schematic to check the data paths to the MCU. Retest for shorts with power off after any solder work, then reconnect the battery and USB and check Device Manager.

</details>

<details>
<summary><strong>Q10. Can I use an iPhone?</strong></summary>

**A.** Yes. Join the drone's Wi-Fi and open `http://192.168.26.28` in the browser. Keep the connection if the phone reports no internet access.

</details>

<details>
<summary><strong>Q11. Wi-Fi is connected, but I can't see the control page</strong></summary>

**A.** Verify the phone is still connected to the drone's hotspot and type the full `http://192.168.26.28` address. If the hotspot is missing, check the battery and that the board starts normally.

</details>

### Assembly and flight

<details>
<summary><strong>Q12. Where do the A/B propellers go, and how far should I press them in?</strong></summary>

**A.** Use the [propeller diagram and clearance check](#first-flight-checks). Keep about 2 mm between each propeller and the motor top, and check that all four turn freely with power off.

</details>

<details>
<summary><strong>Q13. The motors don't respond after power-on</strong></summary>

**A.** Place the drone level and watch the status LED. If it flashes slowly, verify the MPU6050 connection and self-test.

</details>

<details>
<summary><strong>Q14. Throttle stopped responding after a collision</strong></summary>

**A.** A fall may have triggered an emergency stop. Disconnect power and check the propellers, motors, and battery mounting. If there is no apparent damage, place the drone level and power it on again.

</details>

<details>
<summary><strong>Q15. One propeller doesn't spin</strong></summary>

**A.** Disconnect power. Check that the propeller is free and inspect the motor wires and joints. Test with a known-working motor if appropriate. If that doesn't help, check continuity from the MCU to the corresponding driver and inspect its joints.

</details>

<details>
<summary><strong>Q16. All propellers spin, but the drone won't lift off</strong></summary>

**A.** Check the A/B type, direction, and location of all four propellers first. Then check the battery charge and weight. Disconnect power before swapping a propeller.

</details>

<details>
<summary><strong>Q17. The drone flips as soon as it lifts off</strong></summary>

**A.** Lower throttle and disconnect power. Verify all four A/B positions, check for rubbing, and compare the propeller-to-motor clearances against the 2 mm reference.

</details>

<details>
<summary><strong>Q18. The drone drifts while its heading stays steady</strong></summary>

**A.** Check the assembly first, then try small trim changes in the app. For example, adjust Roll Trim a little at a time for lateral drift and observe the result after each change.

</details>

<details>
<summary><strong>Q19. The drone keeps turning on its own</strong></summary>

**A.** Disconnect power and compare the height and angle of the four motors. If the nose yaws counterclockwise viewed from above, you can try raising the front-left motor slightly. Change one thing at a time so you can compare the result.

</details>

### Camera and expansion modules

<details>
<summary><strong>Q20. The camera isn't detected or there is no picture</strong></summary>

**A.** Check the initialization log. If initialization fails, inspect the FPC socket and ribbon and check the 1.3 V and 2.8 V rails. With power off, try a known-good OV2640. The detailed troubleshooting guide also lists OV3660. If initialization succeeds but there is still no picture, disconnect power and check the signal joints for shorts to ground, power, or adjacent pins.

</details>

<details>
<summary><strong>Q21. The video has horizontal lines, or the XC6206P132MR measures around 1.3 V</strong></summary>

**A.** Start with the battery. Low charge and motor interference can make lines more visible. About 1.3 V is the expected output for the XC6206P132MR. If there is no video, check the other camera rail and the FPC connector as well.

</details>

<details>
<summary><strong>Q22. Where can I buy the camera module?</strong></summary>

**A.** The guide doesn't specify a seller. Prefer a tested OV2640 with a cable and connector that match your board, then verify the video feed when you receive it.

</details>

<details>
<summary><strong>Q23. After a hard crash, the LED, USB and Wi-Fi all stopped working</strong></summary>

**A.** If you can perform board-level checks safely, see whether the MCU EN pin stays low relative to GND after power-on. Disconnect battery and USB before checking for an EN-to-GND short. If EN stays low and there is no short, the detailed troubleshooting guide covers the capacitor near EN.

</details>

<details>
<summary><strong>Q24. Do I need the expansion modules, and can the drone hold position continuously?</strong></summary>

**A.** Set up basic flight first. Expansion modules can add altitude hold, range measurement, or position hold. Position-hold software is still being tuned. Its performance depends on the sensors, environment, and configuration.

</details>

<details>
<summary><strong>Q25. Can I switch to 1503 brushless motors or add GPS?</strong></summary>

**A.** The project does not currently document support for that conversion. Use the combinations documented by the published schematic, motor driver, and firmware when reproducing this build.

</details>

<details>
<summary><strong>Q26. What is the Wi-Fi range, and where are the firmware and app sources?</strong></summary>

**A.** There is no measured maximum control range in the project documentation. See the [firmware](https://github.com/jonny-lekaiwu/Tiny-Drone), [Android source](https://github.com/jonny-lekaiwu/ESP-Drone-Android), and [iOS source](https://github.com/jonny-lekaiwu/ESP-Drone-iOS).

</details>

If the issue is still unclear, include the PCB revision, firmware version, LED behavior, and which step failed. Add a Device Manager screenshot or relevant serial log where available. Post in [GitHub Issues](https://github.com/jonny-lekaiwu/Tiny-Drone/issues) or the [OSHWHub project discussion](https://oshwhub.com/xiaochen_study/project_wsijdhkn).

## Hardware and resources

- [Schematic and PCB design](https://oshwhub.com/xiaochen_study/project_wsijdhkn) and [BOM](docs/BOM.md)
- [ESP32-S3 and ADC](assets/TinyDrone/esp32s3-and-adc.webp), [power](assets/TinyDrone/power-supply.webp), and [status LEDs](assets/TinyDrone/status-and-power-led.webp)
- [ZY-MPU6050](assets/TinyDrone/zy-mpu6050-sensor.webp), [motor drivers](assets/TinyDrone/motor-driver.webp), [camera](assets/TinyDrone/camera-circuit.webp), and [expansion interface](assets/TinyDrone/expansion-modules.webp)
- [Dedicated controller source](https://github.com/jonny-lekaiwu/Tiny-Drone-Controller) and [controller hardware](https://oshwhub.com/xiaochen_study/project_nchmaogv)
- [Full Lekaiwu guide](https://www.lekaiwu.cn/tiny-drone/)

The firmware is based on Espressif's [ESP-Drone](https://github.com/espressif/esp-drone) and is released under [GPL-3.0](LICENSE).

## Community and updates

Follow the Lekaiwu WeChat account for project updates and technical posts, or join the QQ discussion group **1121665218**.

<img src="assets/TinyDrone/official-account-qr.webp" alt="Lekaiwu WeChat official account QR code" width="120">
