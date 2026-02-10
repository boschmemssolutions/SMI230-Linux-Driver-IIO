# Bosch SMI230 IIO Driver

## 1. Overview

The SMI230 is a combined triaxial accelerometer (ACC) and triaxial gyroscope (GYR) for non-safety related applications, e.g. for in-dash navigation in the passenger compartment. Within one package, the SMI230 offers the detection of acceleration and angular rate for the x-, y-, and z-axis. The digital standard serial peripheral interface (SPI) of the SMI230 allows for bi-directional data transmission. To increase flexibility, both gyroscope and accelerometer can be operated individually, but can also be tied together for data synchronization purposes.

## 2. Hardware Setup

> **Note:** This Hardware Setup serves as a quick startup kit to help the user run and understand the driver. It is for demonstration purposes, not supposed to be used in a production environment.

### 2.1 Hardware Components

1. Raspberry Pi 3 or 4 (32-bit ARM or 64-bit ARM64)
2. SMI230 sensor + Shuttleboard + Motherboard (acquirable from Bosch)
3. Connection cable (female to female)
4. A micro SD card

### 2.2 Cable Connection

```
 .................................                      .................................
.?^^^^^^^^^^~~~~~~~~^^^^^^^^^^^^^~?       VDD          !!^^^^^^^^^~~~~~~~~~~~~~~^^^^^^^^7~
:?          Host Board            Y~~~~~~~~~~~~~~~~~~~~J~ 2    SMI230 Mother Board      !!
:?                               .J       GND          ?^                               !~
:?                               .Y~~~~~~~~~~~~~~~~~~~~J^ 3                             !~
:?                               .J                    7^                               !~
:?                               .J       MOSI         7^                               !~
:?                               .Y~~~~~~~~~~~~~~~~~~~~J~ 5                             !~
:?                               .J       MISO         ?^                               !~
:?                               .Y~~~~~~~~~~~~~~~~~~~~J~ 4                             !~
:?                               .Y       SCLK         J~                               !~
:?                               .J~~~~~~~~~~~~~~~~~~~~?~ 6                             !~
:?                               .Y      SPI CE0       J~                               !~
:?                               .Y~~~~~~~~~~~~~~~~~~~~J~ 8                             !~
:?                               .J      SPI CE1       7^                               !~INT1
:?                               .J~~~~~~~~~~~~~~~~~~~~7^ 14                         21 !~~~~~~~
:?                               .J                    7^                               !~     |
:?                               .J                    7^                               !~INT3 |
:?                               .J      INT2          7^                            22 !~~~~~~~
:?                               .Y~~~~~~~~~~~~~~~~~~~~J^ 20                            !~
:?                               .J      INT4          ?^                               !~
:?                                Y~~~~~~~~~~~~~~~~~~~~J^ 19                            !~
:J...............................:J                    7~...............................7~
 ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^                    :^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^.
```

### 2.3 First Startup

1. Write Raspberry Pi OS Image to SD Card
2. Insert SD Card into the Raspberry Pi and power on
3. Enable SSH on the Raspberry Pi
4. Switch the Bus selection to SPI on the mother board (the green LED shall be on)

## 3. Software Setup

### 3.1 Required Software

1. Linux kernel source
2. SMI230 IIO Linux driver: https://github.com/boschmemssolutions/SMI230-Linux-Driver-IIO
3. Linux environment (native or as VM)

> **Note:** We do not recommend building the driver with the Linux kernel directly on the Raspberry Pi. This takes too long. Building on a PC is much faster. Since the toolchain is Linux based, a Linux environment is required.

Install the toolchain and dependencies:

```bash
sudo apt install crossbuild-essential-armhf crossbuild-essential-arm64
sudo apt install git bc bison flex libssl-dev make libc6-dev libncurses-dev
```

Clone the Linux kernel (we use kernel v6.6):

```bash
git clone --depth=1 --branch stable_20240529 https://github.com/raspberrypi/linux.git
```

Clone the SMI230 IIO Linux driver:

```bash
git clone --depth=1 https://github.com/boschmemssolutions/SMI230-Linux-Driver-IIO.git
```

### 3.2 Build SMI230 IIO Linux Driver

#### Integrate Linux Driver into Linux Kernel

Copy source code into the Linux kernel:

```bash
cp -r SMI230-Linux-Driver-IIO/drivers/iio/imu/smi230 linux/drivers/iio/imu/
```

Add entry in `linux/drivers/iio/imu/Kconfig`:

```kconfig
source "drivers/iio/imu/smi230/Kconfig"
```

Add entry in `linux/drivers/iio/imu/Makefile`:

```makefile
obj-y += smi230/
```

#### Extend Device Tree

Extend the device tree with the sensor entries. This part is hardware specific. Please consult your hardware vendor on how to configure it properly for your hardware.

**I2C example:**

```dts
fragment@0 {
    target = <&i2c_arm>;
    __dormant__ {
        #address-cells = <1>;
        #size-cells = <0>;
        status = "okay";

        smi230acc: smi230acc@18 {
            compatible = "bosch,smi230acc";
            reg = <0x18>;
            interrupt-parent = <&gpio>;
            interrupts = <26 1>; /* IRQ_TYPE_EDGE_RISING */
            interrupt-names = "ACC_INT";
            status = "okay";
        };
    };
};

fragment@1 {
    target = <&i2c_arm>;
    __dormant__ {
        #address-cells = <1>;
        #size-cells = <0>;
        status = "okay";

        smi230gyro: smi230gyro@68 {
            compatible = "bosch,smi230gyro";
            reg = <0x68>;
            interrupt-parent = <&gpio>;
            interrupts = <20 1>; /* IRQ_TYPE_EDGE_RISING */
            interrupt-names = "GYRO_INT";
            status = "okay";
        };
    };
};
```

**SPI example:**

```dts
fragment@2 {
    target = <&spi0>;
    __dormant__ {
        #address-cells = <1>;
        #size-cells = <0>;
        status = "okay";

        smi230acc@0 {
            compatible = "bosch,smi230acc";
            spi-max-frequency = <10000000>;
            reg = <0>;
            interrupt-parent = <&gpio>;
            interrupts = <26 1>; /* IRQ_TYPE_EDGE_RISING */
            interrupt-names = "ACC_INT";
        };
    };
};

fragment@3 {
    target = <&spi0>;
    __dormant__ {
        #address-cells = <1>;
        #size-cells = <0>;
        status = "okay";

        smi230gyro@1 {
            compatible = "bosch,smi230gyro";
            spi-max-frequency = <10000000>;
            reg = <1>;
            interrupt-parent = <&gpio>;
            interrupts = <20 1>; /* IRQ_TYPE_EDGE_RISING */
            interrupt-names = "GYRO_INT";
        };
    };
};
```

#### Build SMI230 Linux Driver with the Kernel

Configure the driver:

```bash
cd linux
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- bcm2711_defconfig
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- menuconfig
```

> **Hint:** To activate an option, press "y" on the option. A `*` appears, which means this option is activated as part of the kernel. Alternatively press "m" on the option. An `M` appears, which means this option is activated as a kernel module, and you need to manually install it.

Navigate to:

```
Device Drivers -->
  <*>Industrial I/O support  --->
    -*-     Industrial I/O buffering based on kfifo
    -*-     Industrial I/O triggered buffer support
    Inertial measurement units  --->
      <*> Bosch Sensor SMI230 Inertial Measurement Unit
        Select communication interface (Enable SPI connection)  --->
        [*] Enable data-sync interrupt          (optional)
        Select ACC interrupt output pin (use int2 as interrupt output)  --->
        Select GYRO interrupt output pin (use int4 as source)  --->
        Interrupt Features (deactivate interrupt features)  --->
```

Build:

```bash
make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs
```

> **Note:** The build process takes quite long the first time. The `-j$(nproc)` option enables parallel build using all available processor cores.

#### Install the Kernel to SD Card

Insert the SD card. A `bootfs` partition and a `rootfs` partition will be mounted. Find the mount point (in Ubuntu it looks like `/media/username/bootfs` and `/media/username/rootfs`).

```bash
export KERNEL=kernel8
export SD_BOOT_PATH=/media/username/bootfs
export SD_ROOTFS_PATH=/media/username/rootfs
sudo env PATH=$PATH make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- INSTALL_MOD_PATH=$SD_ROOTFS_PATH modules_install
sudo cp $SD_BOOT_PATH/$KERNEL.img $SD_BOOT_PATH/$KERNEL-backup.img
sudo cp arch/arm64/boot/Image $SD_BOOT_PATH/$KERNEL.img
sudo cp arch/arm64/boot/dts/broadcom/*.dtb $SD_BOOT_PATH/
sudo cp arch/arm64/boot/dts/overlays/*.dtb* $SD_BOOT_PATH/overlays/
```

#### Adapt Boot Configuration

Open `config.txt` in the boot partition and add the following entries:

**SPI:**
```
dtparam=spi=on
dtoverlay=smi230-spi,smi230acc
dtoverlay=smi230-spi,smi230gyro
```

**I2C:**
```
dtparam=i2c_arm=on,i2c_arm_baudrate=400000
dtoverlay=smi230-i2c,smi230acc
dtoverlay=smi230-i2c,smi230gyro
```

Remove the SD card and insert it into the Raspberry Pi.

## 4. Working with the SMI230 Linux Driver

### 4.1 Check Driver Initialization

Power on the board. Check if the driver was initialized properly:

```bash
dmesg | grep smi230
```

If the driver was installed properly, two IIO device folders will be created:

```
/sys/bus/iio/devices/iio:device0
/sys/bus/iio/devices/iio:device1
```

> **Note:** Folder names are assigned automatically by the system and do not reflect the sensor type. Read the `name` file in each device folder to identify the sensor:

```bash
cd /sys/bus/iio/devices/iio:device0
sudo su
cat name
smi230acc
```

### 4.2 Accelerometer — Command Line Usage

> **Note:** To change sensor settings, root access is required. Use `sudo su` to switch to root. For the following examples we use accelerometer at `iio:device0`. Check the device number by reading `cat /sys/bus/iio/devices/iio:device0/name`.

**Enable / disable the sensor (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_en
0
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
cat /sys/bus/iio/devices/iio:device0/in_accel_en
1
```

Check available enable values:

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_en_available
0 1
```

**Read raw sensor data (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_x_raw
7980
cat /sys/bus/iio/devices/iio:device0/in_accel_y_raw
cat /sys/bus/iio/devices/iio:device0/in_accel_z_raw
cat /sys/bus/iio/devices/iio:device0/in_temp_raw
```

**Set measurement range via scale (IIO standard):**

The measurement range is controlled through the standard `in_accel_scale` attribute. The scale value determines the sensitivity in mg/LSB.

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_scale
0.061035
cat /sys/bus/iio/devices/iio:device0/in_accel_scale_available
0.061035 0.122070 0.244140 0.488281
echo 0.122070 > /sys/bus/iio/devices/iio:device0/in_accel_scale
```

Scale to range mapping:

| Scale (mg/LSB) | Range |
|---|---|
| 0.061035 | ±2g |
| 0.122070 | ±4g |
| 0.244140 | ±8g |
| 0.488281 | ±16g |

Physical value = `in_accel_x_raw` × `in_accel_scale` (in mg)

**Set output data rate (IIO standard, normal mode only):**

```bash
cat /sys/bus/iio/devices/iio:device0/sampling_frequency
100.000000
cat /sys/bus/iio/devices/iio:device0/sampling_frequency_available
12.500000 25.000000 50.000000 100.000000 200.000000 400.000000 800.000000 1600.000000
echo 200 > /sys/bus/iio/devices/iio:device0/sampling_frequency
```

**Bandwidth filter (device-specific, normal mode only):**

```bash
cat /sys/bus/iio/devices/iio:device0/bw
normal
echo osr2 > /sys/bus/iio/devices/iio:device0/bw
```

Values: `normal`, `osr2` (oversampling 2x), `osr4` (oversampling 4x)

**FIFO watermark (device-specific):**

```bash
echo 50 > /sys/bus/iio/devices/iio:device0/fifo_wm_frame
```

Range: 0-98 frames

**Self-test (device-specific):**

```bash
cat /sys/bus/iio/devices/iio:device0/self_test
acc self test success
```

**HR timer polling (device-specific, alternative to hardware interrupts):**

```bash
echo 1 > /sys/bus/iio/devices/iio:device0/timer_enable
echo 10000000 > /sys/bus/iio/devices/iio:device0/timer_period
```

The timer period is specified in nanoseconds (e.g. 10000000 = 10ms).

### 4.3 Gyroscope — Command Line Usage

> **Note:** For the following examples we use gyroscope at `iio:device1`. Check the device number by reading `cat /sys/bus/iio/devices/iio:device1/name`.

**Enable / disable the sensor (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_en
0
echo 1 > /sys/bus/iio/devices/iio:device1/in_anglvel_en
```

Check available enable values:

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_en_available
0 1 2
```

Values: `0` (suspend), `1` (normal), `2` (deep suspend)

**Read raw sensor data (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_x_raw
cat /sys/bus/iio/devices/iio:device1/in_anglvel_y_raw
cat /sys/bus/iio/devices/iio:device1/in_anglvel_z_raw
```

**Set measurement range via scale (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_scale
0.061035156
cat /sys/bus/iio/devices/iio:device1/in_anglvel_scale_available
0.003814697 0.007629395 0.015258789 0.030517578 0.061035156
echo 0.015258789 > /sys/bus/iio/devices/iio:device1/in_anglvel_scale
```

Scale to range mapping:

| Scale (dps/LSB) | Range |
|---|---|
| 0.003814697 | ±125 dps |
| 0.007629395 | ±250 dps |
| 0.015258789 | ±500 dps |
| 0.030517578 | ±1000 dps |
| 0.061035156 | ±2000 dps |

Physical value = `in_anglvel_x_raw` × `in_anglvel_scale` (in dps)

**Set output data rate (IIO standard, normal mode only):**

```bash
cat /sys/bus/iio/devices/iio:device1/sampling_frequency
2000
cat /sys/bus/iio/devices/iio:device1/sampling_frequency_available
100 200 400 1000 2000
echo 1000 > /sys/bus/iio/devices/iio:device1/sampling_frequency
```

**Bandwidth/ODR combined control (device-specific, normal mode only):**

For fine-grained bandwidth control beyond what `sampling_frequency` provides:

```bash
cat /sys/bus/iio/devices/iio:device1/bw_odr
bw523_odr2000
echo bw116_odr1000 > /sys/bus/iio/devices/iio:device1/bw_odr
```

Values: `bw523_odr2000`, `bw230_odr2000`, `bw116_odr1000`, `bw47_odr400`, `bw23_odr200`, `bw12_odr100`, `bw64_odr200`, `bw32_odr100`

**FIFO watermark (device-specific):**

```bash
echo 50 > /sys/bus/iio/devices/iio:device1/fifo_wm_frame
```

Range: 0-98 frames

**Self-test (device-specific):**

```bash
cat /sys/bus/iio/devices/iio:device1/self_test
gyro self test success
```

### 4.4 Reading Buffered Data from C

The SMI230 driver provides two user-space interfaces:

1. **IIO Buffer** — SMI230 writes sensor data into the IIO buffer from kernel space. User-space programs read data from this buffer.
2. **IIO Event** — SMI230 sends IIO Events to user space to inform that a sensor event occurred (e.g. sensor value over threshold).

#### Building IIO Tools

The source code can be found in the Linux kernel source tree at `tools/iio/iio_generic_buffer.c`.

Build the IIO tools:

```bash
cd linux/tools
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- iio
```

Upload `iio_generic_buffer` and `iio_event_monitor` to the board.

#### ACC Example: Read Sensor Data

> **Note:** Run `iio_generic_buffer` as root. Use the device name to select the sensor.

```bash
root@raspberrypi:~# ./iio_generic_buffer -n smi230acc -c -1 -a
iio device number being used is 0
iio trigger number being used is 0
Enabling all channels
Enabling: in_accel_y_en
Enabling: in_temp_object_en
Enabling: in_accel_x_en
Enabling: in_timestamp_en
Enabling: in_accel_z_en
/sys/bus/iio/devices/iio:device0 smi230acc-trigger
87.000000 5.000000 8033.000000 26500.000000 1734559005920419779
87.000000 3.000000 8026.000000 26500.000000 1734559005930259755
86.000000 13.000000 8020.000000 26500.000000 1734559005940125825
89.000000 -4.000000 8027.000000 26500.000000 1734559005950007363
[accX accY accZ temperature time_ns]
```

> **Hint:** Check the device number of smi230acc by reading `name` from the device folder:
>
> ```bash
> cat /sys/bus/iio/devices/iio:device0/name
> smi230acc
> ```

## 5. SMI230 Firmware Features

The firmware features use IIO events to signal the user-space application that a sensor event occurred (e.g. acceleration value over threshold). To use these features, enable `Interrupt Features` in the kernel configuration (`menuconfig`).

To read events from user space, use the `iio_event_monitor` tool built from the kernel source tree (see section 4.4).

```bash
cd linux/tools
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- iio
```

Upload `iio_event_monitor` to the board.

> **Note:** The IIO event types defined by the Linux kernel do not directly map to the SMI230 firmware features. The driver maps each feature to the closest existing IIO event type as described below.

### 5.1 Any-Motion

Any-motion detection uses the absolute difference (slope) between the current input and an acceleration reference sample to detect the motion status of the device. This feature can be used for wake-up. An interrupt is generated when the absolute difference exceeds a configurable, preset threshold for a preset duration. For more details see SMI230 TCD.

**IIO mapping:** event type `roc`, direction `rising`

Any-motion configuration can be found under:

```
/sys/bus/iio/devices/iio:deviceX/events
├── in_accel_x_roc_rising_en            // enable/disable any-motion X-axis
├── in_accel_y_roc_rising_en            // enable/disable any-motion Y-axis
├── in_accel_z_roc_rising_en            // enable/disable any-motion Z-axis
├── roc_rising_period                   // configure any-motion duration
└── roc_rising_value                    // configure any-motion threshold
```

Enable any-motion X-axis with default duration and threshold:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_enable
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_roc_rising_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Move sensor in the X-axis. Any-motion events will appear:

```
Event: time: 1667837753823018925, type: accel(x|y|z), channel: 0, evtype: roc, direction: rising
Event: time: 1667837753842726224, type: accel(x|y|z), channel: 0, evtype: roc, direction: rising
```

### 5.2 No-Motion

No-motion detection uses the absolute slope between two consecutive acceleration signal samples to detect the static state of the device. An interrupt is generated if the slope of all enabled axes remains smaller than a preset threshold for a preset duration. For more details see SMI230 TCD.

**IIO mapping:** event type `roc`, direction `falling`

No-motion configuration can be found under:

```
/sys/bus/iio/devices/iio:deviceX/events
├── in_accel_x_roc_falling_en           // enable/disable no-motion X-axis
├── in_accel_y_roc_falling_en           // enable/disable no-motion Y-axis
├── in_accel_z_roc_falling_en           // enable/disable no-motion Z-axis
├── roc_falling_period                  // configure no-motion duration
└── roc_falling_value                   // configure no-motion threshold
```

Enable no-motion X-axis with default duration and threshold:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_enable
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_roc_falling_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Since the sensor is static, no-motion events come immediately after command execution:

```
Event: time: 1667845513396539597, type: accel(x&y&z), channel: 0, evtype: roc, direction: falling
Event: time: 1667845513416250976, type: accel(x&y&z), channel: 0, evtype: roc, direction: falling
```

### 5.3 Data Synchronization

To achieve data synchronization on SMI230, the new data interrupt signal from the gyroscope needs to be connected to one of the interrupt pins of the accelerometer (which can be configured as input pins). The internal signal processing unit of the accelerometer uses the data-ready signal from the gyroscope to synchronize and interpolate the data, considering the group delay of the sensors. The accelerometer can then notify the host of available data. With this technique, it is possible to achieve synchronized data and provide accelerometer data at an ODR up to 2 kHz. The data synchronization feature supports 100 Hz, 200 Hz, 400 Hz, 1 kHz and 2 kHz data rates. For more details see SMI230 TCD.

> **Note:** The SMI230 interrupt pins INT1 (ACC) and INT3 (GYR) have to be connected externally on the PCB. The GYR new data interrupt needs to be mapped to INT3, while INT1 needs to be configured as an input pin. For a data-ready host notification, the interrupt pin INT2 (ACC) shall be used.

Reconfigure the kernel to activate data synchronization:

```bash
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- menuconfig
```

```
Device Drivers -->
  <*>Industrial I/O support  --->
    -*-     Industrial I/O buffering based on kfifo
    -*-     Industrial I/O triggered buffer support
    Inertial measurement units  --->
      <*> Bosch Sensor SMI230 Inertial Measurement Unit
        Select communication interface (Enable SPI connection)  --->
        [*] Enable data-sync interrupt
```

Build and install to SD card (see section 3.2).

In data sync mode, the standard IIO `sampling_frequency` attribute controls the synchronized output data rate:

```
/sys/bus/iio/devices/iio:deviceX
├── sampling_frequency                      // data sync output data rate (IIO standard)
└── sampling_frequency_available            // valid data sync output data rates (IIO standard)
```

> **Hint:** Check the device number of smi230acc by reading `name` from the device folder.

Enable ACC and set output data rate to 100 Hz:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_enable
cat /sys/bus/iio/devices/iio:device0/sampling_frequency_available
100 200 400 1000 2000
echo 100 > /sys/bus/iio/devices/iio:device0/sampling_frequency
```

Read synchronized ACC+GYRO data from the buffer:

```bash
./iio_generic_buffer -n smi230acc -c -1 -a
iio device number being used is 0
iio trigger number being used is 0
Enabling all channels
Enabling: in_accel_y_en
Enabling: in_anglvel_z_en
Enabling: in_accel_x_en
Enabling: in_timestamp_en
Enabling: in_anglvel_y_en
Enabling: in_accel_z_en
Enabling: in_anglvel_x_en
/sys/bus/iio/devices/iio:device0 smi230acc-trigger
-6.000000 -20.000000 8197.000000 -2.000000 3.000000 -2.000000 1669286887634661928
 6.000000 -13.000000 8210.000000 -1.000000 2.000000 -2.000000 1669286887644684248
 7.000000  -8.000000 8214.000000 -4.000000 3.000000 -1.000000 1669286887654704745
[accX_sync accY_sync accZ_sync gyroX gyroY gyroZ time_ns]
```
