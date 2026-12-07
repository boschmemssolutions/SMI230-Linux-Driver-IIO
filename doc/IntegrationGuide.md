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

The accelerometer and the gyroscope are separate nodes with the compatibles `bosch,smi230acc` and `bosch,smi230gyro`. The interrupt is optional; its name must be `ACC_INT` or `GYRO_INT`. Supported trigger types are rising or falling edge and high or low level; the driver configures the sensor pin polarity to match. Without an interrupt the driver can only buffer data through its polling timer (see section 4.4).

On a Raspberry Pi the nodes are added with a device tree overlay. The two overlays below match the wiring of section 2.2. The boot configuration further down loads them by the names `smi230-i2c` and `smi230-spi`, each with the parameters `smi230acc` and `smi230gyro`.

**I2C overlay (`smi230-i2c-overlay.dts`):**

```dts
/dts-v1/;
/plugin/;

/ {
    compatible = "brcm,bcm2835";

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

    __overrides__ {
        smi230acc = <0>,"+0";
        smi230gyro = <0>,"+1";
    };
};
```

**SPI overlay (`smi230-spi-overlay.dts`):**

```dts
/dts-v1/;
/plugin/;

/ {
    compatible = "brcm,bcm2835";

    fragment@0 {
        target = <&spidev0>;
        __dormant__ {
            status = "disabled";
        };
    };

    fragment@1 {
        target = <&spidev1>;
        __dormant__ {
            status = "disabled";
        };
    };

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

    __overrides__ {
        smi230acc = <0>,"=0=2";
        smi230gyro = <0>,"=1=3";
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
        Select ACC interrupt ouput pin (use int2 as interrupt ouput)  --->
        Select GYRO interrupt ouput pin (use int4 as source)  --->
        Interrupt Features (deactivate interrupt features)  --->
```

SPI and I2C are mutually exclusive. The interrupt pin selections must match the wiring: the accelerometer interrupt on INT1 or INT2, the gyroscope interrupt on INT3 or INT4 (see section 2.2).

Build:

```bash
make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs
```

> **Note:** The build process takes quite long the first time. The `-j$(nproc)` option enables parallel build using all available processor cores.

Compile the overlay of the interface in use into the overlay directory of the kernel build, so that the installation step below copies it to the SD card (here the SPI overlay, saved next to the `linux` directory):

```bash
dtc -W no-unit_address_vs_reg -I dts -O dtb -o arch/arm64/boot/dts/overlays/smi230-spi.dtbo ../smi230-spi-overlay.dts
```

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

Open `config.txt` in the boot partition and add the entries of the interface in use. Enable only that interface and remove or switch off entries that enable the other one: with `dtparam=spi=on` still present, the I2C lines of the test board stay low and every I2C transfer times out.

**SPI:**
```
dtparam=spi=on
dtparam=i2c_arm=off
dtoverlay=smi230-spi,smi230acc
dtoverlay=smi230-spi,smi230gyro
```

**I2C:**
```
dtparam=i2c_arm=on,i2c_arm_baudrate=400000
dtparam=spi=off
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

> **Note:** Loading the driver resets the gyroscope, and in builds with interrupt features or data synchronization also the accelerometer. Sensor settings from before the driver was loaded, such as the gyroscope range, are not kept.

### 4.2 Accelerometer — Command Line Usage

> **Note:** To change sensor settings, root access is required. Use `sudo su` to switch to root. For the following examples we use accelerometer at `iio:device0`. Check the device number by reading `cat /sys/bus/iio/devices/iio:device0/name`.

Both sensors are in suspend mode after the driver has been loaded. Enable a sensor before reading its data.

**Enable / disable the sensor (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_en
0
cat /sys/bus/iio/devices/iio:device0/in_accel_en_available
0 1
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
```

Values: `0` (suspend), `1` (normal). The legacy attribute `pwr` shows and accepts `normal` and `suspend`.

**Read raw sensor data (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_x_raw
87
cat /sys/bus/iio/devices/iio:device0/in_accel_y_raw
cat /sys/bus/iio/devices/iio:device0/in_accel_z_raw
```

**Temperature (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_temp_raw
28
cat /sys/bus/iio/devices/iio:device0/in_temp_scale
125.000000
cat /sys/bus/iio/devices/iio:device0/in_temp_offset
184
```

Temperature in m°C = (`in_temp_raw` + `in_temp_offset`) × `in_temp_scale`. In the example (28 + 184) × 125 = 26500 m°C = 26.5 °C. Reading `in_temp_raw` fails with `ENODATA` while the sensor reports an invalid temperature.

**Set measurement range via scale (IIO standard):**

The measurement range is controlled through the standard `in_accel_scale` attribute. The scale is the sensitivity in (m/s²)/LSB, as the IIO ABI requires acceleration in m/s².

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_scale
0.001197101
cat /sys/bus/iio/devices/iio:device0/in_accel_scale_available
0.000598550 0.001197101 0.002394202 0.004788403
echo 0.002394202 > /sys/bus/iio/devices/iio:device0/in_accel_scale
```

Scale to range mapping:

| Scale ((m/s²)/LSB) | Range |
|---|---|
| 0.000598550 | ±2g |
| 0.001197101 | ±4g (default) |
| 0.002394202 | ±8g |
| 0.004788403 | ±16g |

Physical value = `in_accel_x_raw` × `in_accel_scale` (in m/s²). The legacy attribute `range` shows and accepts `2g`, `4g`, `8g` and `16g`.

**Set output data rate (IIO standard, not available in data-sync builds):**

```bash
cat /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency
100.000000000
cat /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency_available
12.500000000 25.000000000 50.000000000 100.000000000 200.000000000 400.000000000 800.000000000 1600.000000000
echo 200 > /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency
```

The default is 100 Hz. The rate cannot be changed while the buffer is enabled (`EBUSY`). The legacy attribute `odr` shows and accepts `12.5Hz` to `1600Hz`.

**Bandwidth filter (device-specific, not available in data-sync builds):**

```bash
cat /sys/bus/iio/devices/iio:device0/bw
normal
echo osr2 > /sys/bus/iio/devices/iio:device0/bw
```

Values: `normal` (default), `osr2` (oversampling 2x), `osr4` (oversampling 4x)

**Self-test (device-specific):**

```bash
cat /sys/bus/iio/devices/iio:device0/self_test
not_run
echo 1 > /sys/bus/iio/devices/iio:device0/self_test
cat /sys/bus/iio/devices/iio:device0/self_test
passed
```

Writing `1` runs the self test and returns when it is complete, after about 0.3 s. Reading returns the result of the last completed test, `not_run`, `passed` or `failed`, without accessing the sensor. The write succeeds when the test completed, whether it passed or failed. It fails with `EBUSY` while the accelerometer is suspended or its buffer is enabled, with `EINVAL` for any value other than `1`, and with the bus error if the test could not complete; the stored result then stays as it was.

The self test follows the procedure of the SMI230 TCD: it switches to 16 g and 1600 Hz, applies the positive and the negative self-test signal and restores the previous range and ODR afterwards, also after an error. Range, ODR, bandwidth and power mode cannot be changed while it runs; writes and reads of these attributes wait for it, so a read returns the configured value, not the temporary one. The self-test signal deflects the sensing element, so the firmware feature interrupts (section 5) are switched off from the start of the test until 60 ms after it, and events detected in this time are discarded. Move the sensor as little as possible during the test; a movement can make it fail.

The FIFO watermark and the polling timer are described in section 4.4.

### 4.3 Gyroscope — Command Line Usage

> **Note:** For the following examples we use gyroscope at `iio:device1`. Check the device number by reading `cat /sys/bus/iio/devices/iio:device1/name`.

**Enable / disable the sensor (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_en
0
cat /sys/bus/iio/devices/iio:device1/in_anglvel_en_available
0 1 2
echo 1 > /sys/bus/iio/devices/iio:device1/in_anglvel_en
```

Values: `0` (suspend), `1` (normal), `2` (deep suspend). The legacy attribute `pwr` shows and accepts `normal`, `suspend` and `deep_suspend`.

> **Note:** In deep suspend the gyroscope loses its configuration registers (see the SMI230 TCD). The driver saves range, bandwidth/ODR, FIFO and interrupt settings when entering deep suspend and restores them with read-back on the next wake into normal mode, which takes 200 ms instead of 60 ms. Suspend and deep suspend are switched through normal mode. A gyroscope in deep suspend stays there during system sleep. The power mode is reported from the driver state, because the sensor reads back normal mode while in deep suspend. If a restore fails, the wake returns an error and the next request for normal mode retries it. Until the restore succeeds, the gyroscope delivers no samples. Settings changed while the configuration is saved (range, ODR, FIFO watermark, enabling or disabling the buffer) are kept with it and applied on the wake.

> **Note:** After a wake into normal mode the gyroscope needs time to start up and its digital filter needs to settle. The driver blocks for the 60 ms start-up time and then drops buffered samples for a further 150 ms (`SMI230_GYRO_SETTLING_DISCARD_MS`). The same window starts whenever the `smi230gyro` buffer is enabled. It is a wall-clock window, not a number of samples, so it behaves the same for all buffer modes and output data rates; at low rates it may drop no sample at all. Samples are dropped by the time they are delivered: FIFO samples read after the window are published even if they were acquired during it. Direct reads of `in_anglvel_*_raw` are not filtered; wait about 200 ms after enabling before relying on them.

**Read raw sensor data (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_x_raw
cat /sys/bus/iio/devices/iio:device1/in_anglvel_y_raw
cat /sys/bus/iio/devices/iio:device1/in_anglvel_z_raw
```

**Set measurement range via scale (IIO standard):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_scale
0.001065264
cat /sys/bus/iio/devices/iio:device1/in_anglvel_scale_available
0.000066579 0.000133158 0.000266316 0.000532632 0.001065264
echo 0.000266316 > /sys/bus/iio/devices/iio:device1/in_anglvel_scale
```

Scale to range mapping:

| Scale ((rad/s)/LSB) | Range |
|---|---|
| 0.000066579 | ±125 dps |
| 0.000133158 | ±250 dps |
| 0.000266316 | ±500 dps |
| 0.000532632 | ±1000 dps |
| 0.001065264 | ±2000 dps (default) |

Physical value = `in_anglvel_x_raw` × `in_anglvel_scale` (in rad/s). The legacy attribute `range` shows and accepts `125DPS`, `250DPS`, `500DPS`, `1000DPS` and `2000DPS`.

**Set output data rate (IIO standard, not available in data-sync builds):**

```bash
cat /sys/bus/iio/devices/iio:device1/in_anglvel_sampling_frequency
100
cat /sys/bus/iio/devices/iio:device1/in_anglvel_sampling_frequency_available
100 200 400 1000 2000 2001 101 201
echo 1000 > /sys/bus/iio/devices/iio:device1/in_anglvel_sampling_frequency
```

The gyroscope output data rate always comes with a filter bandwidth. The values `101`, `201` and `2001` select the wider filter of the same output data rate; the sensor still samples at 100, 200 or 2000 Hz. The rate cannot be changed while the buffer is enabled (`EBUSY`).

| Value | Output data rate | Filter bandwidth | `bw_odr` |
|---|---|---|---|
| 100 | 100 Hz | 12 Hz | `bw12_odr100` (default) |
| 101 | 100 Hz | 32 Hz | `bw32_odr100` |
| 200 | 200 Hz | 23 Hz | `bw23_odr200` |
| 201 | 200 Hz | 64 Hz | `bw64_odr200` |
| 400 | 400 Hz | 47 Hz | `bw47_odr400` |
| 1000 | 1000 Hz | 116 Hz | `bw116_odr1000` |
| 2000 | 2000 Hz | 230 Hz | `bw230_odr2000` |
| 2001 | 2000 Hz | 523 Hz | `bw523_odr2000` |

**Bandwidth/ODR combined control (device-specific, not available in data-sync builds):**

The legacy attribute `bw_odr` selects the same combinations by name:

```bash
cat /sys/bus/iio/devices/iio:device1/bw_odr
bw12_odr100
echo bw116_odr1000 > /sys/bus/iio/devices/iio:device1/bw_odr
```

**Self-test (device-specific):**

```bash
echo 1 > /sys/bus/iio/devices/iio:device1/self_test
cat /sys/bus/iio/devices/iio:device1/self_test
passed
```

The gyroscope runs its built-in self test (BIST), which checks the drive and sense circuits without moving the sensing element, so a movement does not affect the result. The attribute works as for the accelerometer: writing `1` runs the test (less than 0.1 s), reading returns `not_run`, `passed` or `failed`. The write fails with `EBUSY` while the gyroscope is not in normal mode or its buffer is enabled, and with `ETIMEDOUT` if the sensor does not report a result within 150 ms.

The FIFO watermark and the polling timer are described in section 4.4.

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

#### Buffer Modes

Each device can fill its IIO buffer in one of three ways:

| Mode | How to select | Needs the interrupt | Sample timestamp |
|---|---|---|---|
| Data ready | Keep the device trigger (`smi230acc-trigger` or `smi230gyro-trigger`), e.g. `iio_generic_buffer` without `-g` | yes | time of the data-ready interrupt |
| Polling timer | Device trigger as above, plus `timer_enable` set to `1` | no | time of the timer tick |
| Hardware FIFO | Clear the trigger (`echo "" > trigger/current_trigger`), then read without a trigger, e.g. `iio_generic_buffer -g` | yes | estimated, see below |

`iio_generic_buffer -g` only skips assigning a trigger. The driver assigns its device trigger when it is loaded, so without clearing `current_trigger` first, `-g` still captures in data-ready mode. Without an interrupt, enabling the buffer in hardware FIFO mode fails with `EOPNOTSUPP`. In data-sync builds `smi230acc` rejects the polling timer (`EOPNOTSUPP`).

The assigned device triggers also keep the module in use. Before unloading the driver with `rmmod smi230`, clear `trigger/current_trigger` of both devices as shown above; otherwise `rmmod` reports that the module is in use.

**Polling timer (device-specific):**

```bash
echo 10000000 > /sys/bus/iio/devices/iio:device0/timer_period
echo 1 > /sys/bus/iio/devices/iio:device0/timer_enable
```

The period is in nanoseconds; the default is 10000000 (10 ms). Values below 500000 (500 µs, the period of the fastest output data rate) are rejected with `EINVAL`. The timer reads the data registers once per period, independent of the sensor output data rate.

**FIFO watermark:**

The interrupt is raised when the hardware FIFO holds the watermark number of samples. Set it through the standard buffer attributes (in samples). The watermark must be between 1 and the buffer length, which is 2 by default, so set the length first:

```bash
echo 256 > /sys/bus/iio/devices/iio:device0/buffer0/length
echo 50 > /sys/bus/iio/devices/iio:device0/buffer0/watermark
```

The IIO core passes the buffer watermark (default 1) to the sensor when the buffer is enabled. The sensor watermark is limited to 98 samples; larger values are halved until they fit. `buffer0/hwfifo_watermark` shows the value currently set in the sensor, so it shows the new watermark only after the buffer has been enabled. The legacy attribute `fifo_wm_frame` (1 to 98) writes the sensor directly, but enabling the buffer overwrites it with the buffer watermark. `buffer0/hwfifo_enabled` shows whether the hardware FIFO is in use, and `buffer0/hwfifo_fill_level` shows its current fill level in samples.

On each watermark or FIFO-full interrupt, the driver reads every complete sample that is in the FIFO. If the FIFO is still at the watermark after two reads, the driver continues in a work item instead of waiting for the next interrupt.

A read that finds fewer samples in the software buffer than requested moves the samples already in the hardware FIFO to the buffer (`hwfifo_flush_to_buffer`), e.g. the non-blocking read of an Android flush. A blocking `read()` or `poll()` still waits for the buffer watermark. Such a read takes every sample out of the FIFO, also if it asks for fewer, and time stamps them as an interrupt does.

The driver gives up a sample only when the software buffer has taken it. If an interrupt or a read delivers more samples than the software buffer has room for, e.g. with `buffer0/length` below the sensor watermark, the samples that do not fit stay in the driver. They are moved, in order and with their original time stamps, as the application reads; the driver tries again every 10 ms. The hardware FIFO is not read until they are moved, and its interrupt is paused meanwhile, so that a level-triggered interrupt does not fire continuously. An application that reads too slowly therefore loses samples only when the hardware FIFO overflows.

The sensor does not provide a time stamp per FIFO sample, so the driver estimates them. The newest sample of each FIFO read gets the time at which the fill level was read; the earlier samples are spaced backwards by the nominal output data rate (for the gyroscope values `101`, `201` and `2001` that is 100, 200 and 2000 Hz). Time stamps never go backwards: if an estimate would overlap the previous samples, the batch is spread evenly up to the read time. The FIFO stops storing when it is full; after such an overflow the stored samples continue the previous timeline and the next samples start after the gap.

**Time stamps:**

Both devices use `CLOCK_BOOTTIME` by default, so accelerometer and gyroscope time stamps can be compared directly. The clock can be changed through `current_timestamp_clock`.

#### ACC Example: Read Sensor Data

> **Note:** Run `iio_generic_buffer` as root. Use the device name to select the sensor.

```bash
root@raspberrypi:~# ./iio_generic_buffer -n smi230acc -c -1 -a
iio device number being used is 0
iio trigger number being used is 0
Enabling all channels
Enabling: in_accel_y_en
Enabling: in_temp_en
Enabling: in_accel_x_en
Enabling: in_timestamp_en
Enabling: in_accel_z_en
/sys/bus/iio/devices/iio:device0 smi230acc-trigger
0.104148 0.005986 9.616312 26500.000000 352187654321
0.105345 0.003591 9.607933 26500.000000 352197654109
0.102951 0.015562 9.600750 26500.000000 352207654477
0.106542 -0.004788 9.609130 26500.000000 352217653982
[accX accY accZ temperature timestamp]
```

`iio_generic_buffer` prints (raw + offset) × scale: acceleration in m/s² (here at the default ±4g range) and temperature in m°C, so 26500 means 26.5 °C. The time stamp is `CLOCK_BOOTTIME` in nanoseconds. The binary samples in the IIO buffer itself are raw counts.

For the hardware FIFO, clear the trigger and set the watermark before starting the capture with `-g`, and restore the device trigger afterwards for data-ready mode:

```bash
root@raspberrypi:~# cd /sys/bus/iio/devices/iio:device0
root@raspberrypi:/sys/bus/iio/devices/iio:device0# echo "" > trigger/current_trigger
root@raspberrypi:/sys/bus/iio/devices/iio:device0# echo 256 > buffer0/length
root@raspberrypi:/sys/bus/iio/devices/iio:device0# echo 50 > buffer0/watermark
root@raspberrypi:/sys/bus/iio/devices/iio:device0# cd
root@raspberrypi:~# ./iio_generic_buffer -n smi230acc -g -l 256 -c -1 -a
root@raspberrypi:~# echo smi230acc-trigger > /sys/bus/iio/devices/iio:device0/trigger/current_trigger
```

The `-w` option of `iio_generic_buffer` sets a delay between reads in microseconds, not the watermark.

> **Hint:** Check the device number of smi230acc by reading `name` from the device folder:
>
> ```bash
> cat /sys/bus/iio/devices/iio:device0/name
> smi230acc
> ```

#### System Suspend and Resume

System suspend stops the polling timer, interrupt handling and FIFO work before suspending the sensors. On resume, the driver restores each sensor's previous power mode; a gyroscope already in deep suspend stays there. It flushes an active hardware FIFO so samples acquired before suspend are not assigned post-resume timestamps, then restarts sample delivery.

If resume fails, sample delivery stays stopped. The next successful suspend/resume cycle retries the restore. Polling timer settings written while delivery is paused are kept and take effect after a successful resume.

### 4.5 Register Access for Debugging

Both devices support the IIO debugfs register access. It needs a kernel with `CONFIG_DEBUG_FS` and root access. The directory has the same name as the IIO device:

```bash
mount -t debugfs none /sys/kernel/debug          # if debugfs is not mounted yet
cd /sys/kernel/debug/iio/iio:device0
echo 0x40 > direct_reg_access                    # select register 0x40
cat direct_reg_access
0xA8
echo 0x41 0x01 > direct_reg_access               # write 0x01 to register 0x41
```

The access reads and writes the sensor directly. The driver does not notice a write, so its attributes may then show a different value than the sensor uses; write registers for experiments only.

The legacy attribute `reg_dump` prints all registers of the device to the kernel log (`dmesg`).

## 5. SMI230 Firmware Features

The firmware features use IIO events to signal the user-space application that a sensor event occurred (e.g. acceleration value over threshold). To use these features, select `activate interrupt features` under `Interrupt Features` in the kernel configuration (`menuconfig`). The feature interrupts are routed to the accelerometer pin selected for the accelerometer interrupt (`ACC_INT`): INT2 by default, INT1 if selected, and always INT2 in a data-sync build. Without an `ACC_INT` interrupt, enabling an event fails with `EOPNOTSUPP`; disabling is always possible.

To read events from user space, use the `iio_event_monitor` tool built from the kernel source tree (see section 4.4).

```bash
cd linux/tools
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- iio
```

Upload `iio_event_monitor` to the board.

> **Note:** The IIO event types defined by the Linux kernel do not directly map to the SMI230 firmware features. The driver maps each feature to the closest existing IIO event type as described below.

This driver version supports any-motion, no-motion, high-g, low-g and orientation. High-g, low-g and orientation keep the sysfs attributes and event codes of driver release v1.2.0.

Threshold (`*_value`), hysteresis (`*_hysteresis`) and duration (`*_period`) are written to the sensor unchanged, so they use the sensor's units rather than the IIO standard units:

| Attribute | Unit | Range |
|---|---|---|
| `roc_rising_value`, `roc_falling_value` | 1/2048 g (≈ 0.49 mg) | 0 to 2047 (0 to 1 g) |
| `roc_rising_period`, `roc_falling_period` | 20 ms | 0 to 8191 (0 to 163.8 s) |
| `thresh_adaptive_rising_value`, `thresh_falling_value` | 1/2048 g | 0 to 32767 (0 to 16 g) |
| `thresh_adaptive_rising_hysteresis`, `thresh_falling_hysteresis` | 1/2048 g | 0 to 4095 (0 to 2 g) |
| `thresh_adaptive_rising_period` | 5 ms | 1 to 4095 (5 ms to 20.5 s) |
| `thresh_falling_period` | 20 ms | 0 to 4095 (0 to 81.9 s) |
| `mag_hysteresis` | 1/2048 g | 0 to 2047 (0 to 1 g) |
| `mag_value`, `mag_period`, `mag_timeout` | see section 5.6 | 0 to 63, 0 to 3, 0 to 3 |

> **Note:** Read and write the event settings only while the accelerometer is enabled (`in_accel_en` is 1). In suspend the sensor does not give access to them: the attributes read invalid values, and a write returns without an error but is lost. Settings made while the accelerometer is enabled are kept across suspend.

Values outside the range are rejected with `EINVAL`. Threshold, hysteresis and duration are shared by the X, Y and Z axes of a feature. A high-g or low-g duration of n means that n + 1 consecutive samples fulfil the condition.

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
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_roc_rising_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Move sensor in the X-axis. Any-motion events will appear:

```
Event: time: 352187654321, type: accel(x|y|z), channel: 0, evtype: roc, direction: rising
Event: time: 352207362120, type: accel(x|y|z), channel: 0, evtype: roc, direction: rising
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
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_roc_falling_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Since the sensor is static, no-motion events come immediately after command execution:

```
Event: time: 352813396539, type: accel(x&y&z), channel: 0, evtype: roc, direction: falling
Event: time: 352833250976, type: accel(x&y&z), channel: 0, evtype: roc, direction: falling
```

### 5.3 Data Synchronization

To achieve data synchronization on SMI230, the new data interrupt signal from the gyroscope needs to be connected to one of the interrupt pins of the accelerometer (which can be configured as input pins). The internal signal processing unit of the accelerometer uses the data-ready signal from the gyroscope to synchronize and interpolate the data, considering the group delay of the sensors. The accelerometer can then notify the host of available data. With this technique, it is possible to achieve synchronized data and provide accelerometer data at an ODR up to 2 kHz. The data synchronization feature supports 100 Hz, 200 Hz, 400 Hz, 1 kHz and 2 kHz data rates. For more details see SMI230 TCD.

> **Note:** The SMI230 interrupt pins INT1 (ACC) and INT3 (GYR) have to be connected externally on the PCB. The GYR new data interrupt needs to be mapped to INT3, while INT1 needs to be configured as an input pin. For a data-ready host notification, the interrupt pin INT2 (ACC) shall be used.

In a data-sync build the driver configures these pins itself: gyroscope data ready on INT3, accelerometer INT1 as input and INT2 as output. The host interrupt `ACC_INT` must therefore be wired to INT2; buffering is not possible without it. A host interrupt for the gyroscope is not needed. Data synchronization supports one SMI230 per system; a second gyroscope fails to probe with `EBUSY`.

> **Note:** A gyroscope that enters suspend or deep suspend while its new data pulse is active holds INT3 high until it wakes. The accelerometer then stops synchronizing: no further synchronized samples arrive until the accelerometer is reset, i.e. until the driver is reloaded or the sensor is power cycled. The driver therefore switches the gyroscope new data interrupt off before the gyroscope leaves normal mode and on again after the wake, so the gyroscope register `INT_CTRL` (0x15) reads 0x00 while the gyroscope is suspended. Do not change the gyroscope power mode in a data-sync build by writing its registers directly.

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

In a data-sync build the synchronized output data rate is set with the device-specific attribute `data_sync_odr` of `smi230acc`. The `in_accel_sampling_frequency`, `bw`, `odr`, `in_anglvel_sampling_frequency` and `bw_odr` attributes are not available, because data synchronization sets the filters and rates of both sensors.

| `data_sync_odr` | Meaning |
|---|---|
| `0Hz` | data synchronization off |
| `100Hz` | 100 Hz (default) |
| `200Hz` | 200 Hz |
| `400Hz` | 400 Hz |
| `1000Hz` | 1 kHz, SPI only |
| `2000Hz` | 2 kHz, SPI only |

Over I2C, `1000Hz` and `2000Hz` are rejected with `EINVAL`, because an I2C transfer takes too long for these rates. The rate cannot be changed while the buffer is enabled (`EBUSY`). Enable the accelerometer before reading or setting `data_sync_odr`: in suspend the attribute reads a text asking to activate the accelerometer, and a write returns without an error but does not change the rate.

The `smi230acc` device additionally has the synchronized gyroscope channels `in_anglvel_x_raw`, `in_anglvel_y_raw`, `in_anglvel_z_raw` and `in_anglvel_scale`. The scale follows the gyroscope range, which is set on the `smi230gyro` device. The accelerometer raw attributes read the synchronized data. Power each sensor on its own device.

> **Hint:** Check the device numbers by reading `name` from the device folders. Below, `iio:device0` is `smi230acc` and `iio:device1` is `smi230gyro`.

Enable both sensors and set the output data rate to 200 Hz:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1 > /sys/bus/iio/devices/iio:device1/in_anglvel_en
cat /sys/bus/iio/devices/iio:device0/data_sync_odr
100Hz
echo 200Hz > /sys/bus/iio/devices/iio:device0/data_sync_odr
```

Read synchronized ACC+GYRO data from the buffer of `smi230acc`. Use the device trigger, i.e. do not pass `-g`; `smi230acc` has no polling timer in data-sync builds:

```bash
./iio_generic_buffer -n smi230acc -c -1 -a
iio device number being used is 0
iio trigger number being used is 0
Enabling all channels
Enabling: in_accel_y_en
Enabling: in_anglvel_z_en
Enabling: in_accel_x_en
Enabling: in_temp_en
Enabling: in_timestamp_en
Enabling: in_anglvel_y_en
Enabling: in_accel_z_en
Enabling: in_anglvel_x_en
/sys/bus/iio/devices/iio:device0 smi230acc-trigger
-0.007183 -0.023942 9.812637 -0.002131 0.003196 -0.002131 26500.000000 352187654321
0.007183 -0.015562 9.828199 -0.001065 0.002131 -0.002131 26500.000000 352192654588
0.008380 -0.009577 9.832988 -0.004261 0.003196 -0.001065 26500.000000 352197654102
[accX accY accZ gyroX gyroY gyroZ temperature timestamp]
```

The sensor announces a synchronized sample with a few short pulses on INT2 before the interrupt itself. Up to 400 Hz the driver waits for the end of these pulses, so a sample is read and time stamped about 0.5 ms after the first pulse.

Synchronized samples arrive only while both sensors are in normal mode and `data_sync_odr` is not `0Hz`. If none arrive although both are set, check the connection between INT1 and INT3.

Acceleration is in m/s², angular rate in rad/s and temperature in m°C. While the gyroscope settles after a wake into normal mode (see section 4.3), the driver drops the whole synchronized sample. Enabling the `smi230acc` buffer does not start a settling window; only waking the gyroscope or enabling the `smi230gyro` buffer does. A gyroscope that has been in normal mode for at least 200 ms has settled.

### 5.4 High-G

The high-g interrupt is triggered if the absolute acceleration of at least one enabled axis exceeds the threshold for the duration, without changing its sign. It is cleared when the absolute acceleration of all enabled axes is at most threshold minus hysteresis, or when the sign changes. An axis parallel to gravity reads ±1 g, so keep threshold minus hysteresis above 1 g. For more details see SMI230 TCD.

**IIO mapping:** event type `thresh_adaptive`, direction `rising` for a positive and `falling` for a negative acceleration. The event modifier names the axes on which the sensor detected high-g, e.g. `x` or `x&z`.

High-g configuration can be found under:

```
/sys/bus/iio/devices/iio:deviceX/events
├── in_accel_x_thresh_adaptive_rising_en    // enable/disable high-g X-axis
├── in_accel_y_thresh_adaptive_rising_en    // enable/disable high-g Y-axis
├── in_accel_z_thresh_adaptive_rising_en    // enable/disable high-g Z-axis
├── thresh_adaptive_rising_hysteresis       // configure high-g hysteresis
├── thresh_adaptive_rising_period           // configure high-g duration
└── thresh_adaptive_rising_value            // configure high-g threshold
```

The feature runs while at least one axis is enabled. Enable high-g on the X-axis with a threshold of 3 g, a hysteresis of 1 g and a duration of 20 ms:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 6144 > /sys/bus/iio/devices/iio:device0/events/thresh_adaptive_rising_value
echo 2048 > /sys/bus/iio/devices/iio:device0/events/thresh_adaptive_rising_hysteresis
echo 4 > /sys/bus/iio/devices/iio:device0/events/thresh_adaptive_rising_period
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_thresh_adaptive_rising_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Shake the sensor along the X-axis. High-g events will appear:

```
Event: time: 412218034567, type: accel(x), channel: 0, evtype: thresh_adaptive, direction: rising
Event: time: 412538912345, type: accel(x), channel: 0, evtype: thresh_adaptive, direction: falling
```

### 5.5 Low-G

The low-g interrupt is triggered if the magnitude of the acceleration, √(x² + y² + z²), is below the threshold and stays below threshold plus hysteresis for the duration. It is useful for free-fall detection. It is cleared when the magnitude reaches threshold plus hysteresis. For more details see SMI230 TCD.

**IIO mapping:** event type `thresh`, direction `falling`, modifier `x^2+y^2+z^2`. There is one enable for all axes, because the sensor compares the magnitude and not each axis.

Low-g configuration can be found under:

```
/sys/bus/iio/devices/iio:deviceX/events
├── thresh_falling_en                       // enable/disable low-g
├── thresh_falling_hysteresis               // configure low-g hysteresis
├── thresh_falling_period                   // configure low-g duration
└── thresh_falling_value                    // configure low-g threshold
```

Enable low-g with a threshold of 0.75 g, a hysteresis of 0.125 g and a duration of 40 ms:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1536 > /sys/bus/iio/devices/iio:device0/events/thresh_falling_value
echo 256 > /sys/bus/iio/devices/iio:device0/events/thresh_falling_hysteresis
echo 2 > /sys/bus/iio/devices/iio:device0/events/thresh_falling_period
echo 1 > /sys/bus/iio/devices/iio:device0/events/thresh_falling_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Let the sensor fall a short distance onto a soft surface. Low-g events will appear:

```
Event: time: 498812345678, type: accel(x^2+y^2+z^2), channel: 0, evtype: thresh, direction: falling
```

### 5.6 Orientation

Orientation detection reports the orientation of the sensor relative to gravity: portrait upright, portrait upside down, landscape left or landscape right, and optionally face up or face down. An event is generated when the orientation changes. For the angles, modes and blocking conditions see SMI230 TCD.

**IIO mapping:** the IIO event types do not describe orientations, so the driver uses unmodified `accel` events as follows:

| Orientation | Event type | Direction |
|---|---|---|
| portrait upright | `mag` | `rising` |
| portrait upside down | `mag` | `falling` |
| landscape left | `mag` | `either` |
| landscape right | `mag` | none (no direction printed) |
| face up | `change` | `rising` |
| face down | `change` | `falling` |

Orientation configuration can be found under:

```
/sys/bus/iio/devices/iio:deviceX/events
├── mag_en                                  // enable/disable orientation
├── change_rising_en                        // enable/disable face up/down detection
├── mag_hysteresis                          // configure hysteresis
├── mag_period                              // configure orientation mode
├── mag_timeout                             // configure blocking mode
└── mag_value                               // configure blocking angle
```

| Attribute | Meaning |
|---|---|
| `mag_value` | Blocking angle: no orientation event while the tilt angle θ between the z-axis and gravity is below arctan(√value / 8). The default 40 is 38°. |
| `mag_hysteresis` | Hysteresis in 1/2048 g. The default 128 is 0.0625 g. |
| `mag_period` | Mode: 0 or 3 symmetrical (switching at 45°), 1 high-asymmetrical, 2 low-asymmetrical. |
| `mag_timeout` | Blocking: 0 none; 1 theta blocking or any axis above 1.5 g; 2 as 1 or slope above 0.2 g; 3 (default) as 1 or slope above 0.4 g, and the orientation must be stable for 100 ms. |

Each orientation event is followed by the current portrait/landscape state. With `change_rising_en` set, a face up or face down event is sent before it. With `change_rising_en` cleared, the sensor ignores face up/down changes and the driver reports no face state, because the sensor's face up/down output is not valid then.

Enable orientation with face up/down detection:

```bash
sudo su
echo 1 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1 > /sys/bus/iio/devices/iio:device0/events/change_rising_en
echo 1 > /sys/bus/iio/devices/iio:device0/events/mag_en
./iio_event_monitor smi230acc
Found IIO device with name smi230acc with device number 0
```

Turn the sensor from portrait upright to landscape left:

```
Event: time: 512934871234, type: accel, channel: 0, evtype: change, direction: rising
Event: time: 512934871234, type: accel, channel: 0, evtype: mag, direction: either
```
