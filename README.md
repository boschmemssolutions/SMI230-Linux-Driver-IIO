# SMI230 Sensor Linux IIO Driver

## Table of Contents
 - [Introduction](#Intro)
 - [Documentation](#Doc)
 - [License](#License)
 - [Sensor interfaces](#interfaces)
 - [Architecture](#Architecture)

## Introduction <a name=Intro></a>

The SMI230 is a combined triaxial accelerometer (ACC) and triaxial gyroscope (GYR) for non-safety related applications, e.g. for in-dash navigation in the passenger compartment. Within one package, the SMI230 offers the detection of acceleration and angular rate for the x-, y-, and z-axis. The sensor is connected through SPI or I2C.

## Documentation <a name=Doc></a>

See the [Integration Guide](doc/IntegrationGuide.md) for the hardware setup, the kernel integration and the use of the driver.

## License <a name=License></a>

See [LICENSE](drivers/iio/imu/smi230/LICENSE.md) file

## Sensor interfaces <a name=interfaces></a>
* I2C
* SPI

## Architecture <a name=Architecture></a>

```
                  User space
              sysfs / /dev/iio:deviceX
                       |
                 IIO subsystem
                  /         \
         smi230acc_core   smi230gyro_core
                  \         /
                     regmap
                       |
                   SPI / I2C
                       |
                 SMI230 hardware
```

The `smi230_spi` or `smi230_i2c` bus glue creates the regmap interfaces and
registers the two sensor cores.
