# Hardware

NUCLEO-L476RG, STM32L476RGT6, 80 MHz. ETH PBL shield rev 1.2; see its supplied
schematics (sheets 3 and 5), Nucleo schematic, MCU datasheet and reference manual.

| Connection | MCU / connector |
| --- | --- |
| IMU SPI2 SCK / MISO / MOSI | PB13 / PB14 / PC3, AF5, mode 3, 1.25 MHz |
| IMU CS / matrix latch | PB12 active low / PB11 |
| Enter | PH0 active low, 30 ms debounce |
| ST-LINK USB serial | USART2 PA2/PA3, usually COM3, 460800 8N1 |
| GNSS TX -> MCU RX | PC11 USART3_RX, CN7 pin 2 (shield label WiFi TX), 115200 |
| GNSS RX | Disconnected/insulated; no GNSS commands sent |
| Module supply / ground | 5 V CN7 pin 18 / GND CN7 pin 20 |
| Compass I2C1 SCL / SDA | PB8 CN10 pin 3 / PB9 CN10 pin 5 |

Module supply and logic levels differ: measured SDA/SCL idle is 3.3 V. Power off
before wiring. Keep the antenna face toward open sky and the module/cable rigidly
mounted away from metal. Repositioning can change magnetic offsets; rotating it
would also require a new axis transform. Current repositioning preserves orientation.

IMU LSM6DSV16BX ID=0x71; accel/gyro 60 Hz, +/-2 g and +/-500 degrees/s,
0.000061 g/count and 0.0175 degrees/s/count. Acceleration registers are Z,Y,X;
the driver reorders them. Compass QMC5883P was identified at I2C 0x2C, ID register
0x00=0x80. It runs at 50 Hz, +/-8 G, 37.5 counts/uT. Setup: suspend/clear control,
0x29=06, CTRL2=08, CTRL1=05. Readback/fresh-data/overflow checks remain.

The matrix is 4 columns x 3 rows. Logical row 0 faces POTI; green bits 0..11 and
red bits 12..23 are reordered for the shift registers. SPI deselects IMU and only
pulses PB11 after a full 24-bit matrix frame. X/Z/O occupy three columns.

Serial: IMU/MAG are raw sensor counts; GNSS/NAV are decoded onboard results.
FUSE carries onboard gyro/compass/fused headings in clockwise millidegrees, plus
bias progress in ms. INT32_MIN means unavailable. NAV contains e7-degree positions,
cm distances and mdeg angles. PROFILE reports one automatic ten-second live
processing measurement per boot; A/B are captured in separate runs. Raw GNSS hex output was removed. The
parser still validates GGA checksums/UTC and skips mixed UBX binary frames.

Sources: [ST IMU](https://www.st.com/resource/en/datasheet/lsm6dsv16bx.pdf),
[QST compass](https://www.qstcorp.com/upload/pdf/202512/13-52-19%20QMC5883P%20Datasheet%20Rev.E.pdf),
[HGLRC module](https://www.hglrc.com/products/m100-5883-gps),
[u-blox protocol](https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf).
