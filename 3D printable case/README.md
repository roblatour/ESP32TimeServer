# 3D Print models for the ESP32 Time Server project

[ESP32TimeServer](https://github.com/roblatour/ESP32TimeServer) project

Copyright Rob Latour, 2026

## Below you will find some 3D printed models that can be used with this project

The first grouping below consists of models which use the Waveshare ESP32-P4-ETH dev
board combined with the recommended SparkFun GNSS Receiver, with additional
options for the ESP32-P4-ETH's POE module, an LCD screen, and/or a uptime/reset
button.

The second grouping below includes models which are being shared by other users
of this  
project. If you have a model you would like to share, please just open a github
issue and let me know.

## Group 1



### For ESP32-P4-ETH (with or without the POE module) + SparkFun GNSS Receiver builds, including optional LCD and/or uptime/reset button support



### Fusion 360 Source file

The Fusion 360 source code containing the models for all 3D print files
identified below:

`ESP32 Time Server enclosure.f3z`

### 3D Print Files included

The following 3D print files are included for each of the enclosure parts listed
below:

1. .stl file
2. (PRUSA Slicer) .3mf file
3. (PRUSA Slicer) GCode file (using PTEG)

### Case

The case (filename Case) is designed to accommodate the following:

- [Waveshare ESP32-P4-ETH development board (with or without a POE Hat)](https://www.waveshare.com/esp32-p4-eth.htm)

  or

  Olimex ESP32-ETH-POE (Revision B) (discontinued)

- [Sparkfun Max-M10s GPS module](https://www.sparkfun.com/sparkfun-gnss-receiver-breakout-max-m10s-qwiic.html?affiliate_code=dW1O7LlPwh&referring_service=link)

- [an LCD 2004 screen](https://www.aliexpress.com/item/1005006829045609.html)

- [an optional USB C cable connector](https://s.click.aliexpress.com/e/_c4KkaeXv)
  (right angle connector)

- [button](https://s.click.aliexpress.com/e/_c4UbVuTN)

### Backing

The particular case back needed depends on the configuration chosen.

The Backing file naming convention is as follows:

Filename contains: `Back`

Filename contains either: `ESP32-P4-ETH` or `OLIMEX` to indicate which
development board it accommodates.

Filename contains either: USB or NoUSB to indicate if an opening for the USB
connector is included in the print (see note below).

Filename contains PCB to indicate the back is designed to accommodate the PCB.

### Brace

The Olimex enclosure requires the printing of the Brace Olimex file.

The ESP32-P4-ETH enclosure does not require a separate brace file as the brace is
built into the back.

**Notes:**

1. The ESP32-P4-ETH may be powered either by POE or USB-C - BUT MUST NOT BE
   POWERED BY BOTH AT THE SAME TIME.

2. If using the ESP32-P4-ETH with the POE hat the USB cable should be connected
   only when the Ethernet cable is not coming from a POE powering device (such
   as a POE switch or POE injector).

3. The USB-C cable may be used to get console log outputs from the ESP32-P4-ETH
   board, or to flash it. However, flashing may also be achieved via an Over The
   Ethernet update.

4. The Olimex related models above were designed to accommodate the Olimex
   revision B board - newer revisions may not work.

5. The Olimex board also requires the printing of the Olimex brace file.

6. A USB-C cable connector option is not available for the Olimex board
   configuration.

## Group 2 - other user builds using various combinations of hardware

2.1 **For Espressif ESP32-S31 Functional Coreboard-1**
(LCD + Sparkfun GNSS Receiver, optional TF Card Reader)
Solidcraft [source file](./SolidCraft/ESP32TimeServer_S31_Case.sc) 
<https://www.printables.com/model/1911154-esp32-s31-functional-coreboard-1-case-for-esp32tim>


2.2 with thanks to Github and Printables user Duglum:

**Various case designs for use with the ESP32-P4-ETH and
ESP32-P4-WIFI6-ETH dev boards** (with and without the POE options)
(without an LCD or an uptime/Reset button)

<https://www.printables.com/model/1821834-case-for-waveshare-esp32-p4>

2.3 remix of 2.2 above for the ESP32-P4-WIFI6-ETH (only)
  
- taller case to accommodate W2812 RGB LED mount

- added accommodations for a TF Card
  
- added lid with W2812 RGB  LED mount
  
- added solid lid (no W2812 LED mount or slashes)
  
- added compartment for a GT-U16 GNSS receiver
  
- added wall mount holder

<https://www.printables.com/model/1916146-waveshare-esp32-p4-wifi-poe-eth-case-optional-wall>
