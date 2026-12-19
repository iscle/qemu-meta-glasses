Meta smart glasses (``greatwhite``, ``florian``)
================================================

The ``greatwhite`` machine models the main board of a pair of smart glasses with
a Qualcomm SAR2130P system on a chip. It runs the unmodified firmware from the
first boot stage which can be updated, XBL, up to Android.

The ``florian`` machine is the board of glasses without a display, the Ray-Ban
Meta (Gen 3). See below for what is different. Everything else in this document
is about both.

The mask ROM of the chip (PBL) is not part of any update package. The machine
does what the ROM does before it starts XBL: it loads the segments of the XBL
image, fills in the hand-off structure, and starts the boot processor at the
image's entry point. Every later stage is loaded by the one before it, from the
emulated eMMC: XBL, the security and hypervisor images, the firmware of the
always-on, DDR, and power-management processors, UEFI, the Android boot loader,
and Linux.

Boot options
------------

The machine needs two images: the raw ``xbl`` partition and an image of the
eMMC's user area, with a GPT and the other partitions of the update package::

  $ qemu-system-aarch64 -M greatwhite \
      -accel tcg,thread=multi,tb-size=6144,slowdown=4 -bios xbl.img \
      -drive if=sd,format=raw,file=emmc.img \
      -serial stdio

Android gives up on services which take too long to start, and restarts itself.
The ``slowdown`` property of the accelerator lets the guest's clock run slower
than real time, so that the emulated processors are fast enough for it.

XBL, UEFI, and the boot loader write to the serial port. The production kernel
does not.

The window shows the picture of the display in the glasses, upright as
the wearer sees it, although the panel is on its side. It stays dark until
Android starts its user interface.

Florian
-------

``florian`` is what the firmware calls a family of boards. The machine has the
wiring of the one named "zebra". The firmware reads which board it runs on from
the ``cdt`` partition, so the disk image needs the platform type 0x3b and, for
the production version, the subtype 0x88. It only takes a glasses model for the
Gen 3 if the fifth character of the serial number is one of D, T, V, W, and X.
``fastboot oem set-serial-number`` sets the number.

Compared with ``greatwhite``, the chip has another JTAG ID, the fuses have the
hash of other root certificates and another product ID, and some I2C chips
differ. There is neither a window nor volume buttons, and the microcontroller
sends the gestures of the touch pad to another service. The arrow keys and
``ret`` work with ``sendkey``. The GPU and the display controller are there, as
they are part of the chip, but have nothing to do.

Buttons
-------

In the window, or with ``sendkey`` in the monitor, these keys are the buttons of
the glasses:

- ``wake``: the capture button, which also ends the sleep. Held down, it goes
  through the stages of the companion microcontroller.
- ``volumeup`` and ``volumedown`` (``greatwhite`` only)
- ``power``: the power button. The firmware's Android ignores it.
- ``left``, ``right``, ``up``, ``down``: swipes on the touch pad, to the rear, to
  the front, up, and down
- ``ret``: a tap on the touch pad

Touch pad
---------

The touch pad on the temple takes the pointer of the window: its width is the
length of the pad, with the rear on the left. The left mouse button puts one
finger on it, the right button two, and the middle button the palm of the hand.
Taps, double taps, long presses, swipes, and movements follow the thresholds
of the microcontroller's firmware. The wheel swipes up and down.

Companion microcontroller
-------------------------

The glasses have a second chip, an NXP i.MX RT700, for the battery gauge, the
motion and light sensors, the touch pad, the notification light, and the hinge
and wear detection. It is a model of what the SoC sees over the SPI link: its
boot loader, which Android's updater uses to write the firmware on every first
boot, and the services of its firmware. The firmware itself does not run.

These properties of ``/machine/mcu`` change what it reports, with ``qom-set`` in
the monitor:

- ``battery-level`` (percent), and ``charger`` (whether the cable is in)
- ``temperature`` (degrees Celsius) and ``illuminance`` (lux)
- ``heading``, ``pitch``, and ``roll`` (degrees): where the head turns to. It
  gets there at the speed of a head, which the motion sensors see.
- ``hinge-open`` and ``worn``

For example::

  (qemu) qom-set /machine/mcu battery-level 15
  (qemu) qom-set /machine/mcu heading 90

``spl`` (true by default) is whether the flash holds the microcontroller's
second boot loader. Without it, the chip's ROM starts at the next reset of the
microcontroller, and waits for NXP's serial download protocol over SPI, as for
``blhost``. Android's updater then writes the loader through the ROM, and the
boot loader of the SoC talks to the ROM with ``fastboot oem mcu``.

USB
---

A computer with Android's tools is at the USB cable, as ``/machine/usb-cable``.
It enumerates the glasses, and passes the data of their adb and fastboot
interfaces to character devices, in the protocol of these tools over TCP::

  -chardev socket,id=adb,host=127.0.0.1,port=5600,server=on,wait=off
  -global usb-gadget-host.adb=adb
  -chardev socket,id=fb,host=127.0.0.1,port=5601,server=on,wait=off
  -global usb-gadget-host.fastboot=fb

The tools then connect with ``adb connect 127.0.0.1:5600`` and
``fastboot -s tcp:127.0.0.1:5601``. When the glasses leave the bus, for example
as adbd restarts, the connection is closed, so that adb connects again.

The cable is plugged in from the start if one of these is set. Its property
``connected`` plugs it in and out.

Network
-------

The wireless chip finds one access point: the open network ``QEMU`` on channel 6.
It leads to the network which ``-nic`` selects. The name can be changed with
``-global wcn7850.ssid=NAME``.

With the default, user networking, Android and the apps of the firmware get
access to the Internet once Wi-Fi is connected, and contact the servers of the
manufacturer on their own. ``-nic user,restrict=on`` prevents this.

Bluetooth's radio can be another controller, with the character device of the
``hci`` property of ``wcn7850-bt``. It gets the packets of the Bluetooth stack
in the H4 format, except for Qualcomm's commands for the chip, which the model
still answers. For example, with ``netsimd`` of the Android emulator::

  -chardev socket,id=hci,host=127.0.0.1,port=6402,reconnect-ms=2000
  -global wcn7850-bt.hci=hci

To share a network with the Android emulator as well, a hub can join user
networking and a socket, to which the emulator connects with
``-wifi-socket connect=127.0.0.1:5602`` (and ``-feature -WiFiPacketStream``)::

  -nic hubport,hubid=0
  -netdev user,id=inet,net=10.0.3.0/24
  -netdev hubport,id=hub-inet,hubid=0,netdev=inet
  -netdev socket,id=lan,listen=127.0.0.1:5602
  -netdev hubport,id=hub-lan,hubid=0,netdev=lan

The emulator's own network is 10.0.2.0/24, hence another one here.

Sound
-----

``-audiodev`` with the machine's ``audiodev`` property selects where the sound
goes to and comes from, for example::

  -audiodev coreaudio,id=snd0,timer-period=2500 -M greatwhite,audiodev=snd0

If ``slowdown`` is greater than one, the guest makes sound too slowly for the
host. The machine then collects it and plays it at the right speed once it ends,
or after about 10 seconds. A recording gets the start of what the microphone
picks up. The timers of QEMU's audio backends slow down as well; a shorter
``timer-period`` makes up for it. Not all backends support microphones. With
those which don't, such as ``coreaudio``, the guest records silence.

Secure boot
-----------

The fuses are those of a device for sale: secure boot is on, with Meta's root
certificates, and the boot loader reports "Secure Boot: On". The security
processor checks the signatures and hashes of the images which the boot loader
loads, and TrustZone those of the images which it loads itself, so modified
firmware does not start. ``-global qcom-tme.secure-boot=off`` turns secure boot
off.

Android's boot loader reports a secure device. The key of the eMMC's
replay-protected partition (RPMB) is programmed, and TrustZone keeps the state
of the device there, in the disk image. On a new disk image, TrustZone formats
the partition, and the boot loader creates the state of an unlocked device.
``fastboot oem lock`` locks it, and wipes the user's data. The device then
starts locked, and the boot loader verifies Android (boot state green). The
boot loader has no command to unlock it without a token from Meta.

The keys of the user's data depend on the boot state. Data which Android
encrypted while the device was locked therefore does not open with secure boot
off, and Android restarts again and again: a disk image for that must not have
been locked. The fuse which enables rollback protection is not set.

Supported devices
-----------------

- 4 Cortex-A55, GICv3, the architected timers, the PDC, and CPU power control
- The memory-protection units (XPU, VMIDMT), and the SMMU-500 of the system and
  of the GPU
- TLMM GPIOs, serial engines (GENI) in the UART, I2C, and SPI modes, with their
  DMA engines (GPI)
- SDHCI with command queueing and inline encryption (ICE), and an eMMC
- Cryptography: the crypto engine with its BAM, the random number generator, the
  key manager (HWKM), the key store (PIMEM), and the security processor (TME)
- The always-on processor (AOP, a RISC-V core) and the processor for CPU power
  (CPUCP), and the RPMh resource controllers
- SPMI with the power-management chip PM8150: regulators, the power key, the ADC,
  the clock, and the GPIOs
- USB in the device mode (DWC3) with its PHYs, and a host for it at the cable,
  the temperature sensors, the watchdogs, the mailboxes (IPCC), and shared
  memory with its hardware locks
- The display controller with RGB layers, their blending, and the DSI link
- The Adreno A621 GPU: its power-management core (GMU, a Cortex-M3) runs the
  vendor's firmware. The command processor and the graphics pipeline, with an
  interpreter for the shaders, draw what the vendor's driver asks for.
- The PCIe controller, and the wireless chip (WCN7850) behind it. Its Wi-Fi part
  connects to a network of QEMU. Its Bluetooth part is at a UART.
- The interfaces of the firmware of the audio and compute DSPs: start and stop,
  shared memory with its doorbells and channels (SMP2P, GLINK, QRTR), and
  services. On the audio DSP, these include the graphs of AudioReach, which play,
  mix, convert, and record sound.
- The I2C chips on the board: LED drivers, regulators, the eUSB2 repeater, and
  the display panel
- The companion microcontroller on the first serial engine's SPI bus: its ROM's
  serial download, the link and its boot loader, the battery gauge, the sensors,
  the touch pad, the capture button, and the notification light

Missing devices
---------------

- The camera pipeline and the video codec. The drivers report that the firmware
  of these does not start.
- The code of the audio and compute DSPs (Hexagon). Programs which want to run
  their own code there, for neural networks for example, get an error. Android's
  assistant aborts because of this, and is started again.
- The microcontroller's audio path, the synchronization of the camera with the
  sensors, the wake word, and the charging case.
- USB 3's lanes, and functions of the glasses other than adb and fastboot.
- Compute, geometry, and tessellation shaders of the GPU, and video layers and
  the colour correction of the display controller.

Differences from the hardware
-----------------------------

There is no public documentation for most of the chip. The models follow Linux
drivers and what the firmware itself expects. Values which neither shows are
assumed and marked in the source. The most important differences are:

- Memory protection is configured, but not enforced.
- The TME is a model of its mailbox interface, not a processor with firmware. It
  checks the signatures of the boot images, but not their rollback counters. The
  device secrets and the key wrapping are made up, so it does not open data from a
  real device.
- The command processor of the GPU and the GPI are models of the interface, and
  their firmware does not run.
- The firmware of the wireless chip is loaded, but does not run. The model
  answers in its place. There are no radio waves: no other networks or
  encryption exist, nor Bluetooth devices but those of another controller, and
  the rules for the channels are always those of the United States. Packets do
  not wake the machine.
- The firmware of the DSPs is loaded, but does not run. The model answers in its
  place. For sound, it converts formats and rates, mixes, routes channels, and
  applies volumes. It has no effects, equalizers, noise or echo suppression, or
  compressed formats. The companion microcontroller has the loudspeakers and the
  microphones; how it mixes the channels on the way there is a guess.
- The companion microcontroller is a model of its interface. Its firmware does
  not run, and the firmware the updater writes is dropped. The ROM keeps what is
  written to the flash, but drops files in NXP's encrypted format; its versions,
  and how long it takes for a packet, are assumed. The battery's
  currents, the shapes of the light's animations, and the stages of the capture
  button are assumed.
- Only the GPU loses its state when its power domain is off.
- Requests to the power controllers are accepted, but voltages and bandwidth have
  no effect. The clocks' rates follow the registers, and the temperature sensors
  always report 25 degrees Celsius.
- The emulation is much slower than the hardware. Android's first boot, which
  optimizes the apps, takes a long time.
