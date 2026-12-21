<!--
SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
SPDX-License-Identifier: CC-BY-4.0
-->
<!-- description: User guide for RiftLinux, the Linux driver for the Oculus Rift CV1: install, first start, sensors, Touch controllers, SteamVR, Rift Home and playing without SteamVR, troubleshooting. -->

# RiftLinux user guide: the Oculus Rift CV1 on Linux

RiftLinux is the open-source Linux driver for the **Oculus Rift CV1**: the headset, its Constellation sensors and its
Oculus Touch controllers, with full 6DoF tracking, in **SteamVR** or **without SteamVR** on its own OpenXR runtime
(Rift Home, a VR desktop with your apps and flat games as windows; SteamVR games through xrizer; OpenXR apps). It is a
modified
Monado, specialized for full Rift CV1 support. You install one package; there is no Windows, Oculus app, Meta account,
OpenHMD or Room Setup involved.

This guide explains how to set it up and use it. The [README](../README.md) on the project's front page has the
overview, the comparison with other ways of running a CV1 on Linux, the build instructions and the full settings table.

## Pages

| Page | What it covers |
| --- | --- |
| [Getting started](getting-started.md) | What you need, connecting the Rift, installing the package, the first start, the floor |
| [The Rift tab](rift-tab.md) | The menu on the right Oculus button: every setting, the status page, the performance numbers |
| [Sensors](sensors.md) | Placing the Constellation sensors, measuring them, what happens when one is moved, the blob detector V2 |
| [Touch controllers and pairing](controllers.md) | Pairing without Windows, batteries, buttons, finger poses, haptics |
| [The picture](picture.md) | Direct mode, Auto-HDR, HDR games and video, motion smoothing (ASW-style), panel uniformity, render size and supersampling |
| [Without SteamVR](openxr-without-steamvr.md) | Rift Home, starting it when you put the headset on, SteamVR games through xrizer, OpenXR apps, `riftlinux-run`, WayVR, WebXR |
| [Settings](settings.md) | SteamVR or Rift Home starting when you put the headset on, SteamVR's standby, the wear sensor (face shields, pads), the headset taken off, a settings file broken by hand |
| [Troubleshooting](troubleshooting.md) | A symptom, its cause and the fix; `riftlinux-setup check`; where the logs are |
| [FAQ](faq.md) | Short answers: does the CV1 work on Linux, which driver to use, playing without SteamVR, Wayland, AMD, Proton |

## In one minute

1. Download the package for your distribution from the [Releases page](https://github.com/AIIX/RiftLinux/releases)
   and install it (`sudo apt install ./riftlinux_<version>_amd64.deb`, `sudo pacman -U ...`, `sudo dnf install ...`;
   on Arch also `riftlinux-bin` from the AUR).
2. Restart Steam once, plug in the Rift (HDMI and USB) and the sensors (USB).
3. Put the headset on: SteamVR starts (or Rift Home, with one setting: [Without SteamVR](openxr-without-steamvr.md)).
   Face the sensors and hold still for a few seconds until the measuring notice goes away. Then press the right
   Oculus button, open the Rift tab and press **Set floor** with a controller lying on the floor.

Details for each step: [Getting started](getting-started.md).
