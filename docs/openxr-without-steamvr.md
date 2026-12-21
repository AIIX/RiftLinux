<!--
SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
SPDX-License-Identifier: CC-BY-4.0
-->
<!-- description: Play on the Oculus Rift CV1 without SteamVR: Rift Home, SteamVR games through xrizer, OpenXR apps, starting Rift Home when the headset is put on, riftlinux-run, WayVR, WebXR. -->

# Without SteamVR: Rift Home, SteamVR games and OpenXR apps

RiftLinux runs with SteamVR or without it. Its own OpenXR runtime drives the Rift CV1 directly, with the same
tracking, the same picture (Auto-HDR, motion smoothing, panel uniformity) and the same [Rift tab](rift-tab.md) on the
right Oculus button. It comes with every package.

## Two ways to play

| | With SteamVR | With RiftLinux's runtime |
| --- | --- | --- |
| Starts when you put the headset on | Yes (the default) | Rift Home, with one setting (below) |
| Home in the headset | SteamVR Home | [Rift Home](https://github.com/AIIX/RiftHome): your Linux apps and flat Steam and Proton games as windows, HDR video, 3D films, 2D to 3D |
| SteamVR games | Yes | Yes, through xrizer |
| OpenXR apps | Yes | Yes |

One of them uses the headset at a time. Starting SteamVR by hand while Rift Home runs hands the headset to SteamVR.

## Start Rift Home when you put the headset on

```bash
riftlinux-setup autostart target rift-home
```

Or in Rift Home's Settings, page **Power**: **Start Rift Home when you put on the headset**. Putting the headset on,
or picking it up, then starts Rift Home. While SteamVR is running, SteamVR keeps the headset.

`riftlinux-setup autostart target steamvr` goes back to SteamVR, `riftlinux-setup autostart target status` shows which
one starts. `riftlinux-setup autostart target app "<command>"` starts any other application on RiftLinux's runtime.

## SteamVR games without SteamVR (xrizer)

[xrizer](https://github.com/Supreeeme/xrizer) runs SteamVR (OpenVR) games on an OpenXR runtime. With it, your SteamVR
games, Windows ones through Proton included, run on RiftLinux's runtime.

**1. Install xrizer.** Arch, CachyOS, EndeavourOS, Manjaro: the AUR package `xrizer-git` (or `xrizer`); it installs
to `/opt/xrizer`. Other distributions: build it from its repository, put its `vrclient.so` in
`/opt/xrizer/bin/linux64/`, and save this as `/opt/xrizer/openvrpaths.vrpath`:

```json
{"jsonid": "vrpathreg", "runtime": ["/opt/xrizer"], "version": 1}
```

**2a. From Rift Home.** Start the game from Rift Home's app list: Steam, or a launcher such as Faugus (umu and
Proton). Rift Home runs Proton VR games through xrizer, found as below (`riftlinux-setup xrizer status` says
which); its log says *Proton VR games through xrizer*.

**2b. From Steam, with RiftLinux's runtime alone.** In Steam, open the game's **Properties**, and set its **Launch
options** to:

```
riftlinux-run --xrizer %command%
```

Then press **Play** with SteamVR closed. `riftlinux-run` starts RiftLinux's runtime for the game, runs it through xrizer,
and stops the runtime when the game ends. Only this game uses xrizer; every other game keeps using SteamVR.

xrizer is found by itself: in `/opt/xrizer`, `/usr/lib/xrizer`, `/usr/lib64/xrizer`, `/usr/local/lib/xrizer`,
`/usr/share/xrizer`, `~/.local/share/xrizer`, Nix's profiles and the other usual library folders, or the folder in
`VR_OVERRIDE` or `~/.config/openvr/openvrpaths.vrpath`.
Anywhere else: `riftlinux-setup xrizer <folder>` (its `bin/linux64` folder or `vrclient.so` also do);
`riftlinux-setup xrizer status` says which one is used.

Proton games need xrizer even when they speak OpenXR themselves: Proton turns its OpenXR bridge on only after its
OpenVR start succeeds.

## OpenXR apps

**From the file manager:** right-click a program, an AppImage, a script or a `.desktop` launcher:

- **KDE Plasma (Dolphin):** **Run with the Rift**.
- **GNOME (Files):** **Open With**, **RiftLinux Runtime**.

The runtime starts for the app and stops again when the app ends (or, if apps started after it are still running,
once the last of them ends).

**From a terminal:**

```bash
riftlinux-run <program> [its arguments]
```

`riftlinux-run` starts the runtime if it is not running, runs the program on it, and stops the runtime afterwards if
it started it, once no other application uses it. If the runtime can't start, it says why (for example, that SteamVR
is running). It also works from an SSH login: it uses the desktop session of the computer it runs on.

**Keep the runtime running:** start **RiftLinux Runtime** from the app menu (a notification says it runs; right-click
it in the menu: **Stop RiftLinux Runtime**), or run `riftlinux-runtime` in a terminal (Enter stops it;
`riftlinux-runtime --status`, `riftlinux-runtime --stop`). While it runs, start OpenXR applications with:

```bash
XR_RUNTIME_JSON=/usr/lib/riftlinux/native/openxr_riftlinux.json <program>
```

The runtime writes its log to `~/.cache/riftlinux/runtime.log`.

## In the headset

- **Right Oculus button:** the Rift tab, as in SteamVR, drawn above every application.
- **Close the application** (Rift tab, *Settings* page, *Application*): asks the application to quit the OpenXR way,
  and ends it if it does not.
- **Measure the sensors manually**, notices, floor and height, sound and microphone: as in SteamVR.
- When you put the headset on, the view is recentred on you. When you take it off, the picture goes black, and after
  a while black the display switches off; on Wayland the desktop then gets the display back, and the runtime takes it
  again when you put the headset on.
- When the runtime stops, the headset is switched off completely: display, headphones and tracking LEDs.

## WayVR, your desktop in VR

[WayVR](https://github.com/wayvr-org/wayvr) shows your desktop's windows in VR:

```bash
riftlinux-run ~/Downloads/WayVR-x86_64.AppImage --openxr --show
```

`--openxr` makes WayVR use RiftLinux's runtime. Put the headset on before you start it, so its panels open in front of
you. To leave, use **Close the application** in the Rift tab.

## WebXR in Chromium

Chromium 157 and later run WebXR through OpenXR on Linux, so WebXR pages use the Rift through RiftLinux's runtime.
Keep the runtime running (see above), then:

1. Let Chromium's Flatpak reach the runtime (once):

   ```bash
   flatpak override --user org.chromium.Chromium --filesystem=host-os:ro --filesystem=xdg-run/monado_comp_ipc \
       --env=XR_RUNTIME_JSON=/run/host/usr/lib/riftlinux/native/openxr_riftlinux_flatpak.json
   ```

   `host-os:ro` lets the sandbox read the system's `/usr`, where the runtime's library is; `xdg-run/monado_comp_ipc`
   is the runtime's socket. To undo it: `flatpak override --user org.chromium.Chromium --nofilesystem=host-os
   --nofilesystem=xdg-run/monado_comp_ipc --unset-env=XR_RUNTIME_JSON`.

2. Start Chromium with OpenXR switched on:

   ```bash
   flatpak run org.chromium.Chromium --enable-features=OpenXR,WebXRIncubations --force-webxr-runtime=openxr
   ```

With NVIDIA's driver, add `--disable-seccomp-filter-sandbox` and a profile of its own
(`--user-data-dir=<a folder of its own>`): Chromium's XR process sandbox otherwise stops a call NVIDIA's driver makes.
Use that profile for WebXR only.

A Chromium that is not a Flatpak works the same way without step 1, with
`XR_RUNTIME_JSON=/usr/lib/riftlinux/native/openxr_riftlinux_fullpath.json`. RiftLinux's runtime turns Chromium's
pictures the right way up for the CV1's view, so nothing squeezes or stretches as you look up and down.

## For developers

- Runtime manifest: `/usr/lib/riftlinux/native/openxr_riftlinux.json` (beside it `openxr_riftlinux_fullpath.json` and
  `openxr_riftlinux_flatpak.json`, naming the library by its full path, the second as seen from a container);
  service: `/usr/lib/riftlinux/native/monado-service`.
- Interaction profile for the controllers: Oculus Touch (`/interaction_profiles/oculus/touch_controller`).
- HDR layers: the `XR_MNDX_composition_layer_hdr` extension (provisional), described in the README.
- Frosted glass (what is behind a quad or cylinder layer blurred): the `XR_MNDX_composition_layer_backdrop_blur`
  extension (provisional), described in the README; `riftlinux-setup backdrop-blur off` switches it off.
- User presence: `XR_EXT_user_presence` reports when the headset is put on and taken off.
- Several applications at once: the one started last is shown; when it ends, the one shown before it comes back.
  An application that offers switching (a home screen) can list the runtime's applications and bring one to the
  front with `libmonado` (`/usr/lib/riftlinux/native/libmonado.so`, header `monado.h` beside it:
  `mnd_root_update_client_list`, `mnd_root_get_client_name`, `mnd_root_set_client_primary`).
- Screenshots of what the headset shows: `mnd_root_take_screenshot(root, png_path, 0)` in `libmonado` writes one PNG
  of the whole view as seen in the headset (both eyes' views joined, every layer, frosted glass and the HDR mapping
  included, the lens correction left out). `png_path` is absolute and its folder must exist. The call blocks until
  the file is written, so call it from a thread of its own, not the one that renders frames.
- Controllers whose motion sensor is turned or biased against their LEDs are learned and corrected while they are
  used. `mnd_root_calibrate_controller`, `mnd_root_get_controller_calibration` and
  `mnd_root_forget_controller_calibration` stay in `libmonado` for programs built against them and return
  `MND_ERROR_OPERATION_FAILED`; `mnd_root_set_controller_calibration_quiet` does nothing.
- A lens test (a pattern to sharpen the lenses by, as the Oculus software's "Adjust Your Lenses"):
  `mnd_root_set_lens_pattern(root, true)` in `libmonado` has the runtime draw a green cross of one-pixel lines around
  each eye's lens centre, in panel pixels after the lens correction; `false` removes it, and it goes when the
  application that turned it on disconnects. Leave the middle of the view (81 by 81 panel pixels around each lens
  centre) dark for it.
- Building the runtime from source: README, [Build](../README.md#build).
