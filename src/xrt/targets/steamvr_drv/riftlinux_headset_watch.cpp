// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  RiftLinux's headset watch: putting the Rift on (or picking it up) starts an application on RiftLinux's own
 *         runtime, Rift Home by default, as Steam's watchdog starts SteamVR; for "steamvr": {"start_target": "app"}.
 *
 * The same watch as the SteamVR driver's watchdog (ovrd_watchdog.hpp: the wear sensor, the turn of a pick-up, the
 * settings), run as the user's service (riftlinux-headset-watch.service) so that it needs no Steam. It starts
 * nothing while SteamVR or the runtime uses the headset, and nothing while SteamVR is the start target.
 */

#include "ovrd_watchdog.hpp"

#include <csignal>
#include <unistd.h>

static volatile sig_atomic_t g_quit = 0;

static void
on_signal(int)
{
	g_quit = 1;
}

int
main()
{
	struct sigaction sa = {};
	sa.sa_handler = on_signal;
	sigaction(SIGTERM, &sa, nullptr);
	sigaction(SIGINT, &sa, nullptr);
	sigaction(SIGHUP, &sa, nullptr);

	rl::watchdog::log("RiftLinux headset watch: started");
	rl::watchdog::Watchdog watch;
	watch.set_standalone(true);
	watch.start();
	while (g_quit == 0) {
		pause();
	}
	watch.stop();
	rl::watchdog::log("RiftLinux headset watch: stopped");
	return 0;
}
