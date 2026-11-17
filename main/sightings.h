/* Signal sightings log (operator request 2026-11-17): every received VTX
 * signal is recorded (frequency, duration with gaps up to 20 s merged, best
 * C/N, standard) and, once no video has been seen for 3 minutes, sent to the
 * operator's server over Wi-Fi.
 *
 * The receiver owns the radio in a PHY state Wi-Fi association cannot use
 * (forced gain, AGC off, MAC TX queues locked, 11p/filter overrides), so the
 * upload runs in a separate boot: the pending list and an upload flag go to
 * NVS, the chip restarts, sightings_upload_boot() joins Wi-Fi, POSTs the
 * list and restarts into the normal receiver. No video is lost: the upload
 * only happens after 3 minutes without any.
 *
 * Bench sessions are not recorded: while a USB host (a laptop) is attached
 * (USB-Serial-JTAG SOF seen), nothing is logged and nothing is sent; on a
 * power bank or charger there is no host.
 *
 * Build-time secrets (main/CMakeLists.txt): ENV_C5_WIFI_SSID/PASS,
 * ENV_C5_WIFI_SSID1/PASS1, ENV_C5_REPORT_URL, ENV_C5_REPORT_TOKEN; without
 * them the log is kept but never uploaded. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Control loop, every iteration. */
void sightings_poll(void);

/* app_main, right after the console: true if this boot was an upload boot
 * (it never returns then; the chip restarts into the receiver). */
void sightings_upload_boot(void);

/* Console J: record/upload while a USB host is attached (testing). */
void sightings_bench_toggle(void);

/* T line. */
void sightings_print(void);
