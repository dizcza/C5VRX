/* Signal sightings log and its Wi-Fi upload boot, see sightings.h. */
#include "sightings.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "receiver.h"
#include "rf.h"
#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"

#define SIGHT_MAX        24
#define SIGHT_VERSION    1u
#define SIGHT_GAP_US     INT64_C(20000000)    /* gaps up to 20 s belong to one sighting */
#define SIGHT_QUIET_US   INT64_C(180000000)   /* upload after 3 minutes without video */
#define SIGHT_RETRY_US   INT64_C(600000000)   /* each failed upload adds 10 minutes */
#define SIGHT_MAX_TRIES  6u

#if defined(ENV_C5_REPORT_URL) && defined(ENV_C5_REPORT_TOKEN) && defined(ENV_C5_WIFI_SSID) && defined(ENV_C5_WIFI_PASS)
#define SIGHT_UPLOAD 1
#define SIGHT_URL ENV_C5_REPORT_URL
#else
#define SIGHT_UPLOAD 0
#define SIGHT_URL "disabled"
#endif

typedef struct __attribute__((packed)) {
    uint16_t mhz;
    char name[6];
    uint32_t duration_s;
    uint32_t ended_ago_s;    /* at the time the store was written */
    int16_t cn_x10;          /* best C/N seen, -990 unknown */
    uint8_t std;             /* 0 unknown, 1 NTSC, 2 PAL */
    uint8_t reserved;
} sight_t;

typedef struct __attribute__((packed)) {
    uint8_t version, count, upload, tries;
    sight_t e[SIGHT_MAX];
} sight_store_t;

/* RAM list: end times as uptime (negative for sightings of an earlier boot). */
static struct { sight_t s; int64_t end_us; } s_list[SIGHT_MAX];
static unsigned s_count, s_tries, s_dropped_usb;
static bool s_bench_record;   /* console J: record and upload with a laptop attached (testing this feature) */
static bool s_loaded;
static int64_t s_last_end_us, s_boot_us;

static struct {
    bool active;
    uint16_t mhz;
    char name[6];
    int64_t start_us, last_us;
    int16_t cn_x10;
    uint8_t std;
} s_cur;

static sight_store_t s_store;   /* one buffer for every NVS read/write (boot heap is tight) */

static void store_write(bool upload)
{
#define st s_store
    memset(&st, 0, sizeof(st));
    st.version = SIGHT_VERSION;
    st.count = (uint8_t)s_count;
    st.upload = upload;
    st.tries = (uint8_t)s_tries;
    const int64_t now = esp_timer_get_time();
    for (unsigned k = 0; k < s_count; ++k) {
        st.e[k] = s_list[k].s;
        const int64_t ago = (now - s_list[k].end_us) / 1000000;
        st.e[k].ended_ago_s = ago < 0 ? 0u : (uint32_t)ago;
    }
    (void)blob_store("sightings", &st, sizeof(st));
}
#undef st

static void load_once(void)
{
    if (s_loaded) return;
    s_loaded = true;
    s_boot_us = esp_timer_get_time();
    sight_store_t *const p = &s_store;
    if (!blob_load("sightings", p, sizeof(*p)) || p->version != SIGHT_VERSION || p->count > SIGHT_MAX) return;
    const int64_t now = esp_timer_get_time();
    for (unsigned k = 0; k < p->count; ++k) {
        s_list[k].s = p->e[k];
        s_list[k].end_us = now - (int64_t)p->e[k].ended_ago_s * 1000000;
    }
    s_count = p->count;
    s_tries = p->tries;
    if (s_count) printf("SIGHTINGS restored %u pending (upload tries %u)\n", s_count, s_tries);
}

static void close_current(void)
{
    if (!s_cur.active) return;
    s_cur.active = false;
    if (s_count == SIGHT_MAX) {   /* full: the oldest goes */
        memmove(&s_list[0], &s_list[1], sizeof(s_list[0]) * (SIGHT_MAX - 1));
        --s_count;
    }
    sight_t *e = &s_list[s_count].s;
    memset(e, 0, sizeof(*e));
    e->mhz = s_cur.mhz;
    memcpy(e->name, s_cur.name, sizeof(e->name));
    const int64_t d = (s_cur.last_us - s_cur.start_us) / 1000000;
    e->duration_s = d < 1 ? 1u : (uint32_t)d;
    e->cn_x10 = s_cur.cn_x10;
    e->std = s_cur.std;
    s_list[s_count].end_us = s_cur.last_us;
    ++s_count;
    s_tries = 0;   /* a new sighting retries uploads from the start */
    s_last_end_us = s_cur.last_us;
    printf("SIGHTING %s %u MHz %lu s best_cn=%d.%d %s (pending %u)\n", e->name, e->mhz, (unsigned long)e->duration_s,
           e->cn_x10 / 10, (e->cn_x10 < 0 ? -e->cn_x10 : e->cn_x10) % 10,
           e->std == 2 ? "PAL" : e->std == 1 ? "NTSC" : "?", s_count);
    store_write(false);
}

void sightings_poll(void)
{
    load_once();
    const int64_t now = esp_timer_get_time();
    if (!s_bench_record && usb_serial_jtag_is_connected()) {   /* bench: a laptop is attached */
        if (s_cur.active) { s_cur.active = false; ++s_dropped_usb; }
        return;
    }
    const int64_t video_us = s_last_video_us;
    const bool video = video_us && now - video_us < 1000000;
    if (video) {
        const uint16_t mhz = rf_frequency_mhz();
        if (s_cur.active && s_cur.mhz != mhz) close_current();
        if (!s_cur.active) {
            memset(&s_cur, 0, sizeof(s_cur));
            s_cur.active = true;
            s_cur.mhz = mhz;
            snprintf(s_cur.name, sizeof(s_cur.name), "%s", rf_channel()->name);
            s_cur.start_us = video_us;
            s_cur.cn_x10 = -990;
        }
        s_cur.last_us = video_us;
        static int64_t level_at;
        if (now - level_at > 1000000) {
            level_at = now;
            const rx_level_t lv = receiver_level();
            if (lv.valid && lv.above_noise && lv.cn_x10 > s_cur.cn_x10) s_cur.cn_x10 = (int16_t)lv.cn_x10;
            if (s_detected_std_valid) s_cur.std = s_detected_std == VIDEO_STD_PAL ? 2u : 1u;
        }
        return;
    }
    if (s_cur.active && now - s_cur.last_us > SIGHT_GAP_US) close_current();
#if SIGHT_UPLOAD
    if (!s_count || s_cur.active || s_tries >= SIGHT_MAX_TRIES) return;
    int64_t quiet_from = s_last_end_us > s_boot_us ? s_last_end_us : s_boot_us;
    for (unsigned k = 0; k < s_count; ++k)
        if (s_list[k].end_us > quiet_from) quiet_from = s_list[k].end_us;
    /* console J (testing): 20 s instead of 3 minutes */
    const int64_t quiet = s_bench_record ? INT64_C(20000000) : SIGHT_QUIET_US;
    if (now - quiet_from < quiet + (int64_t)s_tries * SIGHT_RETRY_US) return;
    if (s_menu_active || menu_status_active()) return;
    printf("SIGHTINGS upload: %u pending, restarting into the Wi-Fi upload boot\n", s_count);
    store_write(true);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
#endif
}

void sightings_bench_toggle(void)
{
    s_bench_record = !s_bench_record;
    printf("SIGHTINGS bench_record=%u (1: record and upload even with a USB host attached, upload 20 s after the last video; not saved)\n", s_bench_record);
}

void sightings_print(void)
{
    load_once();
    printf("SIGHTINGS pending=%u current=%s%s%u upload=%s tries=%u dropped_usb=%u usb_host=%u bench_record=%u\n", s_count,
           s_cur.active ? s_cur.name : "-", s_cur.active ? "/" : "", s_cur.active ? s_cur.mhz : 0u,
           SIGHT_URL, s_tries, s_dropped_usb,
           (unsigned)usb_serial_jtag_is_connected(), s_bench_record);
}

/* ---- upload boot -------------------------------------------------------- */
#if SIGHT_UPLOAD
#define GOT_IP_BIT BIT0
static EventGroupHandle_t s_events;

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)data;
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) xEventGroupSetBits(s_events, GOT_IP_BIT);
}

static bool join(const char *ssid, const char *pass)
{
    wifi_config_t cfg = {0};
    snprintf((char *)cfg.sta.ssid, sizeof(cfg.sta.ssid), "%s", ssid);
    snprintf((char *)cfg.sta.password, sizeof(cfg.sta.password), "%s", pass);
    cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK) return false;
    xEventGroupClearBits(s_events, GOT_IP_BIT);
    if (esp_wifi_connect() != ESP_OK) return false;
    const bool ok = xEventGroupWaitBits(s_events, GOT_IP_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000)) & GOT_IP_BIT;
    printf("SIGHTINGS wifi %s: %s\n", ssid, ok ? "connected" : "no IP within 15 s");
    if (!ok) (void)esp_wifi_disconnect();
    return ok;
}

static bool post(const sight_store_t *st)
{
    enum { BODY = 3072 };
    char *body = malloc(BODY);   /* upload boot only: plenty of heap there */
    if (!body) return false;
    uint8_t mac[6] = {0};
    (void)esp_read_mac(mac, ESP_MAC_WIFI_STA);
    const unsigned up = (unsigned)(esp_timer_get_time() / 1000000);
    int n = snprintf(body, BODY, "{\"device\":\"c5vrx-%02x%02x%02x\",\"fw\":\"%s\",\"tries\":%u,\"sessions\":[",
                     mac[3], mac[4], mac[5], firmware_id(), st->tries);
    for (unsigned k = 0; k < st->count && n < BODY - 160; ++k) {
        const sight_t *e = &st->e[k];
        char name[7] = {0};
        memcpy(name, e->name, 6);
        n += snprintf(body + n, BODY - n,
                      "%s{\"mhz\":%u,\"name\":\"%s\",\"duration_s\":%lu,\"ended_ago_s\":%lu,\"cn_x10\":%d,\"std\":\"%s\"}",
                      k ? "," : "", e->mhz, name, (unsigned long)e->duration_s, (unsigned long)(e->ended_ago_s + up),
                      e->cn_x10, e->std == 2 ? "PAL" : e->std == 1 ? "NTSC" : "");
    }
    n += snprintf(body + n, BODY - n, "]}");
    esp_http_client_config_t cfg = {.url = ENV_C5_REPORT_URL "/api/sightings", .method = HTTP_METHOD_POST, .timeout_ms = 10000};
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) { free(body); return false; }
    esp_http_client_set_header(c, "Content-Type", "application/json");
    esp_http_client_set_header(c, "Authorization", "Bearer " ENV_C5_REPORT_TOKEN);
    esp_http_client_set_post_field(c, body, n);
    const esp_err_t err = esp_http_client_perform(c);
    const int status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    free(body);
    printf("SIGHTINGS POST %u sessions: %s status=%d\n", st->count, esp_err_to_name(err), status);
    return err == ESP_OK && status == 200;
}
#endif

void sightings_upload_boot(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) return;   /* rf_start repairs it */
#define st s_store
    if (!blob_load("sightings", &st, sizeof(st)) || st.version != SIGHT_VERSION || !st.upload) return;
    st.upload = 0;
    st.tries++;
    (void)blob_store("sightings", &st, sizeof(st));   /* a crash below never loops */
    printf("SIGHTINGS upload boot: %u sessions, try %u\n", st.count, st.tries);
#if SIGHT_UPLOAD
    s_events = xEventGroupCreate();
    bool sent = false;
    if (s_events && esp_netif_init() == ESP_OK && (esp_event_loop_create_default() == ESP_OK)) {
        esp_netif_create_default_wifi_sta();
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        if (esp_wifi_init(&cfg) == ESP_OK && esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK &&
            esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK && esp_wifi_start() == ESP_OK) {
            (void)esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
            bool up = join(ENV_C5_WIFI_SSID, ENV_C5_WIFI_PASS);
#if defined(ENV_C5_WIFI_SSID1) && defined(ENV_C5_WIFI_PASS1)
            if (!up) up = join(ENV_C5_WIFI_SSID1, ENV_C5_WIFI_PASS1);
#endif
            if (up) sent = post(&st);
            (void)esp_wifi_disconnect();
            (void)esp_wifi_stop();
        }
    }
    if (sent) {
        memset(&st, 0, sizeof(st));
        st.version = SIGHT_VERSION;
        (void)blob_store("sightings", &st, sizeof(st));
    }
    printf("SIGHTINGS upload %s, restarting into the receiver\n", sent ? "done" : "failed (kept, retried later)");
#else
    printf("SIGHTINGS upload disabled at build time\n");
#endif
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}
#undef st
