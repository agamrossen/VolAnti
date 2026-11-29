/* alarm_store.c - see alarm_store.h for what this keeps and why. */

#include "alarm_store.h"

#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "alert_ui.h"
#include "boot_rec.h"
#include "trace.h"

#define AS_NAMESPACE   "alog"
#define AS_KEY_ON      "on_s"
#define AS_VER         1u
#define AS_ON_PERIOD_S 3600u    /* running time reaches flash once an hour */
#define AS_QUEUE_LEN   8u

_Static_assert(sizeof(alarm_rec_t) == 32, "alarm_rec_t must stay one NVS data entry");

static QueueHandle_t s_q;
static volatile bool s_ready;

/* What flash held when this boot started. */
static uint32_t s_base_local;
static uint32_t s_base_remote;
static uint32_t s_base_on_s;
/* What has happened since. Counted in alarm_store_note(). */
static volatile uint32_t s_boot_local;
static volatile uint32_t s_boot_remote;
/* The slot the next alarm is written to. Owned by the writer after init. */
static uint16_t s_head;

static uint32_t boot_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000LL);
}

static void slot_key(char *k, size_t cap, unsigned i)
{
    snprintf(k, cap, "r%02u", i % ALARM_STORE_N);
}

/* The totals are not stored on their own. Every record carries them, so the
 * newest record IS the totals, and one blob write is the whole transaction:
 * NVS replaces a blob atomically, so a power cut leaves either the old slot
 * or the new one and never a count that disagrees with its records. */
static void load(nvs_handle_t h)
{
    uint32_t on = 0;
    uint32_t best = 0;
    (void)nvs_get_u32(h, AS_KEY_ON, &on);
    for (unsigned i = 0; i < ALARM_STORE_N; i++) {
        char k[8];
        alarm_rec_t r;
        size_t n = sizeof(r);
        slot_key(k, sizeof(k), i);
        if (nvs_get_blob(h, k, &r, &n) != ESP_OK || n != sizeof(r) ||
            r.ver != AS_VER) {
            continue;
        }
        if (r.seq > best) {
            best = r.seq;
            s_base_local = r.n_local;
            s_base_remote = r.n_remote;
            s_head = (uint16_t)((i + 1u) % ALARM_STORE_N);
        }
        /* An alarm is also a checkpoint of the running time, and a later one
         * than the hourly write whenever it happened since. Taking the
         * largest keeps the stamp from running backwards after a power cut. */
        if (r.on_s > on) {
            on = r.on_s;
        }
    }
    s_base_on_s = on;
}

static void writer(void *arg)
{
    (void)arg;
    uint32_t last_on = boot_s();
    for (;;) {
        alarm_rec_t a;
        const bool got =
            xQueueReceive(s_q, &a, pdMS_TO_TICKS(60000)) == pdTRUE;
        const uint32_t now = boot_s();
        const bool on_due = (now - last_on) >= AS_ON_PERIOD_S;
        if (!got && !on_due) {
            continue;
        }
        nvs_handle_t h;
        if (nvs_open(AS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
            continue;
        }
        if (got) {
            char k[8];
            slot_key(k, sizeof(k), s_head);
            if (nvs_set_blob(h, k, &a, sizeof(a)) == ESP_OK) {
                s_head = (uint16_t)((s_head + 1u) % ALARM_STORE_N);
            }
        }
        if (on_due) {
            if (nvs_set_u32(h, AS_KEY_ON, s_base_on_s + now) == ESP_OK) {
                last_on = now;
            }
        }
        (void)nvs_commit(h);
        nvs_close(h);
    }
}

void alarm_store_init(void)
{
    if (s_ready) {
        return;
    }
    /* settings.c owns NVS recovery (it erases a partition that will not
     * mount). This only asks whether NVS is up. A second init is a no-op. */
    if (nvs_flash_init() != ESP_OK) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(AS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    load(h);
    nvs_close(h);

    s_q = xQueueCreate(AS_QUEUE_LEN, sizeof(alarm_rec_t));
    if (s_q == NULL) {
        return;
    }
    if (xTaskCreate(writer, "alarm_store", 4096, NULL, tskIDLE_PRIORITY + 1,
                    NULL) != pdPASS) {
        vQueueDelete(s_q);
        s_q = NULL;
        return;
    }
    s_ready = true;
}

bool alarm_store_ready(void) { return s_ready; }

void alarm_store_note(const evlog_rec_t *r)
{
    if (!s_ready || r == NULL) {
        return;
    }
    /* The same rule as evlog_is_alert(): a tier id outside the ALERT_TIER_*
     * space is an audit row or a battery note, not an alarm. */
    if (r->tier < ALERT_TIER_V1 || r->tier > ALERT_TIER_REMOTE) {
        return;
    }
    if (r->tier == ALERT_TIER_REMOTE) {
        s_boot_remote++;
    } else {
        s_boot_local++;
    }
    alarm_rec_t a;
    memset(&a, 0, sizeof(a));
    a.n_local    = s_base_local + s_boot_local;
    a.n_remote   = s_base_remote + s_boot_remote;
    a.seq        = a.n_local + a.n_remote;
    a.on_s       = s_base_on_s + boot_s();
    a.dur_ms     = r->dur_ms;
    a.hz         = r->hz;
    a.score_x100 = r->score_x100;
    a.tier       = r->tier;
    a.fired_set  = r->fired_set;
    a.release    = r->release;
    a.ver        = AS_VER;
    a.boots      = bootrec_boots();
    /* A full queue means eight alarms closed faster than flash could take
     * them. This one is then on the screen's count and missing from the
     * stored list, which is the right way round: the detector never waits. */
    (void)xQueueSend(s_q, &a, 0);
}

uint32_t alarm_store_life_local(void)  { return s_base_local + s_boot_local; }
uint32_t alarm_store_life_remote(void) { return s_base_remote + s_boot_remote; }
uint32_t alarm_store_life_on_s(void)   { return s_base_on_s + boot_s(); }

void alarm_store_dump(void)
{
    char b[200];
    if (!s_ready) {
        trace_text("\nLIFETIME (flash): store is off, NVS did not come up\n");
        return;
    }
    const uint32_t on = alarm_store_life_on_s();
    snprintf(b, sizeof(b),
             "\nLIFETIME (flash) alarms %lu local, %lu relayed, "
             "running %lu h %02lu min, keeps the last %u\n"
             "   seq  at-hours     dur  tier     Hz   score  fired  boot\n",
             (unsigned long)alarm_store_life_local(),
             (unsigned long)alarm_store_life_remote(),
             (unsigned long)(on / 3600u), (unsigned long)((on % 3600u) / 60u),
             (unsigned)ALARM_STORE_N);
    trace_text(b);

    nvs_handle_t h;
    if (nvs_open(AS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        trace_text("  (none)\n");
        return;
    }
    /* Read every slot and print in seq order. The ring is small enough to
     * sort by scanning: for each rank, find the smallest seq above the last
     * one printed. No copy of the ring, no dependence on s_head. */
    uint32_t last = 0;
    int printed = 0;
    for (unsigned pass = 0; pass < ALARM_STORE_N; pass++) {
        alarm_rec_t best;
        bool have = false;
        memset(&best, 0, sizeof(best));
        for (unsigned i = 0; i < ALARM_STORE_N; i++) {
            char k[8];
            alarm_rec_t r;
            size_t n = sizeof(r);
            slot_key(k, sizeof(k), i);
            if (nvs_get_blob(h, k, &r, &n) != ESP_OK || n != sizeof(r) ||
                r.ver != AS_VER || r.seq <= last) {
                continue;
            }
            if (!have || r.seq < best.seq) {
                best = r;
                have = true;
            }
        }
        if (!have) {
            break;
        }
        last = best.seq;
        /* No float printf on this libc: integers and a hand-placed point. */
        const int hz10 =
            (int)(best.hz * 10.0f + (best.hz >= 0 ? 0.5f : -0.5f));
        const unsigned long h100 = (unsigned long)(best.on_s / 36u);
        snprintf(b, sizeof(b),
                 "  %4lu  %5lu.%02lu  %5lu.%lus  %-4s %5d.%d  %3d.%02d   0x%02x  %4u\n",
                 (unsigned long)best.seq, h100 / 100u, h100 % 100u,
                 (unsigned long)(best.dur_ms / 1000u),
                 (unsigned long)((best.dur_ms % 1000u) / 100u),
                 evlog_tier_short(best.tier),
                 hz10 / 10, (hz10 < 0 ? -hz10 : hz10) % 10,
                 best.score_x100 / 100,
                 (best.score_x100 < 0 ? -best.score_x100 : best.score_x100) % 100,
                 (unsigned)best.fired_set, (unsigned)best.boots);
        trace_text(b);
        printed++;
    }
    nvs_close(h);
    if (printed == 0) {
        trace_text("  (none)\n");
    }
}
