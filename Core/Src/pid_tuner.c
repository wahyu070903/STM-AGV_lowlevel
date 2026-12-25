/*
 * pid_tuner.c
 *
 *  Created on: Dec 3, 2026
 *      Author: Orsted-793
 */


/* Perintah (tidak peka huruf besar/kecil):
 *   help
 *   list
 *   get <nama>
 *   kp <nama> <nilai>
 *   ki <nama> <nilai>
 *   kd <nama> <nilai>
 *   pid <nama> <kp> <ki> <kd>
 *   sp <nama> <nilai>          setpoint dari serial
 *   sp <nama> off              kembali ke setpoint dari sumber lain (CAN)
 *   rset <nama> <bias> <d> <hyst>   parameter relay (bias 0 = otomatis)
 *   relay <nama> on|off
 *   log <nama> on|off          telemetri: T,ms,nama,sp,pv,out
 */

#include "pid_tuner.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>

#define RX_RING_SIZE   128
#define LINE_MAX_LEN   80
#define TX_TIMEOUT_MS  20

static UART_HandleTypeDef *s_huart = NULL;

static uint8_t           s_rx_byte;
static volatile uint8_t  s_ring[RX_RING_SIZE];
static volatile uint16_t s_head = 0;   /* ditulis oleh ISR */
static volatile uint16_t s_tail = 0;   /* dibaca oleh loop utama */

static char    s_line[LINE_MAX_LEN];
static uint8_t s_len = 0;
static bool    s_overflow = false;

static PidTuneEntry_t s_entries[PID_TUNER_MAX_ENTRIES];
static bool           s_log_on[PID_TUNER_MAX_ENTRIES];
static uint8_t        s_count = 0;
static uint32_t       s_last_log = 0;

/* ------------------------------------------------------------------ */
/* Util                                                                */
/* ------------------------------------------------------------------ */

static void reply(const char *fmt, ...)
{
    if (s_huart == NULL) return;

    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;

    HAL_UART_Transmit(s_huart, (uint8_t *)buf, (uint16_t)n, TX_TIMEOUT_MS);
}

static bool parse_float(const char *s, float *out)
{
    if (s == NULL) return false;

    char *end = NULL;
    float v = strtof(s, &end);

    if (end == s || *end != '\0') return false;
    if (!isfinite(v)) return false;

    *out = v;
    return true;
}

static bool gain_ok(float v)
{
    return (v >= 0.0f && v <= PID_TUNER_MAX_GAIN);
}

static int find_entry_index(const char *name)
{
    if (name == NULL) return -1;

    for (uint8_t i = 0; i < s_count; i++)
    {
        if (strcasecmp(s_entries[i].name, name) == 0) return i;
    }
    return -1;
}

static bool relay_available(const PidTuneEntry_t *e)
{
    return (e->relay_mode && e->relay_bias && e->relay_d && e->relay_hyst);
}

static void print_entry(const PidTuneEntry_t *e)
{
    reply("%s kp=%.4f ki=%.4f kd=%.4f", e->name,
          (double)*e->kp, (double)*e->ki, (double)*e->kd);

    if (e->setpoint) reply(" sp=%.3f", (double)*e->setpoint);
    if (e->measured) reply(" pv=%.3f", (double)*e->measured);

    if (relay_available(e))
    {
        reply(" relay=%u bias=%.2f d=%.2f hyst=%.2f",
              (unsigned)*e->relay_mode,
              (double)*e->relay_bias,
              (double)*e->relay_d,
              (double)*e->relay_hyst);
    }

    reply("\r\n");
}

static void print_help(void)
{
    reply("Perintah:\r\n");
    reply("  list\r\n");
    reply("  get <nama>\r\n");
    reply("  kp|ki|kd <nama> <nilai>\r\n");
    reply("  pid <nama> <kp> <ki> <kd>\r\n");
    reply("  sp <nama> <nilai>|off\r\n");
    reply("  rset <nama> <bias> <d> <hyst>\r\n");
    reply("  relay <nama> on|off\r\n");
    reply("  log <nama> on|off\r\n");
}

/* ------------------------------------------------------------------ */
/* Parser perintah                                                     */
/* ------------------------------------------------------------------ */

static void handle_line(char *line)
{
    char *save = NULL;
    char *cmd = strtok_r(line, " \t", &save);
    if (cmd == NULL) return;

    for (char *p = cmd; *p; p++) *p = (char)tolower((unsigned char)*p);

    if (strcmp(cmd, "help") == 0)
    {
        print_help();
    }
    else if (strcmp(cmd, "list") == 0)
    {
        for (uint8_t i = 0; i < s_count; i++) reply("%s\r\n", s_entries[i].name);
        if (s_count == 0) reply("(kosong)\r\n");
    }
    else if (strcmp(cmd, "get") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }
        print_entry(&s_entries[i]);
    }
    else if (strcmp(cmd, "kp") == 0 || strcmp(cmd, "ki") == 0 || strcmp(cmd, "kd") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        float v;
        if (!parse_float(strtok_r(NULL, " \t", &save), &v)) { reply("ERR nilai tidak valid\r\n"); return; }
        if (!gain_ok(v)) { reply("ERR di luar rentang 0..%.0f\r\n", (double)PID_TUNER_MAX_GAIN); return; }

        PidTuneEntry_t *e = &s_entries[i];
        if      (cmd[1] == 'p') *e->kp = v;
        else if (cmd[1] == 'i') *e->ki = v;
        else                    *e->kd = v;

        if (e->on_change) e->on_change();

        reply("OK ");
        print_entry(e);
    }
    else if (strcmp(cmd, "pid") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        float kp, ki, kd;
        if (!parse_float(strtok_r(NULL, " \t", &save), &kp) ||
            !parse_float(strtok_r(NULL, " \t", &save), &ki) ||
            !parse_float(strtok_r(NULL, " \t", &save), &kd))
        {
            reply("ERR format: pid <nama> <kp> <ki> <kd>\r\n");
            return;
        }
        if (!gain_ok(kp) || !gain_ok(ki) || !gain_ok(kd))
        {
            reply("ERR di luar rentang 0..%.0f\r\n", (double)PID_TUNER_MAX_GAIN);
            return;
        }

        /* semua valid, baru ditulis */
        PidTuneEntry_t *e = &s_entries[i];
        *e->kp = kp;
        *e->ki = ki;
        *e->kd = kd;

        if (e->on_change) e->on_change();

        reply("OK ");
        print_entry(e);
    }
    else if (strcmp(cmd, "sp") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        PidTuneEntry_t *e = &s_entries[i];
        char *arg = strtok_r(NULL, " \t", &save);

        if (arg != NULL && strcasecmp(arg, "off") == 0)
        {
            if (e->release_setpoint == NULL) { reply("ERR tidak didukung\r\n"); return; }
            e->release_setpoint();
            reply("OK sp off\r\n");
            return;
        }

        float v;
        if (!parse_float(arg, &v)) { reply("ERR nilai tidak valid\r\n"); return; }

        if      (e->set_setpoint) e->set_setpoint(v);
        else if (e->setpoint)     *e->setpoint = v;
        else { reply("ERR setpoint tidak didaftarkan\r\n"); return; }

        reply("OK ");
        print_entry(e);
    }
    else if (strcmp(cmd, "rset") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        PidTuneEntry_t *e = &s_entries[i];
        if (!relay_available(e)) { reply("ERR relay tidak didaftarkan\r\n"); return; }

        float bias, d, hyst;
        if (!parse_float(strtok_r(NULL, " \t", &save), &bias) ||
            !parse_float(strtok_r(NULL, " \t", &save), &d)    ||
            !parse_float(strtok_r(NULL, " \t", &save), &hyst))
        {
            reply("ERR format: rset <nama> <bias> <d> <hyst>\r\n");
            return;
        }
        if (bias < 0.0f || d <= 0.0f || hyst < 0.0f ||
            bias > PID_TUNER_MAX_GAIN || d > PID_TUNER_MAX_GAIN || hyst > PID_TUNER_MAX_GAIN)
        {
            reply("ERR bias>=0 (0=otomatis), d>0, hyst>=0\r\n");
            return;
        }

        if (e->relay_d_max > 0.0f && d > e->relay_d_max)
        {
            /* d=0 supaya "relay on" berikutnya tidak memakai d lama */
            *e->relay_d = 0.0f;
            reply("ERR d maksimal %.1f\r\n", (double)e->relay_d_max);
            return;
        }

        *e->relay_bias = bias;
        *e->relay_d    = d;
        *e->relay_hyst = hyst;

        reply("OK ");
        print_entry(e);
    }
    else if (strcmp(cmd, "relay") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        PidTuneEntry_t *e = &s_entries[i];
        if (!relay_available(e)) { reply("ERR relay tidak didaftarkan\r\n"); return; }

        char *arg = strtok_r(NULL, " \t", &save);
        if (arg == NULL) { reply("ERR format: relay <nama> on|off\r\n"); return; }

        if (strcasecmp(arg, "on") == 0)
        {
            if (*e->relay_d <= 0.0f) { reply("ERR jalankan rset dulu\r\n"); return; }
            if (e->setpoint && *e->setpoint <= 0.0f) { reply("ERR setpoint masih 0\r\n"); return; }
            *e->relay_mode = 1;
        }
        else if (strcasecmp(arg, "off") == 0) *e->relay_mode = 0;
        else { reply("ERR format: relay <nama> on|off\r\n"); return; }

        reply("OK relay %s %s\r\n", e->name, *e->relay_mode ? "on" : "off");
    }
    else if (strcmp(cmd, "log") == 0)
    {
        int i = find_entry_index(strtok_r(NULL, " \t", &save));
        if (i < 0) { reply("ERR nama tidak ditemukan\r\n"); return; }

        char *arg = strtok_r(NULL, " \t", &save);
        if (arg == NULL) { reply("ERR format: log <nama> on|off\r\n"); return; }

        if      (strcasecmp(arg, "on")  == 0) s_log_on[i] = true;
        else if (strcasecmp(arg, "off") == 0) s_log_on[i] = false;
        else { reply("ERR format: log <nama> on|off\r\n"); return; }

        reply("OK log %s %s\r\n", s_entries[i].name, s_log_on[i] ? "on" : "off");
    }
    else
    {
        reply("ERR perintah tidak dikenal (ketik help)\r\n");
    }
}

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */

bool pid_tuner_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return false;

    s_huart = huart;
    s_head = s_tail = 0;
    s_len = 0;
    s_overflow = false;

    return (HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1) == HAL_OK);
}

bool pid_tuner_register(const PidTuneEntry_t *entry)
{
    if (entry == NULL || entry->name == NULL) return false;
    if (entry->kp == NULL || entry->ki == NULL || entry->kd == NULL) return false;
    if (s_count >= PID_TUNER_MAX_ENTRIES) return false;
    if (find_entry_index(entry->name) >= 0) return false;

    s_entries[s_count] = *entry;
    s_log_on[s_count] = false;
    s_count++;
    return true;
}

void pid_tuner_rx_callback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) return;

    uint16_t next = (uint16_t)((s_head + 1) % RX_RING_SIZE);
    if (next != s_tail)               /* buang byte kalau ring penuh */
    {
        s_ring[s_head] = s_rx_byte;
        s_head = next;
    }

    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void pid_tuner_error_callback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) return;

    /* pulih dari overrun/noise/framing; HAL_BUSY aman diabaikan */
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void pid_tuner_process(void)
{
    /* pasang ulang RX kalau re-arm di ISR gagal (mis. UART terkunci saat TX) */
    if (s_huart != NULL && s_huart->RxState == HAL_UART_STATE_READY)
    {
        HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
    }

    while (s_tail != s_head)
    {
        uint8_t c = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1) % RX_RING_SIZE);

        if (c == '\r' || c == '\n')
        {
            if (s_overflow)
            {
                reply("ERR baris terlalu panjang\r\n");
            }
            else if (s_len > 0)
            {
                s_line[s_len] = '\0';
                handle_line(s_line);
            }
            s_len = 0;
            s_overflow = false;
        }
        else if (s_len < LINE_MAX_LEN - 1)
        {
            s_line[s_len++] = (char)c;
        }
        else
        {
            s_overflow = true;
        }
    }
}

void pid_tuner_telemetry(uint32_t now_ms)
{
    if (now_ms - s_last_log < PID_TUNER_LOG_INTERVAL_MS) return;
    s_last_log = now_ms;

    for (uint8_t i = 0; i < s_count; i++)
    {
        if (!s_log_on[i]) continue;

        const PidTuneEntry_t *e = &s_entries[i];
        float sp  = e->setpoint ? *e->setpoint : 0.0f;
        float pv  = e->measured ? *e->measured : 0.0f;
        float out = e->output   ? *e->output   : 0.0f;

        reply("T,%lu,%s,%.3f,%.3f,%.3f\r\n",
              (unsigned long)now_ms, e->name,
              (double)sp, (double)pv, (double)out);
    }
}
