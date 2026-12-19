/*
 * tuning.c -- live PID tuning over USART1, protocol in tuning.h
 *
 * Interrupt side : only pushes received bytes into a ring buffer.
 * Main-loop side : tuning_poll() builds lines, parses, writes gains, replies.
 * Because gains are written from the same context that runs pid(), the
 * controller can never see a half-updated value.
 */
#include "tuning.h"
#include "pid.h"
#include "usart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stddef.h>
#include <math.h>

extern UART_HandleTypeDef huart1;
extern volatile uint8_t   tx;      /* USART1 TX-DMA busy flag (main.c, print_json) */
extern uint8_t            armed;   /* mixer.c */

/* ======================================================================== */
/*  Parameter table: name -> variable + allowed range                        */
/* ======================================================================== */
typedef struct {
    const char *name;
    float      *ptr;
    float       min;
    float       max;
} param_def_t;

#define RATE_PARAMS(n, f)                                                  \
    { n "_kp",   &pid_params.f.kp,        0.0f, 10.0f  },                  \
    { n "_ki",   &pid_params.f.ki,        0.0f, 10.0f  },                  \
    { n "_kd",   &pid_params.f.kd,        0.0f, 1.0f   },                  \
    { n "_imax", &pid_params.f.i_limit,   0.0f, 400.0f },                  \
    { n "_omax", &pid_params.f.out_limit, 0.0f, 500.0f }

static const param_def_t params[] = {
    RATE_PARAMS("roll",  roll),
    RATE_PARAMS("pitch", pitch),
    RATE_PARAMS("yaw",   yaw),
    { "ang_roll_kp",  &pid_params.angle_kp_roll,  0.0f,  20.0f  },
    { "ang_pitch_kp", &pid_params.angle_kp_pitch, 0.0f,  20.0f  },
    { "max_rate",     &pid_params.max_rate_rp,    10.0f, 500.0f },
    { "d_alpha",      &pid_params.d_alpha,        0.01f, 1.0f   },
};
#define N_PARAMS (sizeof(params) / sizeof(params[0]))

static const param_def_t *find_param(const char *name)
{
    for (size_t i = 0; i < N_PARAMS; i++)
        if (strcmp(params[i].name, name) == 0) return &params[i];
    return NULL;
}

/* validate a parameter set that lives somewhere other than pid_params */
static int params_valid(pid_params_t *p)
{
    for (size_t i = 0; i < N_PARAMS; i++)
    {
        float v = *(float *)((uint8_t *)p + ((uint8_t *)params[i].ptr - (uint8_t *)&pid_params));
        if (!isfinite(v) || v < params[i].min || v > params[i].max) return 0;
    }
    return 1;
}

/* ======================================================================== */
/*  Flash storage -- last 128 KB sector of the STM32F401CC                   */
/*                                                                           */
/*  F401CC: sectors 0-3 = 4x16 KB, sector 4 = 64 KB, sector 5 = 128 KB.      */
/*  Sector 5 = 0x08020000..0x0803FFFF. Set FLASH LENGTH = 128K in the        */
/*  linker script so the firmware can never grow into it.                    */
/* ======================================================================== */
#define PARAM_FLASH_SECTOR   FLASH_SECTOR_5
#define PARAM_FLASH_ADDR     0x08020000UL
#define PARAM_REC_MAGIC      0x50494431UL                       /* "PID1" */
#define PARAM_REC_VERSION    ((1UL << 16) | sizeof(pid_params_t))

typedef struct {
    uint32_t     magic;
    uint32_t     version;
    pid_params_t p;
    uint32_t     crc;
} flash_rec_t;

static uint32_t crc32_calc(const uint8_t *d, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (n--)
    {
        crc ^= *d++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

static int flash_load(pid_params_t *out)
{
    const flash_rec_t *r = (const flash_rec_t *)PARAM_FLASH_ADDR;

    if (r->magic != PARAM_REC_MAGIC || r->version != PARAM_REC_VERSION) return 0;
    if (crc32_calc((const uint8_t *)r, offsetof(flash_rec_t, crc)) != r->crc) return 0;

    pid_params_t tmp = r->p;
    if (!params_valid(&tmp)) return 0;
    *out = tmp;
    return 1;
}

/* Blocks up to ~2 s (sector erase). Only call while disarmed. */
static int flash_save(void)
{
    flash_rec_t rec;
    rec.magic   = PARAM_REC_MAGIC;
    rec.version = PARAM_REC_VERSION;
    rec.p       = pid_params;
    rec.crc     = crc32_calc((const uint8_t *)&rec, offsetof(flash_rec_t, crc));

    FLASH_EraseInitTypeDef e = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Sector       = PARAM_FLASH_SECTOR,
        .NbSectors    = 1,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };
    uint32_t sector_err = 0;
    int ok = 0;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    if (HAL_FLASHEx_Erase(&e, &sector_err) == HAL_OK)
    {
        const uint32_t *w = (const uint32_t *)&rec;
        ok = 1;
        for (size_t i = 0; i < sizeof(rec) / 4; i++)
        {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, PARAM_FLASH_ADDR + 4u * i, w[i]) != HAL_OK)
            {
                ok = 0;
                break;
            }
        }
    }
    HAL_FLASH_Lock();

    if (ok && memcmp((const void *)PARAM_FLASH_ADDR, &rec, sizeof(rec)) != 0) ok = 0;
    return ok;
}

/* ======================================================================== */
/*  UART receive ring + line buffer + reply buffer                           */
/* ======================================================================== */
#define RING_SZ    256u            /* power of two */
#define LINE_SZ    96u
#define REPLY_SZ   768u

static volatile uint8_t  ring[RING_SZ];
static volatile uint16_t ring_head;        /* written by ISR  */
static volatile uint16_t ring_tail;        /* written by main */

static char     line[LINE_SZ];
static uint8_t  line_len;                  /* 0 = idle, waiting for '$' */
static uint8_t  line_overflow;

static char     reply[REPLY_SZ];
static uint16_t reply_len;
static uint8_t  reply_pending;

static uint8_t  rx_byte;                   /* HAL receives one byte at a time */

static void ring_push(uint8_t c)
{
    uint16_t nh = (uint16_t)((ring_head + 1u) & (RING_SZ - 1u));
    if (nh == ring_tail) return;           /* full: drop byte */
    ring[ring_head] = c;
    ring_head = nh;
}

/* ---- reply helpers ---- */
static void reply_str(const char *s)
{
    int n = snprintf(reply, REPLY_SZ, "%s\n", s);
    if (n < 0 || n >= (int)REPLY_SZ) n = (int)REPLY_SZ - 1;
    reply_len = (uint16_t)n;
    reply_pending = 1;
}

static void reply_err(const char *code)
{
    reply_len = (uint16_t)snprintf(reply, REPLY_SZ, "{\"err\":\"%s\"}\n", code);
    reply_pending = 1;
}

static void reply_get(void)
{
    int n = snprintf(reply, REPLY_SZ, "{\"p\":{");
    for (size_t i = 0; i < N_PARAMS && n > 0 && n < (int)REPLY_SZ - 40; i++)
        n += snprintf(reply + n, REPLY_SZ - (size_t)n, "%s\"%s\":%.6g",
                      i ? "," : "", params[i].name, (double)*params[i].ptr);
    if (n <= 0 || n >= (int)REPLY_SZ - 8) { reply_err("fmt"); return; }
    n += snprintf(reply + n, REPLY_SZ - (size_t)n, "}}\n");
    reply_len = (uint16_t)n;
    reply_pending = 1;
}

static int reply_send(void)
{
    if (tx) return 0;                      /* print_json() frame still on the wire */
    tx = 1;
    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)reply, reply_len) == HAL_OK) return 1;
    tx = 0;
    return 0;
}

/* ======================================================================== */
/*  Command handling                                                         */
/* ======================================================================== */
static void handle_line(char *s)           /* s[0] == '$' */
{
    /* optional checksum */
    char *star = strchr(s, '*');
    if (star)
    {
        uint8_t x = 0;
        for (const char *p = s + 1; p < star; p++) x ^= (uint8_t)*p;
        char *end;
        unsigned long rx = strtoul(star + 1, &end, 16);
        if (end == star + 1 || rx != x) { reply_err("chk"); return; }
        *star = '\0';
    }

    char *cmd = s + 1, *a1 = NULL, *a2 = NULL;
    char *c1 = strchr(cmd, ',');
    if (c1)
    {
        *c1 = '\0';
        a1 = c1 + 1;
        char *c2 = strchr(a1, ',');
        if (c2) { *c2 = '\0'; a2 = c2 + 1; }
    }

    if (strcasecmp(cmd, "GET") == 0)
    {
        reply_get();
    }
    else if (strcasecmp(cmd, "SET") == 0)
    {
        if (!a1 || !a2 || !*a2) { reply_err("fmt"); return; }
#if !TUNING_WHILE_ARMED
        if (armed) { reply_err("armed"); return; }
#endif
        const param_def_t *pd = find_param(a1);
        if (!pd) { reply_err("unknown"); return; }

        char *end;
        float v = strtof(a2, &end);
        if (end == a2 || *end != '\0' || !isfinite(v)) { reply_err("fmt"); return; }

        if (v < pd->min || v > pd->max)
        {
            reply_len = (uint16_t)snprintf(reply, REPLY_SZ,
                "{\"err\":\"range\",\"n\":\"%s\",\"min\":%.6g,\"max\":%.6g}\n",
                pd->name, (double)pd->min, (double)pd->max);
            reply_pending = 1;
            return;
        }

        *pd->ptr = v;                                       /* single 32-bit store */
        reply_len = (uint16_t)snprintf(reply, REPLY_SZ,
            "{\"ack\":\"set\",\"n\":\"%s\",\"v\":%.6g}\n", pd->name, (double)v);
        reply_pending = 1;
    }
    else if (strcasecmp(cmd, "SAVE") == 0)
    {
        if (armed) { reply_err("armed"); return; }
        if (flash_save()) reply_str("{\"ack\":\"save\"}");
        else              reply_err("flash");
    }
    else if (strcasecmp(cmd, "LOAD") == 0)
    {
        if (armed) { reply_err("armed"); return; }
        pid_params_t tmp;
        if (flash_load(&tmp)) { pid_params = tmp; reply_str("{\"ack\":\"load\"}"); }
        else                  reply_err("noflash");
    }
    else if (strcasecmp(cmd, "DEFAULT") == 0)
    {
        if (armed) { reply_err("armed"); return; }
        const pid_params_t d = PID_PARAMS_DEFAULT;
        pid_params = d;
        reply_str("{\"ack\":\"default\"}");
    }
    else if (strcasecmp(cmd, "PING") == 0)
    {
        reply_str("{\"ack\":\"ping\"}");
    }
    else
    {
        reply_err("unknown");
    }
}

/* ======================================================================== */
/*  Public API                                                               */
/* ======================================================================== */
void tuning_init(void)
{
    pid_params_t tmp;
    if (flash_load(&tmp)) pid_params = tmp;        /* else keep compiled-in defaults */

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void tuning_poll(void)
{
    /* 1. hand a built reply to the UART */
    if (reply_pending && reply_send()) reply_pending = 0;

    /* 2. don't reuse the reply buffer while it is queued / on the wire */
    if (reply_pending || tx) return;

    /* 3. assemble one line, handle it */
    while (ring_tail != ring_head)
    {
        uint8_t c = ring[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1u) & (RING_SZ - 1u));

        if (c == '$')                               /* (re)start of frame */
        {
            line_len = 0;
            line_overflow = 0;
            line[line_len++] = (char)c;
        }
        else if (line_len == 0)
        {
            continue;                               /* idle: ignore noise */
        }
        else if (c == '\n' || c == '\r')
        {
            if (line_overflow)
            {
                line_len = 0;
                line_overflow = 0;
                reply_err("fmt");
            }
            else
            {
                line[line_len] = '\0';
                line_len = 0;
                handle_line(line);
            }
            if (reply_pending && reply_send()) reply_pending = 0;
            return;                                 /* one command per call */
        }
        else if (line_len < LINE_SZ - 1u)
        {
            line[line_len++] = (char)c;
        }
        else
        {
            line_overflow = 1;
        }
    }
}

/* ---- HAL callbacks (USART1 RX, one byte at a time) ---- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        ring_push(rx_byte);
        HAL_UART_Receive_IT(huart, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        HAL_UART_Receive_IT(huart, &rx_byte, 1);    /* no-op (HAL_BUSY) if still armed */
}
