/***********************************************************************************************************************
 * File Name    : dashboard.c
 * Description  : Fixed status screen over SEGGER RTT, see dashboard.h.
 *
 *   This file includes SEGGER_RTT.h directly and NOT log_format.h, so SEGGER_RTT_printf() here is still the real
 *   function (everywhere else it is redirected to dash_log()).
 *
 *   Drawing: the frame is built in a heap buffer, then written to RTT in chunks. A chunk is only written once the
 *   RTT up-buffer has room for all of it (the buffer is 2 KB, a frame is a bit more), otherwise the frame is dropped
 *   and the next second tries again: the console thread (lowest priority) never blocks anything but itself, and
 *   never waits for a host that is not attached.
 **********************************************************************************************************************/
#include "dashboard.h"
#include "bsp_api.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "app_features_cfg.h"
#include "app_feature_registry.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DASH_FRAME_BYTES   (3072U)
#define DASH_CHUNK_BYTES   (900U)
#define DASH_MSG_COUNT     (6U)
#define DASH_MSG_SHOWN     (1U)                         /* messages on the short screen (all DASH_MSG_COUNT in detail) */
#define DASH_MSG_CHARS     (72U)
#define DASH_LOG_LINE      (DASH_MSG_CHARS + 64U)
#define DASH_ROOM_WAIT_MS  (400U)
#define DASH_RULE          "--------------------------------------------------------------------------------"

typedef struct st_dash
{
    char *       p_frame;
    uint16_t     frame_len;
    dash_mode_t  mode;
    bool         detail;                                    /* false = the short screen */
    uint8_t      msg_next;                                  /* slot the next message goes to */
    uint8_t      msg_count;
    uint32_t     msg_sec[DASH_MSG_COUNT];                   /* uptime in seconds when the message arrived */
    char         msg[DASH_MSG_COUNT][DASH_MSG_CHARS];
} dash_t;

static dash_t * s_p_dash BSP_PLACE_IN_SECTION(".stcm");

void dash_init(void)
{
    if (NULL != s_p_dash) { return; }

    dash_t * p_dash = (dash_t *) pvPortMalloc(sizeof(dash_t));
    char *   p_frame = (char *) pvPortMalloc(DASH_FRAME_BYTES);

    if ((NULL == p_dash) || (NULL == p_frame))
    {
        if (NULL != p_dash)  { vPortFree(p_dash); }
        if (NULL != p_frame) { vPortFree(p_frame); }
        return;                                             /* no memory: stays on the plain scrolling log */
    }

    memset(p_dash, 0, sizeof(*p_dash));
    p_dash->p_frame = p_frame;
    p_dash->mode    = DASH_MODE_SCREEN;
    s_p_dash        = p_dash;
}

bool dash_is_screen(void)
{
    return (NULL != s_p_dash) && (DASH_MODE_SCREEN == s_p_dash->mode);
}

void dash_set_mode(dash_mode_t mode)
{
    if (NULL != s_p_dash) { s_p_dash->mode = mode; }
}

bool dash_detail(void)
{
    return (NULL != s_p_dash) && s_p_dash->detail;
}

void dash_set_detail(bool detail)
{
    if (NULL != s_p_dash) { s_p_dash->detail = detail; }
}

dash_mode_t dash_get_mode(void)
{
    return (NULL != s_p_dash) ? s_p_dash->mode : DASH_MODE_RAW;
}

/* Adds one finished line to the message list (called with a copy, outside any lock). */
static void dash_msg_add(const char * p_text, size_t len)
{
    dash_t * p_dash = s_p_dash;
    uint32_t sec    = (uint32_t) (xTaskGetTickCount() / configTICK_RATE_HZ);

    if (len >= DASH_MSG_CHARS) { len = DASH_MSG_CHARS - 1U; }

    taskENTER_CRITICAL();
    memcpy(p_dash->msg[p_dash->msg_next], p_text, len);
    p_dash->msg[p_dash->msg_next][len] = '\0';
    p_dash->msg_sec[p_dash->msg_next]  = sec;
    p_dash->msg_next = (uint8_t) ((p_dash->msg_next + 1U) % DASH_MSG_COUNT);
    if (p_dash->msg_count < DASH_MSG_COUNT) { p_dash->msg_count++; }
    taskEXIT_CRITICAL();
}

void dash_log(const char * p_fmt, ...)
{
    va_list ap;

    if (!dash_is_screen())
    {
        va_start(ap, p_fmt);
        (void) SEGGER_RTT_vprintf(0, p_fmt, &ap);
        va_end(ap);
        return;
    }

    char line[DASH_LOG_LINE];

    va_start(ap, p_fmt);
    (void) vsnprintf(line, sizeof(line), p_fmt, ap);
    va_end(ap);

    /* One call may carry several lines ("\r\n" inside). Keep the non-empty ones that are not a row of stars. */
    char * p_start = line;
    while ('\0' != *p_start)
    {
        char * p_end = p_start;
        while (('\0' != *p_end) && ('\n' != *p_end)) { p_end++; }

        size_t len = (size_t) (p_end - p_start);
        while ((len > 0U) && ('\r' == p_start[len - 1U])) { len--; }

        bool keep = false;
        for (size_t i = 0U; i < len; i++)
        {
            if (('*' != p_start[i]) && (' ' != p_start[i])) { keep = true; break; }
        }
        if (keep) { dash_msg_add(p_start, len); }

        p_start = ('\n' == *p_end) ? (p_end + 1) : p_end;
    }
}

void dash_line(const char * p_fmt, ...)
{
    dash_t * p_dash = s_p_dash;

    if ((NULL == p_dash) || (p_dash->frame_len >= (DASH_FRAME_BYTES - 4U))) { return; }

    va_list ap;
    int     n;

    va_start(ap, p_fmt);
    n = vsnprintf(&p_dash->p_frame[p_dash->frame_len], DASH_FRAME_BYTES - 4U - p_dash->frame_len, p_fmt, ap);
    va_end(ap);

    if (n < 0) { return; }
    if ((uint32_t) n > (DASH_FRAME_BYTES - 5U - p_dash->frame_len)) { n = (int) (DASH_FRAME_BYTES - 5U - p_dash->frame_len); }

    p_dash->frame_len = (uint16_t) (p_dash->frame_len + (uint16_t) n);
    p_dash->p_frame[p_dash->frame_len++] = '\r';
    p_dash->p_frame[p_dash->frame_len++] = '\n';
}

const char * dash_us(char * p_buf, size_t len, int32_t ns)
{
    uint32_t mag = (ns < 0) ? (uint32_t) (-ns) : (uint32_t) ns;

    (void) snprintf(p_buf, len, "%c%lu.%01lu", (ns < 0) ? '-' : '+', (unsigned long) (mag / 1000U),
                    (unsigned long) ((mag % 1000U) / 100U));

    return p_buf;
}

static const char * dash_onoff(app_feature_id_t id)
{
    return app_feature_is_running(id) ? (DASH_OK "ON " DASH_OFF) : (DASH_WARN "off" DASH_OFF);
}

/* Writes the frame to RTT in chunks that end on a line boundary, each only when the buffer has room for it. */
static void dash_send(void)
{
    dash_t * p_dash = s_p_dash;
    uint16_t pos    = 0U;

    while (pos < p_dash->frame_len)
    {
        uint16_t end = (uint16_t) (pos + DASH_CHUNK_BYTES);

        if (end >= p_dash->frame_len)
        {
            end = p_dash->frame_len;
        }
        else
        {
            while ((end > pos) && ('\n' != p_dash->p_frame[end - 1U])) { end--; }
            if (end == pos) { end = (uint16_t) (pos + DASH_CHUNK_BYTES); }
        }

        uint32_t waited = 0U;
        while (SEGGER_RTT_GetAvailWriteSpace(0U) < (unsigned) (end - pos))
        {
            if (waited >= DASH_ROOM_WAIT_MS) { return; }    /* host not reading: drop the rest, try again next second */
            vTaskDelay(pdMS_TO_TICKS(10U));
            waited += 10U;
        }

        (void) SEGGER_RTT_Write(0U, &p_dash->p_frame[pos], (unsigned) (end - pos));
        pos = end;
    }
}

void dash_render(const char * p_typed)
{
    dash_t * p_dash = s_p_dash;

    if ((NULL == p_dash) || (DASH_MODE_SCREEN != p_dash->mode)) { return; }

    uint32_t sec = (uint32_t) (xTaskGetTickCount() / configTICK_RATE_HZ);

    p_dash->frame_len = 0U;
    memcpy(p_dash->p_frame, RTT_CTRL_CLEAR, sizeof(RTT_CTRL_CLEAR) - 1U);
    p_dash->frame_len = (uint16_t) (sizeof(RTT_CTRL_CLEAR) - 1U);

    dash_line(DASH_HEAD "RA8T2 TSN" DASH_OFF "   up %02lu:%02lu:%02lu   gPTP %s   TAS %s   lwIP %s   Joint %s",
              (unsigned long) (sec / 3600U), (unsigned long) ((sec / 60U) % 60U), (unsigned long) (sec % 60U),
              dash_onoff(APP_FEATURE_GPTP), dash_onoff(APP_FEATURE_TAS), dash_onoff(APP_FEATURE_LWIP),
#if APP_FEATURE_JOINT_BUILD
              dash_onoff(APP_FEATURE_JOINT)
#else
              "n/a"
#endif
              );
    dash_line(DASH_RULE);

    gptp_dash();
    if (dash_detail() && app_feature_is_running(APP_FEATURE_TAS))  { tas_dash(); }
#if APP_FEATURE_JOINT_BUILD
    if (app_feature_is_running(APP_FEATURE_JOINT)) { joint_dash(); }
#endif
#if APP_FEATURE_LWIP_BUILD
    if (app_feature_is_running(APP_FEATURE_LWIP)) { lwip_dash(); }
#endif

    dash_line(DASH_RULE);

    /* Messages, oldest first: a copy under a short critical section, printed outside it. */
    char     msg[DASH_MSG_COUNT][DASH_MSG_CHARS];
    uint32_t msg_sec[DASH_MSG_COUNT];
    uint8_t  count;

    taskENTER_CRITICAL();
    count = p_dash->msg_count;
    for (uint8_t i = 0U; i < count; i++)
    {
        uint8_t slot = (uint8_t) ((p_dash->msg_next + DASH_MSG_COUNT - count + i) % DASH_MSG_COUNT);
        memcpy(msg[i], p_dash->msg[slot], DASH_MSG_CHARS);
        msg_sec[i] = p_dash->msg_sec[slot];
    }
    taskEXIT_CRITICAL();

    uint8_t first = 0U;

    if ((!p_dash->detail) && (count > DASH_MSG_SHOWN)) { first = (uint8_t) (count - DASH_MSG_SHOWN); }

    dash_line(p_dash->detail ? "MESSAGES" : "LAST MESSAGE");
    if (0U == count)
    {
        dash_line("  none");
    }
    for (uint8_t i = first; i < count; i++)
    {
        dash_line("  %02lu:%02lu  %s", (unsigned long) ((msg_sec[i] / 60U) % 100U), (unsigned long) (msg_sec[i] % 60U), msg[i]);
    }

    dash_line(DASH_RULE);
    dash_line("status | gptp prio N | enable/disable tas lwip joint | log %s", p_dash->detail ? "short" : "detail");
    dash_line("> %s", (NULL != p_typed) ? p_typed : "");

    /* The last line must not end with a line break (the cursor stays after the prompt). */
    if (p_dash->frame_len >= 2U) { p_dash->frame_len = (uint16_t) (p_dash->frame_len - 2U); }

    dash_send();
}
