/***********************************************************************************************************************
 * File Name    : dashboard.h
 * Description  : One fixed status screen instead of a scrolling log.
 *
 *   Every second the console clears the RTT terminal and redraws the whole screen, so the text stays in place and
 *   only the numbers change. Each module contributes a few lines through a hook (gptp_dash(), tas_dash(),
 *   joint_dash(), lwip_dash()); anything else a module or a console command prints (events such as "slot
 *   assigned", "SAFE", command answers) is kept in a short message list at the bottom of the screen.
 *
 *   "log raw" switches back to the old scrolling output (periodic blocks and all), "log screen" returns to the
 *   screen. SEGGER_RTT_printf() is redirected to dash_log() by log_format.h, so no call site has to change.
 *
 *   Memory: all buffers come from the FreeRTOS heap in dash_init(); the only static is one pointer in DTCM, so
 *   the .bss layout (and with it the RTT control block address) does not move.
 **********************************************************************************************************************/
#ifndef DASHBOARD_H
#define DASHBOARD_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef enum e_dash_mode
{
    DASH_MODE_SCREEN = 0,               /* fixed screen, redrawn once a second (default) */
    DASH_MODE_RAW                       /* the old scrolling log */
} dash_mode_t;

/* Text colours (RTT Viewer understands these); always end a coloured word with DASH_OFF. */
#define DASH_OK      "\x1B[1;32m"
#define DASH_BAD     "\x1B[1;31m"
#define DASH_WARN    "\x1B[1;33m"
#define DASH_HEAD    "\x1B[1;36m"
#define DASH_OFF     "\x1B[0m"

/* Status words at the end of a line. */
#define DASH_S_OK     DASH_OK "OK" DASH_OFF
#define DASH_S_CHECK  DASH_WARN "CHECK" DASH_OFF
#define DASH_S_BAD    DASH_BAD "PROBLEM" DASH_OFF

void dash_init(void);                              /* once, from the console thread, before the first dash_log() */
bool dash_is_screen(void);                         /* true while the fixed screen is on: periodic blocks stay silent */
void dash_set_mode(dash_mode_t mode);
dash_mode_t dash_get_mode(void);
bool dash_detail(void);                            /* "log detail": every line of the screen, not just the essentials */
void dash_set_detail(bool detail);

/* Formatted message. Raw mode: written to RTT as before. Screen mode: added to the message list (blank lines and
 * "****" banner rows are dropped). Replaces SEGGER_RTT_printf() everywhere (see log_format.h). */
void dash_log(const char * p_fmt, ...);

/* One line of the screen. Only valid inside a hook called from dash_render(). */
void dash_line(const char * p_fmt, ...);

/* Draws the whole screen. p_typed is the console input typed so far (shown after the prompt). */
void dash_render(const char * p_typed);

/* Nanoseconds as signed microseconds with one decimal ("+27.6", "-0.3") into p_buf. */
const char * dash_us(char * p_buf, size_t len, int32_t ns);

/* Hooks, implemented by the module that owns the data. */
void gptp_dash(void);
void tas_dash(void);
void joint_dash(void);
void lwip_dash(void);

#endif /* DASHBOARD_H */
