/***********************************************************************************************************************
 * File Name    : log_format.h
 * Description  : Shared RTT console formatting -- one banner marking the start of each periodic status block
 *                (gptp, tas, lwip, and later profinet), so interleaved output from different threads stays
 *                readable instead of running together.
 **********************************************************************************************************************/
#ifndef LOG_FORMAT_H
#define LOG_FORMAT_H

/* Every SEGGER_RTT_printf() in a file that includes this header goes through dash_log() (dashboard.h): in screen
 * mode it lands in the message list at the bottom of the fixed status screen, in raw mode it is written to RTT
 * exactly as before. SEGGER_RTT.h is pulled in first so its own prototype is not rewritten by the macro. */
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "dashboard.h"
#define SEGGER_RTT_printf(buffer_index, ...)    dash_log(__VA_ARGS__)

#define LOG_BANNER "\r\n\r\n***********************************************\r\n"

/* Closing row for a block that wants a full box rather than just an opening
 * banner -- LOG_BANNER's two blank lines already separate it from whatever
 * came before, so the close is just the matching star row, no trailing blank:
 * the NEXT block's own LOG_BANNER supplies that separation. Print this as its
 * own SEGGER_RTT_printf(0, ...) call, never fused onto a data line -- the same
 * reason LOG_BANNER itself is; see joint_feature.c's RT block for why. */
#define LOG_BANNER_END "***********************************************\r\n"

#endif /* LOG_FORMAT_H */
