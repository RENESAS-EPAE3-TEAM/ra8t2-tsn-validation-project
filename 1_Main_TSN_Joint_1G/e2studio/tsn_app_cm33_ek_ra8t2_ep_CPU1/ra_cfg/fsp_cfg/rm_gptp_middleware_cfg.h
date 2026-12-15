/* generated configuration header file - do not edit */
#ifndef RM_GPTP_MIDDLEWARE_CFG_H_
#define RM_GPTP_MIDDLEWARE_CFG_H_
#ifdef __cplusplus
extern "C" {
#endif

#define GPTP_MIDDLEWARE_CFG_ESWPHY_CLOCK_PERIOD (4)
#define GPTP_MIDDLEWARE_CFG_ETHPHY_CLOCK_PERIOD (8)

#define GPTP_MIDDLEWARE_CFG_LOG_ENABLE    ((0))

#if GPTP_MIDDLEWARE_CFG_LOG_ENABLE
           extern void USR_LOG_INFO(const char * string, ...);
           extern void USR_LOG_PRINT(const char * string, ...);
           extern void USR_LOG_ERROR(const char * string, ...);
           extern void USR_LOG_WARN(const char * string, ...);
           extern void USR_DEBUG_PRINT(const char * string, ...);
           //#define USR_LOG_INFO   USR_LOG_INFO
           //#define USR_LOG_PRINT  USR_LOG_PRINT
           //#define USR_LOG_ERROR  USR_LOG_ERROR
           //#define USR_LOG_WARN   USR_LOG_WARN
           //#define USR_DEBUG_PRINT  USR_DEBUG_PRINT
           #if 1 // tmp
           #include "SEGGER_RTT.h"

           #define   USR_DEBUG_PRINT(...)  SEGGER_RTT_printf(0 , __VA_ARGS__);

           #define   USR_LOG_INFO(...)                 \
                     USR_DEBUG_PRINT("\n>>Info : ");   \
                     USR_DEBUG_PRINT(__VA_ARGS__);
           #define   USR_LOG_WARN(...)                 \
                     USR_DEBUG_PRINT("\n>>Warning : ");\
                     USR_DEBUG_PRINT(__VA_ARGS__);
           #define   USR_LOG_ERROR(...)                \
                     USR_DEBUG_PRINT("\n>>Error : ");  \
                     USR_DEBUG_PRINT(__VA_ARGS__);
           #define   USR_LOG_PRINT(...)                \
                     USR_DEBUG_PRINT(__VA_ARGS__);
           #endif

           #else
#define USR_LOG_INFO(fn_, ...)
#define USR_LOG_PRINT(fn_, ...)
#define USR_LOG_ERROR(fn_, ...)
#define USR_LOG_WARN(fn_, ...)
#define USR_DEBUG_PRINT(fn_, ...)
#endif
#ifdef __cplusplus
}
#endif
#endif /* RM_GPTP_MIDDLEWARE_CFG_H_ */
