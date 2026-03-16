io=uart
PMSIS_OS = freertos

APP         = cf_mapping
APP_SRCS   += cf_mapping.c
APP_SRCS   += frontier.c 
APP_SRCS   += map.c
APP_SRCS   += /module/lib/cpx/src/com.c
APP_SRCS   += /module/lib/cpx/src/cpx.c
APP_INC     = /module/lib/cpx/inc

APP_CFLAGS += -O3 -g
APP_CFLAGS += -DconfigUSE_TIMERS=1
APP_CFLAGS += -DINCLUDE_xTimerPendFunctionCall=1

APP_LDFLAGS += -lm

include $(RULES_DIR)/pmsis_rules.mk