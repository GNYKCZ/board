/* Last modified: 2026-11-07 13:50:09 UTC+8. */
#ifndef SECURE_CONTROL_THREE_RUN_CONFIG_H
#define SECURE_CONTROL_THREE_RUN_CONFIG_H

/* Set to 0 in all three projects to rebuild the original 24-step regression. */
#ifndef THREE_BOARD_LONG_RUN
#define THREE_BOARD_LONG_RUN 1
#endif
#ifndef THREE_BOARD_IP570
#define THREE_BOARD_IP570 0
#endif
#ifndef THREE_BOARD_IP570_SHADOW
#define THREE_BOARD_IP570_SHADOW 0
#endif
#ifndef THREE_BOARD_IP570_DRIVE
#define THREE_BOARD_IP570_DRIVE 0
#endif
#if THREE_BOARD_IP570_DRIVE && !THREE_BOARD_IP570_SHADOW
#error Drive mode requires the live-input IP570 controller
#endif
#define IP570_DRIVE_WARMUP_STEPS 0U
#if THREE_BOARD_IP570_SHADOW && !THREE_BOARD_IP570
#error Shadow validation requires the IP570 controller
#endif
#if THREE_BOARD_IP570 && !THREE_BOARD_LONG_RUN
#error The IP570 public fixture requires the 4096-step configuration
#endif

#if THREE_BOARD_LONG_RUN
#define THREE_RUN_STEPS 4096U
#else
#define THREE_RUN_STEPS 24U
#endif
#define THREE_INPUT_STEPS 24U
#define THREE_RECORD_STEPS 24U

#endif
