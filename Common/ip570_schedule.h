#ifndef IP570_SCHEDULE_H
#define IP570_SCHEDULE_H
/* B delays all masked-prefix arithmetic until the current input is received. */
#ifndef IP570_SCHEDULE_B
#define IP570_SCHEDULE_B 0
#endif
#ifndef IP570_SCHEDULE_REPLAY
#define IP570_SCHEDULE_REPLAY 0
#endif
#if (IP570_SCHEDULE_B || IP570_SCHEDULE_REPLAY) && !THREE_BOARD_IP570_STATE3
#error The scheduling experiment requires the three-state IP570 profile
#endif
#if IP570_SCHEDULE_B && !IP570_SCHEDULE_REPLAY
#error Schedule B is supported only with motor-disabled replay
#endif
#endif
