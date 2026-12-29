#ifndef TP3G_MSG_H
#define TP3G_MSG_H
/* TP3G_ERR: where the messages of the planner side go. A write to a log file waits for the disk, and the machine would wait for the calculation.
 * So the calculating thread (tp3_prod) writes into memory and the log thread writes the file, as LinuxCNC does it with its RTAPI messages (uspace_rtapi_main.cc: rtapi_msg_queue, queue_function).
 * In every other thread and in a program without a producer thread TP3G_ERR is stderr. Files of the generator never name stderr: nm of their objects shows it. */
#include <stdio.h>
FILE *tp3g_msg(void);                   /* tp3_prod.c */
#define TP3G_ERR tp3g_msg()
#endif
