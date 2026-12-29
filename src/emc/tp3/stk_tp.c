/* LinuxCNC's own planner as it is, for tp3_two.c: its functions under other names, none of them seen from outside */
#include <rtapi.h>
#undef EXPORT_SYMBOL
#define EXPORT_SYMBOL(x) extern int stk_not_exported
#define TP3_WHO stk_
#include "tp3_names.h"
#include "../tp/tp.c"
