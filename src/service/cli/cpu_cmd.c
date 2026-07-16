#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "service/cli/shell.h"
#include "service/cli/log/log.h"

int cpu_usage(int argc, char *argv[])
{
  (void)argc;
  (void)argv;

#if (configGENERATE_RUN_TIME_STATS == 1) && (configUSE_STATS_FORMATTING_FUNCTIONS > 0)
  static char buf[512];
  vTaskGetRunTimeStats(buf);
  logPrintln("Task            Abs Time    %% Time");
  logPrintln("------------------------------------");
  logPrintln("%s", buf);
#else
  logPrintln("CPU stats disabled. Enable in menuconfig:");
  logPrintln("  Component config -> FreeRTOS -> Kernel ->");
  logPrintln("  configUSE_TRACE_FACILITY / configGENERATE_RUN_TIME_STATS");
#endif
  return 0;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0)|SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN)|SHELL_CMD_DISABLE_RETURN,
cpu, cpu_usage, show task CPU usage);
