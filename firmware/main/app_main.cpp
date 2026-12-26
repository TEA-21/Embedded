#include "runtime_tasks.hpp"
#include "self_test.hpp"
#include "virt_bridge.hpp"
#include "sdkconfig.h"

extern "C" void app_main(void) {
#if defined(CONFIG_V2V_RUN_MODE_RUNTIME)
    v2v_esp32::run_runtime_tasks();
#elif defined(CONFIG_V2V_RUN_MODE_VIRT_BRIDGE)
    v2v_esp32::run_virt_bridge();
#else
    v2v_esp32::run_self_test();
#endif
}
