#include <mach/kmod.h>
#include <sys/types.h>

extern kern_return_t _start(kmod_info_t *ki, void *data);
extern kern_return_t _stop(kmod_info_t *ki, void *data);

extern "C" {
kmod_info_t kmod_info = {
    0, 1, (uint32_t)-1,
    "com.xiufeng-dev.AirportMarvell",
    "1.1.0",
    -1, 0, 0, 0, 0,
    (kmod_start_func_t *)_start,
    (kmod_stop_func_t *)_stop
};

kmod_start_func_t *__realmain = (kmod_start_func_t *)&_start;
kmod_stop_func_t *__antimain = (kmod_stop_func_t *)&_stop;
}
