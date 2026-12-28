// Why the board restarted, kept over the restart: the console is a UART that is not wired out.
#include "last_reset.hpp"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_private/panic_internal.h"
#include "riscv/rvruntime-frames.h"
#include <cstring>
namespace {
struct Kept {uint32_t magic,core,cause,mepc,ra,sp,mtval;char task[16],reason[48];};
RTC_NOINIT_ATTR Kept kept;
constexpr uint32_t valid=0x50414e31;
Kept last;
}
extern "C" char *pcTaskGetName(void *);
extern "C" void __real_esp_panic_handler(panic_info_t *info);
extern "C" void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info) {
    kept.magic=0;kept.core=uint32_t(info->core);kept.mepc=uint32_t(reinterpret_cast<uintptr_t>(info->addr));kept.cause=kept.ra=kept.sp=kept.mtval=0;
    if(const auto *f=static_cast<const RvExcFrame *>(info->frame)) {kept.cause=f->mcause;kept.mepc=f->mepc;kept.ra=f->ra;kept.sp=f->sp;kept.mtval=f->mtval;}
    const char *reason=info->reason?info->reason:info->description?info->description:"?";
    unsigned i=0;for(;i+1<sizeof kept.reason && reason[i];++i)kept.reason[i]=reason[i];
    kept.reason[i]=0;
    const char *task=pcTaskGetName(nullptr);
    for(i=0;i+1<sizeof kept.task && task && task[i];++i)kept.task[i]=task[i];
    kept.task[i]=0;kept.magic=valid;
    __real_esp_panic_handler(info);
}
namespace last_reset {
void load() {if(kept.magic==valid)last=kept;kept.magic=0;}
void add(cJSON *d) {
    static constexpr const char *names[]={"unknown","power_on","external","software","panic","interrupt_watchdog","task_watchdog","other_watchdog","deep_sleep","brownout","sdio","usb","jtag","efuse","power_glitch","cpu_lockup"};
    const unsigned r=unsigned(esp_reset_reason());
    cJSON_AddStringToObject(d,"reset_reason",r<sizeof names/sizeof *names?names[r]:"unknown");
    if(last.magic!=valid)return;
    auto *p=cJSON_AddObjectToObject(d,"last_panic");char hex[12];
    const auto add_hex=[&](const char *key,uint32_t v) {std::snprintf(hex,sizeof hex,"0x%08lx",(unsigned long)v);cJSON_AddStringToObject(p,key,hex);};
    cJSON_AddStringToObject(p,"reason",last.reason);cJSON_AddStringToObject(p,"task",last.task);cJSON_AddNumberToObject(p,"core",last.core);
    add_hex("cause",last.cause);add_hex("pc",last.mepc);add_hex("ra",last.ra);add_hex("sp",last.sp);add_hex("address",last.mtval);
}
}
