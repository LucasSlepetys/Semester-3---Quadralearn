//AI-only clock advanced by the host test.
#include <stdint.h>
extern uint64_t ai_now_us;
inline int64_t esp_timer_get_time(void) { return (int64_t)ai_now_us; }
