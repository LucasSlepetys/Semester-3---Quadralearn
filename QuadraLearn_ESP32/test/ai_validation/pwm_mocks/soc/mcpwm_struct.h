//AI-only generator fields; no real peripheral address.
#ifndef AI_PWM_STRUCT_H
#define AI_PWM_STRUCT_H
#include <stdint.h>
struct TestGenerator { uint32_t gen_utez; uint32_t compare_action; };
struct TestOperator { TestGenerator generator[2]; };
typedef volatile struct TestMcpwmDevice { TestOperator operators[3]; } mcpwm_dev_t;
extern mcpwm_dev_t MCPWM0,MCPWM1;
#endif
