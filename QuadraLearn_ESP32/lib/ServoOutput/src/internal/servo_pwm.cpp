/*
 * ESP32-S3 hardware PWM: twelve outputs on six shared 50 Hz timers.
 * Preload a pulse while LOW; enable only after its compare value has latched.
 * Explicit shutdown prevents new rises, finishes active pulses, then leaves LOW.
 * Deadlines return to the application; there are no delays or feedback decisions.
 */
#include "servo_pwm.h"
#include <driver/mcpwm.h>
#include <driver/gpio.h>
#include <soc/mcpwm_struct.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <string.h>

//Hardware settling: one 20 ms period plus margin; not a movement speed setting.
static const uint64_t PREPARE_US = 25000, SHUTDOWN_US = 21000;
static int pins[12], usable[12], prepared[12], timer_ready[6];
static PwmChannelState states[12];
static uint64_t prepared_at[12], disable_at;
static int shutting_down;

static int index_ok(int n) { return n >= 0 && n < 12; }
static mcpwm_unit_t unit(int n) { return (mcpwm_unit_t)(n/6); }
static mcpwm_timer_t timer(int n) { return (mcpwm_timer_t)((n%6)/2); }
static mcpwm_generator_t generator(int n) { return (mcpwm_generator_t)(n%2); }

static int hold_low(int n)
{
    //Preload the GPIO latch before disconnecting PWM; do not float/reset the pin.
    gpio_num_t pin = (gpio_num_t)pins[n];
    int ok = gpio_set_level(pin, 0) == ESP_OK;
    esp_rom_gpio_pad_select_gpio(pin);
    esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    if (gpio_set_direction(pin, GPIO_MODE_OUTPUT) != ESP_OK) ok = 0;
    return ok;
}

int servo_pwm_initialize(const int gpio[LEG_COUNT][JOINT_COUNT], unsigned int frequency_hz)
{
    memset(prepared, 0, sizeof(prepared));
    shutting_down = 0;
    int ok = gpio && frequency_hz == 50;
    for (int n=0; n<12; n++) {
        pins[n] = gpio ? gpio[n/3][n%3] : -1;
        usable[n] = gpio && GPIO_IS_VALID_OUTPUT_GPIO(pins[n]);
        for (int k=0; gpio && k<12; k++)
            if (k!=n && pins[n]==gpio[k/3][k%3]) usable[n]=0;
        states[n] = usable[n] && hold_low(n) ? CHANNEL_DISABLED : CHANNEL_UNKNOWN;
        if (states[n]!=CHANNEL_DISABLED) ok=0;
    }
    return ok;
}

int servo_pwm_pin_usable(int n) { return index_ok(n) && usable[n]; }

int servo_pwm_prepare(int n, unsigned int pulse_us, uint64_t now_us)
{
    if (!servo_pwm_pin_usable(n) || states[n]!=CHANNEL_DISABLED || shutting_down
        || !pulse_us || pulse_us>=20000) return 0;
    prepared[n]=0;
    if (!timer_ready[n/2]) {
        mcpwm_config_t config = {};
        config.frequency=50;
        config.duty_mode=MCPWM_DUTY_MODE_0;
        config.counter_mode=MCPWM_UP_COUNTER;
        if (mcpwm_init(unit(n), timer(n), &config)!=ESP_OK) return 0;
        timer_ready[n/2]=1; //Never restart a timer shared with another output.
    }
    if (mcpwm_set_signal_low(unit(n), timer(n), generator(n))!=ESP_OK) return 0;
    if (mcpwm_set_duty_in_us(unit(n), timer(n), generator(n), pulse_us)!=ESP_OK) return 0;
    prepared[n]=1;
    prepared_at[n]=now_us;
    return 1;
}

int servo_pwm_ready(int n, uint64_t now_us)
{
    return index_ok(n) && prepared[n] && now_us>=prepared_at[n]
        && now_us-prepared_at[n]>=PREPARE_US;
}

int servo_pwm_enable(int n)
{
    if (!index_ok(n) || !prepared[n] || shutting_down || states[n]!=CHANNEL_DISABLED) return 0;
    if (mcpwm_gpio_init(unit(n), (mcpwm_io_signals_t)(n%6), pins[n])!=ESP_OK
        || mcpwm_set_duty_type(unit(n), timer(n), generator(n), MCPWM_DUTY_MODE_0)!=ESP_OK) {
        states[n]=CHANNEL_UNKNOWN; //Do not invent a successful hold or automatic disable.
        return 0;
    }
    states[n]=CHANNEL_ENABLED;
    prepared[n]=0;
    return 1;
}

int servo_pwm_write(int n, unsigned int pulse_us)
{
    if (!index_ok(n) || states[n]!=CHANNEL_ENABLED || shutting_down || !pulse_us || pulse_us>=20000) return 0;
    if (mcpwm_set_duty_in_us(unit(n), timer(n), generator(n), pulse_us)!=ESP_OK) {
        states[n]=CHANNEL_UNKNOWN;
        return 0;
    }
    return 1;
}

void servo_pwm_cancel_preparation(void) { memset(prepared, 0, sizeof(prepared)); }

//Do not force a partly emitted pulse LOW; remove only future rising edges.
void servo_pwm_begin_disable(uint64_t now_us)
{
    if (shutting_down) return;
    servo_pwm_cancel_preparation();
    for (int n=0; n<12; n++) if (timer_ready[n/2]) {
        mcpwm_dev_t *device = n<6 ? &MCPWM0 : &MCPWM1;
        device->operators[(n%6)/2].generator[n%2].gen_utez=1; //S3: LOW at timer zero.
    }
    disable_at=now_us;
    shutting_down=1;
}

void servo_pwm_update(uint64_t now_us)
{
    if (!shutting_down || now_us<disable_at || now_us-disable_at<SHUTDOWN_US) return;
    for (int n=0; n<12; n++)
        states[n]=usable[n] && hold_low(n) ? CHANNEL_DISABLED : CHANNEL_UNKNOWN;
    shutting_down=0;
}

int servo_pwm_disabling(void) { return shutting_down; }
PwmChannelState servo_pwm_state(int n) { return index_ok(n) ? states[n] : CHANNEL_UNKNOWN; }
