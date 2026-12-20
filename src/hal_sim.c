#include "hal_sim.h"

#include <string.h>

typedef struct {
    uint32_t              now_ms;
    uint32_t              soil_milli; /* 土壤湿度，单位 0.001×10%，即 1000 = 1.0（x10 单位） */
    uint8_t               pump_pwm;
    bool                  sensor_ok;
    uint32_t              tx_count;
    hal_sim_tx_callback_t tx_cb;
} hal_sim_state_t;

static hal_sim_state_t g_sim;

static bool sim_sensor_read(sensor_sample_t *out)
{
    if (!g_sim.sensor_ok || out == NULL) {
        return false;
    }
    out->air_temp_x10   = (int16_t)(220 + (int16_t)((g_sim.now_ms / 1000u) % 8u)); /* 22.0 ~ 22.7 ℃ */
    out->air_humi_x10   = (uint16_t)(620u - (g_sim.now_ms / 500u) % 5u);            /* 61.5 ~ 62.0 %RH */
    out->soil_moist_x10 = (uint16_t)(g_sim.soil_milli / 1000u);                     /* 0 ~ 1000 */
    out->light_lux      = (uint16_t)(520u + (g_sim.now_ms / 1000u) % 30u);
    return true;
}

static void sim_pump_set_pwm(uint8_t duty)
{
    g_sim.pump_pwm = (duty > 100u) ? 100u : duty;
}

static void sim_uart_send(const uint8_t *data, uint16_t len)
{
    g_sim.tx_count++;
    if (g_sim.tx_cb != NULL) {
        g_sim.tx_cb(data, len);
    }
}

static uint32_t sim_get_tick(void)
{
    return g_sim.now_ms;
}

static void sim_led_set(uint8_t on)
{
    (void)on; /* 仿真环境不接灯 */
}

static const hal_t g_hal = {
    sim_sensor_read,
    sim_pump_set_pwm,
    sim_uart_send,
    sim_get_tick,
    sim_led_set
};

void hal_sim_init(uint16_t soil_moist_x10)
{
    memset(&g_sim, 0, sizeof(g_sim));
    g_sim.soil_milli = (uint32_t)soil_moist_x10 * 1000u;
    g_sim.sensor_ok  = true;
}

const hal_t *hal_sim_get(void)
{
    return &g_hal;
}

void hal_sim_advance(uint32_t ms)
{
    g_sim.now_ms += ms;

    if (g_sim.pump_pwm > 0u) {
        /* 开泵：土壤湿度上升。满占空比时约 20（x10%）/秒 */
        g_sim.soil_milli += ((uint32_t)g_sim.pump_pwm * ms) / 5u;
        if (g_sim.soil_milli > 1000000u) {
            g_sim.soil_milli = 1000000u; /* 上限 100.0% */
        }
    } else if (g_sim.soil_milli > 0u) {
        /* 停泵：自然蒸发，很慢 */
        uint32_t dry = ms / 50u;
        g_sim.soil_milli = (dry >= g_sim.soil_milli) ? 0u : (g_sim.soil_milli - dry);
    }
}

void hal_sim_set_soil(uint16_t soil_x10)
{
    g_sim.soil_milli = (uint32_t)soil_x10 * 1000u;
}

void hal_sim_set_sensor_ok(bool ok)
{
    g_sim.sensor_ok = ok;
}

void hal_sim_set_tx_callback(hal_sim_tx_callback_t cb)
{
    g_sim.tx_cb = cb;
}

uint32_t hal_sim_time_ms(void)
{
    return g_sim.now_ms;
}

uint16_t hal_sim_soil_x10(void)
{
    return (uint16_t)(g_sim.soil_milli / 1000u);
}

uint8_t hal_sim_pump_pwm(void)
{
    return g_sim.pump_pwm;
}

uint32_t hal_sim_tx_count(void)
{
    return g_sim.tx_count;
}
