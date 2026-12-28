// lidarbot_base: open firmware for the Yahboom MicroROS V2 control board (ESP32-S3).
//
// Connects to the micro-ROS agent over Wi-Fi with the settings Yahboom's firmware saved (network,
// agent IP/port, ROS domain). Same topics and frames as Yahboom's firmware, plus battery current:
//   publishes   /imu            sensor_msgs/Imu           50 Hz  imu_frame, x forward, y left, z up
//               /odom_raw       nav_msgs/Odometry         25 Hz  odom -> base_footprint, from the encoders
//               /scan           sensor_msgs/LaserScan     ~6 Hz  laser_frame, 667 points, 0 = no echo
//               /ptz_angle      geometry_msgs/Vector3     10 Hz  pan (x), tilt (y) in degrees, as commanded
//               /battery        std_msgs/Float32           5 Hz  pack volts
//               /power          sensor_msgs/BatteryState   5 Hz  INA228: voltage, current, temperature
//               /power_used_wh  std_msgs/Float32           5 Hz  energy drawn from the pack since boot
//               /joy            sensor_msgs/Joy           25 Hz  the gamepad, while its receiver is plugged in:
//                               axes [lx, ly, rx, ry, l2, r2, dpad x, dpad y] (x right +, y up +, triggers 0..1),
//                               buttons in gamepad.h order (cross, circle, -, square, triangle, -, L1, R1, ...)
//   subscribes  /cmd_vel        geometry_msgs/Twist              stops after 0.5 s without a command
//               /cmd_ptz_angle  geometry_msgs/Vector3            pan -90..90, tilt -90..20 degrees
//               /beep           std_msgs/UInt16                  milliseconds
// Gamepad (receiver in the board's USB-A port; works without ROS): hold L1 and drive with the left
// stick (up/down: forward/back, left/right: turn), L1+R1 for full speed. While L1 is held /cmd_vel
// is ignored; let go and the wheels stop until the next /cmd_vel. The right stick aims the camera
// (any time, no L1 needed; it stays where you leave it), Select centres it, Start beeps.
// OLED: volts and amps on top, connection state below. LEDs: blue blinks while looking for the
// agent, green while connected. One beep when the agent connects. Keep the robot still for the
// first 2 s after power-on (gyro bias).
// Serial console (115200): "batt sim <volts>" / "batt sim off" tests the low-battery guard.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "drive.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ina228.h"
#include "lidar.h"
#include "net.h"
#include "nvs_flash.h"
#include "oled.h"
#include "qmi8658.h"

#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/battery_state.h>
#include "battery_guard.h"
#include "commands.h"
#include "esp_system.h"
#include "gamepad.h"
#include "transport.h"
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joy.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/u_int16.h>
#include <std_msgs/msg/u_int8.h>

static const char *TAG = "base";

#define SHUNT_OHMS 0.002
#define IMU_HZ 200
#define LOOP_MS 20             // ROS loop: /imu every loop (50 Hz)
#define ODOM_DIV 2             // /odom_raw every 2nd loop (25 Hz)
#define PTZ_DIV 5              // /ptz_angle every 5th loop (10 Hz)
#define POWER_PERIOD_MS 200    // 5 Hz
#define RESYNC_PERIOD_US (60LL * 1000000)
// Session check: the agent answers pings even when it no longer knows this client (agent restarted,
// or it dropped the session), so a ping alone left the board showing "ROS OK" with nothing reaching
// ROS until a reset (the "board silent, still on USB" drops, 2026-12-20..22). /battery_guard (1 byte,
// 5 Hz) is published reliably and waits up to GUARD_CONFIRM_MS for the agent's acknowledgement, which
// only comes inside a live session: GUARD_FAILS unconfirmed in a row (2 s) and the board sets its
// session up again. (A time sync every second did the same job but now and then left the clock
// garbled, /imu stamps 17 years off, and the agent crashed once; the sync is back to every 60 s.)
#define GUARD_CONFIRM_MS 100
#define GUARD_FAILS 10
#define SCAN_TIMEOUT_MS 200    // don't let a reliable /scan publish stall the loop
#define TILT_MAX 20.0          // Yahboom's limit for S2
#define TILT_LEVEL -40.0       // camera level (measured 2026-11-12)
#define JOY_DIV 2              // /joy every 2nd loop (25 Hz)
#define WHEEL_STILL_MPS 0.01   // both wheels under this: parked, for the gyro bias (one count per 10 ms is 0.016)
// Gamepad driving (L1 held). Full speed (L1 + R1) is MAX_WHEEL_SPEED; turning is scaled with it.
#define PAD_V 0.25             // m/s
#define PAD_W 2.0              // rad/s
#define PAD_V_FAST 0.6
#define PAD_W_FAST 3.5
#define PAD_DEADZONE 0.10      // stick travel that counts as centred
#define PAD_PTZ_DEG_S 90.0     // camera speed with the right stick fully over

// ---------- shared sensor state (written by the sensor task, read by the ROS task) ----------
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_state_t s_imu;
static bool s_imu_ok, s_imu_fresh;
static ina228_reading_t s_power;
static bool s_power_ok;
static double s_adc_v;
static bool s_has_ina;
static volatile bool s_ros_up;
static transport_kind_t s_transport;   // decided once in app_main
static uint32_t s_pub_fail;   // failed publishes, logged with the status
static int s_guard_unconfirmed;     // /battery_guard publishes in a row the agent didn't acknowledge
static uint32_t s_session_resets;   // sessions set up again after the agent stopped knowing this one
static volatile batt_state_t s_batt_state = BATT_NO_PACK;   // for the OLED and log
static double s_pan = 0, s_tilt = TILT_LEVEL;
static volatile bool s_pad_driving;

// ---------- outputs ----------
static void out_low(int pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
}

static void servo_set(int ch, double deg) {   // 50 Hz, 14-bit; -90..90 deg = 500..2500 us
    double us = 1500.0 + deg / 90.0 * 1000.0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (uint32_t)(us / 20000.0 * 16383));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static void servos_start(void) {
    ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
                             .timer_num = LEDC_TIMER_1, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    const int pins[2] = {PIN_SERVO_PAN, PIN_SERVO_TILT};
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {.gpio_num = pins[i], .speed_mode = LEDC_LOW_SPEED_MODE, .channel = 4 + i,
                                   .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0};
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
    servo_set(4, s_pan);
    servo_set(5, s_tilt);
}

static esp_timer_handle_t s_beep_timer;
static void beep_off(void *arg) { ledc_stop(LEDC_LOW_SPEED_MODE, 6, 0); }

static void beep_start(void) {
    ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
                             .timer_num = LEDC_TIMER_2, .freq_hz = 2700, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {.gpio_num = PIN_BUZZER, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = 6,
                               .timer_sel = LEDC_TIMER_2, .duty = 0, .hpoint = 0};
    ESP_ERROR_CHECK(ledc_channel_config(&c));
    esp_timer_create_args_t a = {.callback = beep_off, .name = "beep"};
    ESP_ERROR_CHECK(esp_timer_create(&a, &s_beep_timer));
}

static void beep(int ms) {   // non-blocking: a timer switches it off
    if (ms <= 0) return;
    if (ms > 5000) ms = 5000;
    esp_timer_stop(s_beep_timer);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, 6, 512);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, 6);
    esp_timer_start_once(s_beep_timer, ms * 1000LL);
}

// ---------- sensor task: IMU at 200 Hz, power every 200 ms ----------
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cal;

static double battery_adc(void) {
    int raw = 0, mv = 0;
    if (adc_oneshot_read(s_adc, ADC_CHANNEL_2, &raw) != ESP_OK) return NAN;
    if (s_cal) adc_cali_raw_to_voltage(s_cal, raw, &mv);
    return mv / 1000.0 * 4.03;   // divider from Yahboom's sample, checked against the INA228
}

// Low-battery guard (battery_guard.c): beeps, and below the critical level stops the lidar motor
// and the wheels. The same loads stop while the main switch is off (rail_t). Runs here, not in
// the ROS task, so it works without Wi-Fi or the agent.
static volatile bool s_rail_on = true;

static void apply_loads(bool stop, bool *loads_stopped) {
    if (stop == *loads_stopped) return;
    *loads_stopped = stop;
    drive_inhibit(stop);
    lidar_motor(!stop);
}

static void rail_check(rail_t *r, double adc_v) {
    bool before = r->on;
    rail_update(r, adc_v);
    s_rail_on = r->on;
    if (r->on != before) ESP_LOGW(TAG, "main switch %s (rail %.2f V)", r->on ? "on" : "off", adc_v);
}

static void battery_check(batt_guard_t *g, double volts, double amps) {
    batt_state_t before = g->state;
    batt_guard_update(g, volts, amps);
    s_batt_state = g->state;
    if (g->state != before)
        ESP_LOGW(TAG, "battery %s -> %s (%.2f V at %.2f A, %.2f V resting)", batt_state_name(before),
                 batt_state_name(g->state), volts, amps, g->rest_v);
    if (g->beep) beep(g->beep_ms);
}

// ---------- battery test mode: "batt sim <volts>" / "batt sim off" on the serial console ----------
static portMUX_TYPE s_sim_lock = portMUX_INITIALIZER_UNLOCKED;
static double s_sim_v;
static int64_t s_sim_until_us;   // 0: off

static bool sim_volts(double *v) {
    bool on;
    taskENTER_CRITICAL(&s_sim_lock);
    on = s_sim_until_us != 0 && esp_timer_get_time() < s_sim_until_us;
    if (on) *v = s_sim_v;
    taskEXIT_CRITICAL(&s_sim_lock);
    return on;
}

static void sim_set(bool on, double v) {
    taskENTER_CRITICAL(&s_sim_lock);
    s_sim_v = v;
    s_sim_until_us = on ? esp_timer_get_time() + (int64_t)BATT_SIM_MAX_S * 1000000 : 0;
    taskEXIT_CRITICAL(&s_sim_lock);
    if (on) ESP_LOGW(TAG, "battery test mode: %.2f V for up to %d s", v, BATT_SIM_MAX_S);
    else ESP_LOGW(TAG, "battery test mode off");
}

// "transport serial|udp" (saved, then restart) and "agent <ip> <port>" (saved for the next boot).
static void settings_command(cmd_t c) {
    if (c.kind == CMD_TRANSPORT_UDP || c.kind == CMD_TRANSPORT_SERIAL) {
        transport_kind_t k = c.kind == CMD_TRANSPORT_SERIAL ? TRANSPORT_SERIAL : TRANSPORT_UDP;
        esp_err_t err = transport_save(k);
        if (err != ESP_OK) { ESP_LOGE(TAG, "could not save the transport: %s", esp_err_to_name(err)); return; }
        ESP_LOGW(TAG, "transport %s saved; restarting%s", transport_name(k),
                 k == TRANSPORT_SERIAL ? " (logs go quiet; hold KEY at power-on for UDP)" : "");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (c.kind == CMD_AGENT) {
        esp_err_t err = net_save_agent(c.ip, c.port);
        if (err != ESP_OK) ESP_LOGE(TAG, "could not save the agent: %s", esp_err_to_name(err));
        else ESP_LOGW(TAG, "agent %u.%u.%u.%u:%u saved; used from the next restart",
                      c.ip[0], c.ip[1], c.ip[2], c.ip[3], c.port);
    }
}

static void console_task(void *arg) {
    char line[48];
    size_t n = 0;
    for (;;) {
        uint8_t c;
        if (uart_read_bytes(UART_NUM_0, &c, 1, portMAX_DELAY) != 1) continue;
        if (c != '\n' && c != '\r') {
            if (n < sizeof line - 1) line[n++] = (char)c;
            else n = sizeof line;               // too long: drop the whole line
            continue;
        }
        if (n > 0 && n < sizeof line) {
            line[n] = 0;
            double v;
            batt_cmd_t cmd = batt_parse_cmd(line, &v);
            if (cmd == BATT_CMD_SIM) sim_set(true, v);
            else if (cmd == BATT_CMD_SIM_OFF) sim_set(false, 0);
            else settings_command(cmd_parse(line));
        }
        n = 0;
    }
}

static void console_start(void) {
    // RX only: logging keeps writing to UART0 directly. A failure just means no test mode.
    esp_err_t err = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    if (err != ESP_OK) { ESP_LOGW(TAG, "console input off: %s", esp_err_to_name(err)); return; }
    xTaskCreatePinnedToCore(console_task, "console", 3072, NULL, 1, NULL, 1);
}

// I2C bus recovery: if a device holds SDA low (the ESP32 was reset in the middle of a read), clock
// SCL until it lets go, then send a STOP. Runs before the bus driver takes the pins.
static void i2c_unstick(int sda, int scl) {
    gpio_config_t c = {.pin_bit_mask = (1ULL << sda) | (1ULL << scl), .mode = GPIO_MODE_INPUT_OUTPUT_OD,
                       .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&c);
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(10);
    int pulses = 0;
    for (; pulses < 16 && !gpio_get_level(sda); pulses++) {
        gpio_set_level(scl, 0); esp_rom_delay_us(10);
        gpio_set_level(scl, 1); esp_rom_delay_us(10);
    }
    gpio_set_level(sda, 0); esp_rom_delay_us(10);       // STOP: SDA rises while SCL is high
    gpio_set_level(scl, 1); esp_rom_delay_us(10);
    gpio_set_level(sda, 1); esp_rom_delay_us(10);
    if (pulses) ESP_LOGW(TAG, "i2c on %d/%d: SDA was held low, freed after %d clocks", sda, scl, pulses);
    gpio_reset_pin(sda);
    gpio_reset_pin(scl);
}

static void sensor_task(void *arg) {
    bool imu = (bool)(intptr_t)arg;
    TickType_t last = xTaskGetTickCount();
    int64_t prev = esp_timer_get_time(), next_power = 0;
    batt_guard_t batt;
    batt_guard_init(&batt);
    rail_t rail;
    rail_init(&rail);
    bool loads_stopped = false;
    double logged_bias_z = 0.0;                // logs the start-up bias too if it's over 0.25 deg/s
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (imu) {
            imu_state_t st;
            drive_state_t dr = drive_state();
            bool still = fabs(dr.wheel_l) < WHEEL_STILL_MPS && fabs(dr.wheel_r) < WHEEL_STILL_MPS;
            bool ok = qmi8658_update((now - prev) / 1e6, still, &st);
            if (ok && fabs(st.bias_z - logged_bias_z) > 0.25 * M_PI / 180.0) {
                ESP_LOGI(TAG, "gyro z bias now %.2f deg/s (re-learned while parked)", st.bias_z * 180 / M_PI);
                logged_bias_z = st.bias_z;
            }
            taskENTER_CRITICAL(&s_lock);
            if (ok) { s_imu = st; s_imu_fresh = true; }
            s_imu_ok = ok;
            taskEXIT_CRITICAL(&s_lock);
        }
        prev = now;
        if (now >= next_power) {
            next_power = now + POWER_PERIOD_MS * 1000;
            ina228_reading_t p;
            bool ok = s_has_ina && ina228_read(&p);
            double adc = battery_adc();
            taskENTER_CRITICAL(&s_lock);
            if (ok) s_power = p;
            s_power_ok = ok;
            s_adc_v = adc;
            taskEXIT_CRITICAL(&s_lock);
            double sim;
            if (sim_volts(&sim)) battery_check(&batt, sim, 0.0);
            else battery_check(&batt, ok ? p.bus_v : adc, ok ? p.current_a : 0.0);
            rail_check(&rail, adc);
            apply_loads(batt.stop_loads || !rail.on, &loads_stopped);
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / IMU_HZ));
    }
}

// ---------- status task: OLED, LEDs, a log line every 10 s ----------
static uint32_t s_scans;
static lidar_scan_t s_scan_status;   // last scan's counters, for the log

static void status_task(void *arg) {
    char top[24], bottom[24];
    for (int i = 0;; i++) {
        ina228_reading_t p;
        bool pok;
        double adc;
        taskENTER_CRITICAL(&s_lock);
        p = s_power; pok = s_power_ok; adc = s_adc_v;
        taskEXIT_CRITICAL(&s_lock);
        double sim;
        if (sim_volts(&sim)) snprintf(top, sizeof top, "SIM %.2fV", sim);
        else if (pok) snprintf(top, sizeof top, "%.2fV %.2fA", p.bus_v, p.current_a);
        else snprintf(top, sizeof top, "%.2fV", adc);
        if (!s_rail_on) snprintf(bottom, sizeof bottom, "SWITCH OFF");
        else if (s_batt_state == BATT_CRITICAL) snprintf(bottom, sizeof bottom, "BATT CRITICAL");
        else if (s_batt_state == BATT_LOW) snprintf(bottom, sizeof bottom, "BATT LOW");
        else if (s_pad_driving) snprintf(bottom, sizeof bottom, "GAMEPAD DRIVE");
        else if (s_ros_up) snprintf(bottom, sizeof bottom, "ROS OK %.1fW", pok ? p.power_w : 0.0);
        else if (s_transport == TRANSPORT_SERIAL) snprintf(bottom, sizeof bottom, "AGENT USB...");
        else if (net_wifi_up()) snprintf(bottom, sizeof bottom, "AGENT WIFI...");
        else snprintf(bottom, sizeof bottom, "WIFI...");
        oled_lines(top, bottom);
        if (i % 20 == 0) {
            drive_state_t d = drive_state();
            gamepad_t g = gamepad_get();
            ESP_LOGI(TAG, "%s | %s | wifi %d dBm | ros %s, %lu failed publishes, %lu session resets | gamepad %s, %lu reports | "
                     "wheels %.2f %.2f m/s | lidar %.1f Hz, %lu scans, %lu/%lu bad packets",
                     top, bottom, net_wifi_rssi(), s_ros_up ? "up" : "down", (unsigned long)s_pub_fail,
                     (unsigned long)s_session_resets, g.present ? "on" : "none", (unsigned long)g.reports,
                     d.wheel_l, d.wheel_r, s_scan_status.scan_hz, (unsigned long)s_scans,
                     (unsigned long)s_scan_status.bad_packets,
                     (unsigned long)(s_scan_status.good_packets + s_scan_status.bad_packets));
        }
        gpio_set_level(PIN_LED_GREEN, s_ros_up);
        gpio_set_level(PIN_LED_BLUE, !s_ros_up && (i & 1));
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// ---------- gamepad task: 50 Hz, independent of ROS ----------
static float pad_shape(float a) {   // deadzone, then 0..1 again
    if (fabsf(a) < PAD_DEADZONE) return 0;
    return copysignf((fabsf(a) - PAD_DEADZONE) / (1 - PAD_DEADZONE), a);
}

static void ptz_set(double pan, double tilt) {
    s_pan = fmax(-90.0, fmin(90.0, pan));
    s_tilt = fmax(-90.0, fmin(TILT_MAX, tilt));
    servo_set(4, s_pan);
    servo_set(5, s_tilt);
}

static void gamepad_task(void *arg) {
    bool driving = false, was_present = false;
    uint16_t prev = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        gamepad_t g = gamepad_get();
        if (g.present != was_present) {
            ESP_LOGI(TAG, "gamepad %s", g.present ? "present" : "gone");
            if (g.present) beep(40);
            was_present = g.present;
        }
        // Deadman: only while L1 is held. Released, lost or unplugged: stop, back to /cmd_vel.
        if (g.present && (g.buttons & GP_L1)) {
            bool fast = g.buttons & GP_R1;
            drive_manual(pad_shape(g.ly) * (fast ? PAD_V_FAST : PAD_V),
                         -pad_shape(g.lx) * (fast ? PAD_W_FAST : PAD_W));   // stick right = turn right
            driving = true;
        } else if (driving) {
            drive_manual_end();
            driving = false;
        }
        s_pad_driving = driving;
        if (g.present && s_rail_on) {
            // Right stick: speed, not position, so the camera holds its aim when let go.
            double step = PAD_PTZ_DEG_S * 0.02, pan = s_pan, tilt = s_tilt;
            pan -= pad_shape(g.rx) * step;                       // pan negative turns right
            tilt += pad_shape(g.ry) * step;
            if ((g.buttons & GP_SELECT) && !(prev & GP_SELECT)) { pan = 0; tilt = TILT_LEVEL; }
            if (pan != s_pan || tilt != s_tilt) ptz_set(pan, tilt);
        }
        if ((g.buttons & GP_START) && !(prev & GP_START)) beep(150);
        prev = g.buttons;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

// ---------- micro-ROS ----------
#define DISCARD(x) do { rcl_ret_t discarded_ = (x); (void)discarded_; } while (0)
#define CHECK(x) do { rcl_ret_t rc = (x); if (rc != RCL_RET_OK) { ESP_LOGW(TAG, "%s failed: %d", #x, (int)rc); return false; } } while (0)
#define STR(field, buf) do { (field).data = (buf); (field).size = strlen(buf); (field).capacity = sizeof(buf); } while (0)

static rcl_allocator_t s_alloc;
static rcl_init_options_t s_init_opts;
static rclc_support_t s_support;
static rcl_node_t s_node;
static rclc_executor_t s_exec;
static rcl_publisher_t s_pub_imu, s_pub_battery, s_pub_power, s_pub_used, s_pub_odom, s_pub_scan, s_pub_ptz, s_pub_guard,
    s_pub_rail, s_pub_joy;
static sensor_msgs__msg__Joy s_joy_msg;
static float s_joy_axes[8];
static int32_t s_joy_buttons[GP_BUTTONS];
static char s_joy_frame[] = "gamepad";
static rcl_subscription_t s_sub_cmd, s_sub_ptz, s_sub_beep, s_sub_sim;
static sensor_msgs__msg__Imu s_imu_msg;
static sensor_msgs__msg__BatteryState s_power_msg;
static nav_msgs__msg__Odometry s_odom_msg;
static sensor_msgs__msg__LaserScan s_scan_msg;
static std_msgs__msg__Float32 s_f32;
static geometry_msgs__msg__Vector3 s_ptz_msg;
static geometry_msgs__msg__Twist s_cmd_in;
static geometry_msgs__msg__Vector3 s_ptz_in;
static std_msgs__msg__UInt16 s_beep_in;
static std_msgs__msg__UInt8 s_guard_msg;
static std_msgs__msg__Float32 s_sim_in;
static float s_ranges[SCAN_POINTS];
static lidar_scan_t s_scan;
static uint32_t s_scan_seq;
static char s_imu_frame[] = "imu_frame";
static char s_odom_frame[] = "odom";
static char s_base_frame[] = "base_footprint";
static char s_laser_frame[] = "laser_frame";
static char s_location[] = "main board INA228, battery output";

static void on_cmd_vel(const void *m) {
    const geometry_msgs__msg__Twist *t = m;
    drive_command(t->linear.x, t->angular.z);
}

static void on_ptz(const void *m) {
    const geometry_msgs__msg__Vector3 *v = m;
    if (!s_rail_on) return;   // switched off: servo current would come through the Pi's USB port
    ptz_set(v->x, v->y);
}

static void on_beep(const void *m) { beep(((const std_msgs__msg__UInt16 *)m)->data); }

// /battery_sim: the console's "batt sim" as a topic (the console is off in serial mode).
// Volts inside the test range start or change it, anything else (0) ends it.
static void on_battery_sim(const void *m) {
    double v = ((const std_msgs__msg__Float32 *)m)->data;
    if (v > BATT_SIM_MIN_V && v < BATT_SIM_MAX_V) sim_set(true, v);
    else sim_set(false, 0);
}

static bool ros_create(void) {
    memset(&s_support, 0, sizeof s_support);
    s_node = rcl_get_zero_initialized_node();
    rcl_publisher_t *pubs[] = {&s_pub_imu, &s_pub_battery, &s_pub_power, &s_pub_used, &s_pub_odom, &s_pub_scan, &s_pub_ptz,
                              &s_pub_guard, &s_pub_rail, &s_pub_joy};
    for (size_t i = 0; i < sizeof pubs / sizeof pubs[0]; i++) *pubs[i] = rcl_get_zero_initialized_publisher();
    s_sub_cmd = rcl_get_zero_initialized_subscription();
    s_sub_ptz = rcl_get_zero_initialized_subscription();
    s_sub_beep = rcl_get_zero_initialized_subscription();
    s_sub_sim = rcl_get_zero_initialized_subscription();
    s_exec = rclc_executor_get_zero_initialized_executor();

    CHECK(rclc_support_init_with_options(&s_support, 0, NULL, &s_init_opts, &s_alloc));
    CHECK(rclc_node_init_default(&s_node, "lidarbot_base", "", &s_support));
    CHECK(rclc_publisher_init_best_effort(&s_pub_imu, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu"));
    CHECK(rclc_publisher_init_best_effort(&s_pub_odom, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom_raw"));
    // A scan (about 2.7 KB) is bigger than one packet; only reliable streams can split it up.
    CHECK(rclc_publisher_init_default(&s_pub_scan, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));
    // Over serial the acknowledgement takes tens of ms (a scan alone is 30 ms on the wire), and
    // waiting for it held the 20 ms loop back (/imu 42 Hz instead of 50). With 0 the scan is
    // still queued and resent until acknowledged by the session's later runs; the publish just
    // reports "not confirmed yet", which counts in s_pub_fail.
    int scan_timeout = s_transport == TRANSPORT_SERIAL ? 0 : SCAN_TIMEOUT_MS;
    if (rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub_scan), scan_timeout) != RMW_RET_OK)
        ESP_LOGW(TAG, "could not set the /scan publish timeout");
    CHECK(rclc_publisher_init_best_effort(&s_pub_ptz, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "ptz_angle"));
    CHECK(rclc_publisher_init_best_effort(&s_pub_battery, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "battery"));
    CHECK(rclc_publisher_init_best_effort(&s_pub_power, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState), "power"));
    CHECK(rclc_publisher_init_best_effort(&s_pub_used, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "power_used_wh"));
    // Battery guard state (batt_state_t: 0 no pack, 1 OK, 2 LOW, 3 CRITICAL), with /power.
    CHECK(rclc_publisher_init_default(&s_pub_guard, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "battery_guard"));
    if (rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub_guard), GUARD_CONFIRM_MS) != RMW_RET_OK)
        ESP_LOGW(TAG, "could not set the /battery_guard confirm timeout");   // reliable: the session check
    // The switched rail (board battery sense): about pack volts with the main switch on, low when off.
    CHECK(rclc_publisher_init_best_effort(&s_pub_rail, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "rail_voltage"));
    CHECK(rclc_publisher_init_best_effort(&s_pub_joy, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Joy), "joy"));
    // Best-effort subscriptions match both reliable and best-effort publishers.
    CHECK(rclc_subscription_init_best_effort(&s_sub_cmd, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    CHECK(rclc_subscription_init_best_effort(&s_sub_ptz, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "cmd_ptz_angle"));
    CHECK(rclc_subscription_init_best_effort(&s_sub_beep, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16), "beep"));
    CHECK(rclc_subscription_init_best_effort(&s_sub_sim, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "battery_sim"));
    CHECK(rclc_executor_init(&s_exec, &s_support.context, 4, &s_alloc));
    CHECK(rclc_executor_add_subscription(&s_exec, &s_sub_cmd, &s_cmd_in, on_cmd_vel, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_exec, &s_sub_ptz, &s_ptz_in, on_ptz, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_exec, &s_sub_beep, &s_beep_in, on_beep, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_exec, &s_sub_sim, &s_sim_in, on_battery_sim, ON_NEW_DATA));
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) ESP_LOGW(TAG, "time sync failed; stamps will be off until the next try");
    return true;
}

static void ros_destroy(void) {
    drive_command(0, 0);
    if (!rcl_context_is_valid(&s_support.context)) return;   // init never got that far
    rmw_context_t *ctx = rcl_context_get_rmw_context(&s_support.context);
    if (ctx) (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    DISCARD(rclc_executor_fini(&s_exec));
    DISCARD(rcl_subscription_fini(&s_sub_cmd, &s_node));
    DISCARD(rcl_subscription_fini(&s_sub_ptz, &s_node));
    DISCARD(rcl_subscription_fini(&s_sub_beep, &s_node));
    DISCARD(rcl_subscription_fini(&s_sub_sim, &s_node));
    rcl_publisher_t *pubs[] = {&s_pub_imu, &s_pub_battery, &s_pub_power, &s_pub_used, &s_pub_odom, &s_pub_scan, &s_pub_ptz,
                              &s_pub_guard, &s_pub_rail, &s_pub_joy};
    for (size_t i = 0; i < sizeof pubs / sizeof pubs[0]; i++) DISCARD(rcl_publisher_fini(pubs[i], &s_node));
    DISCARD(rcl_node_fini(&s_node));
    DISCARD(rclc_support_fini(&s_support));
}

static void stamp(builtin_interfaces__msg__Time *t) {
    int64_t ns = rmw_uros_epoch_nanos();
    t->sec = (int32_t)(ns / 1000000000LL);
    t->nanosec = (uint32_t)(ns % 1000000000LL);
}

static void msgs_init(void) {
    memset(&s_imu_msg, 0, sizeof s_imu_msg);
    STR(s_imu_msg.header.frame_id, s_imu_frame);
    const double ori[3] = {0.0025, 0.0025, 0.01}, gyr = 2.5e-5, acc = 0.01;
    for (int k = 0; k < 3; k++) {
        s_imu_msg.orientation_covariance[k * 4] = ori[k];
        s_imu_msg.angular_velocity_covariance[k * 4] = gyr;
        s_imu_msg.linear_acceleration_covariance[k * 4] = acc;
    }

    memset(&s_odom_msg, 0, sizeof s_odom_msg);
    STR(s_odom_msg.header.frame_id, s_odom_frame);
    STR(s_odom_msg.child_frame_id, s_base_frame);
    // Same covariances as Yahboom's firmware (read from a recorded /odom_raw).
    s_odom_msg.pose.covariance[0] = s_odom_msg.pose.covariance[7] = s_odom_msg.pose.covariance[35] = 0.001;
    s_odom_msg.twist.covariance[0] = s_odom_msg.twist.covariance[7] = s_odom_msg.twist.covariance[35] = 0.0001;

    memset(&s_scan_msg, 0, sizeof s_scan_msg);
    STR(s_scan_msg.header.frame_id, s_laser_frame);
    s_scan_msg.angle_increment = 2.0f * (float)M_PI / SCAN_POINTS;
    s_scan_msg.angle_min = -(float)M_PI;
    s_scan_msg.angle_max = s_scan_msg.angle_min + (SCAN_POINTS - 1) * s_scan_msg.angle_increment;
    s_scan_msg.range_min = SCAN_RANGE_MIN;
    s_scan_msg.range_max = SCAN_RANGE_MAX;
    s_scan_msg.ranges.data = s_ranges;
    s_scan_msg.ranges.size = s_scan_msg.ranges.capacity = SCAN_POINTS;

    memset(&s_joy_msg, 0, sizeof s_joy_msg);
    STR(s_joy_msg.header.frame_id, s_joy_frame);
    s_joy_msg.axes.data = s_joy_axes;
    s_joy_msg.axes.size = s_joy_msg.axes.capacity = 8;
    s_joy_msg.buttons.data = s_joy_buttons;
    s_joy_msg.buttons.size = s_joy_msg.buttons.capacity = GP_BUTTONS;

    memset(&s_power_msg, 0, sizeof s_power_msg);
    STR(s_power_msg.location, s_location);
    s_power_msg.design_capacity = 2.2f;   // label: 12 V 2200 mAh, 3 cells
    s_power_msg.charge = NAN;
    s_power_msg.capacity = NAN;
    s_power_msg.percentage = NAN;         // tools/battery_monitor.py estimates it from the curve
    s_power_msg.power_supply_status = sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_DISCHARGING;
    s_power_msg.power_supply_technology = sensor_msgs__msg__BatteryState__POWER_SUPPLY_TECHNOLOGY_LION;
    s_power_msg.present = true;
}

static void publish_imu(void) {
    imu_state_t imu;
    bool fresh;
    taskENTER_CRITICAL(&s_lock);
    imu = s_imu; fresh = s_imu_fresh; s_imu_fresh = false;
    taskEXIT_CRITICAL(&s_lock);
    if (!fresh) return;
    stamp(&s_imu_msg.header.stamp);
    s_imu_msg.orientation.x = imu.q[0]; s_imu_msg.orientation.y = imu.q[1];
    s_imu_msg.orientation.z = imu.q[2]; s_imu_msg.orientation.w = imu.q[3];
    s_imu_msg.angular_velocity.x = imu.gyro[0]; s_imu_msg.angular_velocity.y = imu.gyro[1];
    s_imu_msg.angular_velocity.z = imu.gyro[2];
    s_imu_msg.linear_acceleration.x = imu.accel[0]; s_imu_msg.linear_acceleration.y = imu.accel[1];
    s_imu_msg.linear_acceleration.z = imu.accel[2];
    if (rcl_publish(&s_pub_imu, &s_imu_msg, NULL) != RCL_RET_OK) s_pub_fail++;
}

static void publish_odom(void) {
    drive_state_t d = drive_state();
    stamp(&s_odom_msg.header.stamp);
    s_odom_msg.pose.pose.position.x = d.x;
    s_odom_msg.pose.pose.position.y = d.y;
    s_odom_msg.pose.pose.orientation.z = sin(d.heading / 2);
    s_odom_msg.pose.pose.orientation.w = cos(d.heading / 2);
    s_odom_msg.twist.twist.linear.x = d.v;
    s_odom_msg.twist.twist.angular.z = d.w;
    if (rcl_publish(&s_pub_odom, &s_odom_msg, NULL) != RCL_RET_OK) s_pub_fail++;
}

static void publish_scan(void) {
    if (!lidar_take(&s_scan, &s_scan_seq)) return;
    s_scans++;
    s_scan_status = s_scan;
    memcpy(s_ranges, s_scan.ranges, sizeof s_ranges);
    stamp(&s_scan_msg.header.stamp);
    s_scan_msg.scan_time = s_scan.scan_hz > 0 ? 1.0f / s_scan.scan_hz : 0;
    if (rcl_publish(&s_pub_scan, &s_scan_msg, NULL) != RCL_RET_OK) s_pub_fail++;
}

static void publish_joy(void) {
    gamepad_t g = gamepad_get();
    if (!g.present) return;
    static const float hx[8] = {0, 1, 1, 1, 0, -1, -1, -1}, hy[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    float a[8] = {g.lx, g.ly, g.rx, g.ry, g.l2, g.r2, g.hat >= 0 ? hx[g.hat] : 0, g.hat >= 0 ? hy[g.hat] : 0};
    memcpy(s_joy_axes, a, sizeof a);
    for (int i = 0; i < GP_BUTTONS; i++) s_joy_buttons[i] = (g.buttons >> i) & 1;
    stamp(&s_joy_msg.header.stamp);
    if (rcl_publish(&s_pub_joy, &s_joy_msg, NULL) != RCL_RET_OK) s_pub_fail++;
}

static void publish_power(void) {
    ina228_reading_t p;
    bool pok;
    double adc;
    taskENTER_CRITICAL(&s_lock);
    p = s_power; pok = s_power_ok; adc = s_adc_v;
    taskEXIT_CRITICAL(&s_lock);
    s_f32.data = pok ? p.bus_v : adc;
    if (rcl_publish(&s_pub_battery, &s_f32, NULL) != RCL_RET_OK) s_pub_fail++;
    s_guard_msg.data = (uint8_t)s_batt_state;
    if (rcl_publish(&s_pub_guard, &s_guard_msg, NULL) != RCL_RET_OK) { s_pub_fail++; s_guard_unconfirmed++; }
    else s_guard_unconfirmed = 0;
    s_f32.data = adc;
    if (rcl_publish(&s_pub_rail, &s_f32, NULL) != RCL_RET_OK) s_pub_fail++;
    if (!pok) return;
    stamp(&s_power_msg.header.stamp);
    s_power_msg.voltage = p.bus_v;
    s_power_msg.current = -p.current_a;   // BatteryState: negative while discharging
    s_power_msg.temperature = p.die_c;    // the INA228's die, next to the battery lead
    if (rcl_publish(&s_pub_power, &s_power_msg, NULL) != RCL_RET_OK) s_pub_fail++;
    s_f32.data = p.energy_wh;
    if (rcl_publish(&s_pub_used, &s_f32, NULL) != RCL_RET_OK) s_pub_fail++;
}

static void ros_task(void *arg) {
    net_config_t cfg;
    net_load_config(&cfg);
    if (!transport_setup(s_transport, &cfg)) {
        ESP_LOGE(TAG, "no micro-ROS transport: ROS stays off");
        vTaskDelete(NULL);
    }
    s_alloc = rcl_get_default_allocator();
    s_init_opts = rcl_get_zero_initialized_init_options();
    ESP_ERROR_CHECK(rcl_init_options_init(&s_init_opts, s_alloc));
    ESP_ERROR_CHECK(rcl_init_options_set_domain_id(&s_init_opts, cfg.domain_id));
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(&s_init_opts);
    msgs_init();

    int64_t next_ping = 0, next_power = 0, next_sync = 0;
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t tick = 0;; tick++) {
        int64_t now = esp_timer_get_time();
        if (!s_ros_up) {
            bool link = s_transport == TRANSPORT_SERIAL || net_wifi_up();
            if (link && rmw_uros_ping_agent_options(200, 1, rmw_opts) == RMW_RET_OK) {
                if (ros_create()) {
                    s_ros_up = true;
                    s_guard_unconfirmed = 0;
                    next_ping = now + 1000000;
                    next_sync = now + RESYNC_PERIOD_US;
                    ESP_LOGI(TAG, "connected to the agent (%s)", transport_name(s_transport));
                    beep(80);
                    wake = xTaskGetTickCount();
                } else {
                    ros_destroy();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        if (now >= next_ping) {
            next_ping = now + 1000000;
            if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK || s_guard_unconfirmed >= GUARD_FAILS) {
                ESP_LOGW(TAG, "%s: reconnecting", s_guard_unconfirmed >= GUARD_FAILS
                         ? "session lost (agent answers pings, acknowledges nothing)" : "agent lost");
                if (s_guard_unconfirmed >= GUARD_FAILS) s_session_resets++;
                s_guard_unconfirmed = 0;
                s_ros_up = false;
                ros_destroy();
                continue;
            }
        }
        if (now >= next_sync) {
            next_sync = now + RESYNC_PERIOD_US;
            if (rmw_uros_sync_session(200) != RMW_RET_OK) ESP_LOGW(TAG, "time resync failed");
        }
        DISCARD(rclc_executor_spin_some(&s_exec, 0));
        publish_imu();
        if (tick % ODOM_DIV == 0) publish_odom();
        if (tick % JOY_DIV == 1) publish_joy();
        if (tick % PTZ_DIV == 0) {
            s_ptz_msg.x = s_pan;
            s_ptz_msg.y = s_tilt;
            if (rcl_publish(&s_pub_ptz, &s_ptz_msg, NULL) != RCL_RET_OK) s_pub_fail++;
        }
        if (now >= next_power) {
            next_power = now + POWER_PERIOD_MS * 1000;
            publish_power();
        }
        publish_scan();
        // Fixed schedule (not a fixed sleep after the work), so /imu holds 50 Hz.
        if (!xTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS))) wake = xTaskGetTickCount();
    }
}

static int log_off(const char *fmt, va_list args) {
    (void)fmt; (void)args;
    return 0;
}

// The saved transport, unless KEY is held at power-on: then UDP for this boot (a way back to the
// console and Wi-Fi without reflashing).
static transport_kind_t choose_transport(void) {
    gpio_config_t key = {.pin_bit_mask = 1ULL << PIN_KEY, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&key);
    vTaskDelay(pdMS_TO_TICKS(5));
    transport_kind_t saved = transport_load();
    if (gpio_get_level(PIN_KEY) == 0) {
        ESP_LOGW(TAG, "KEY held: UDP for this boot (saved: %s)", transport_name(saved));
        beep(80);
        return TRANSPORT_UDP;
    }
    return saved;
}

void app_main(void) {
    // Motors off, buzzer quiet, LEDs off, before anything else.
    out_low(PIN_M1A); out_low(PIN_M1B); out_low(PIN_M2A); out_low(PIN_M2B);
    out_low(PIN_BUZZER); out_low(PIN_LED_BLUE); out_low(PIN_LED_GREEN);
    servos_start();
    beep_start();
    ESP_LOGI(TAG, "lidarbot_base phase 2");

    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) ESP_LOGE(TAG, "nvs init failed: %s (not erasing: it holds the settings)", esp_err_to_name(err));
    net_wifi_start();
    s_transport = choose_transport();

    i2c_unstick(PIN_IMU_SDA, PIN_IMU_SCL);     // a reset mid-read can leave the IMU holding SDA low
    i2c_master_bus_handle_t imu_bus, aux_bus;
    i2c_master_bus_config_t bc = {.i2c_port = I2C_NUM_0, .sda_io_num = PIN_IMU_SDA, .scl_io_num = PIN_IMU_SCL,
                                  .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
                                  .flags.enable_internal_pullup = true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &imu_bus));
    bc.i2c_port = I2C_NUM_1; bc.sda_io_num = PIN_AUX_SDA; bc.scl_io_num = PIN_AUX_SCL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &aux_bus));

    bool oled = oled_init(aux_bus);
    oled_lines("LIDARBOT", "STARTING");
    bool ina = s_has_ina = ina228_init(aux_bus, 0x40, SHUNT_OHMS);
    bool imu = qmi8658_init(imu_bus) && qmi8658_calibrate(2000);   // robot must be still
    ESP_LOGI(TAG, "oled %s, ina228 %s, imu %s", oled ? "ok" : "missing", ina ? "ok" : "missing", imu ? "ok" : "missing");

    adc_oneshot_unit_init_cfg_t u = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &s_adc));
    adc_oneshot_chan_cfg_t ch = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_2, &ch));
    adc_cali_curve_fitting_config_t cc = {.unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_2,
                                          .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    if (adc_cali_create_scheme_curve_fitting(&cc, &s_cal) != ESP_OK) s_cal = NULL;

    drive_start();
    lidar_start();
    gamepad_start();
    xTaskCreatePinnedToCore(gamepad_task, "pad", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(sensor_task, "sensors", 4096, (void *)(intptr_t)imu, 6, NULL, 1);
    xTaskCreatePinnedToCore(status_task, "status", 4096, NULL, 2, NULL, 1);
    if (s_transport == TRANSPORT_SERIAL) {
        // micro-ROS owns UART0 from here: any log line would land in its byte stream.
        ESP_LOGW(TAG, "micro-ROS on the USB serial link: logs off from here");
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_log_set_vprintf(log_off);
    } else {
        console_start();
    }
    xTaskCreatePinnedToCore(ros_task, "ros", 16384, NULL, 5, NULL, 0);
}
