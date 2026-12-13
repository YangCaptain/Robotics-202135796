#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/laser_scan.h>

#include <rmw_microros/rmw_microros.h>

#if !defined(CONFIG_MICRO_ROS_AGENT_IP)
#error "menuconfig에서 micro-ROS network interface를 WLAN으로 바꿔야 함"
#endif

// PCB 로봇 펌웨어 (micro-ROS, Wi-Fi UDP)
// control_task  : 엔코더 -> odom 계산 -> 속도 제어 -> 모터 PWM (50 Hz)
// lidar_task    : LD06 패킷 읽어서 360개 거리 배열 만들기
// micro_ros_task: /cmd_vel 구독, /odom, /scan 발행
// task끼리는 g_odom, g_cmd, g_scan 으로만 값을 주고받음 (spinlock)


namespace
{

// 핀 번호 (수업가이드 G)
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

#define FR_ENC_A 35
#define FR_ENC_B 34
#define FL_ENC_A 4
#define FL_ENC_B 14
#define RR_ENC_A 33
#define RR_ENC_B 32
#define RL_ENC_A 18
#define RL_ENC_B 13

#define LIDAR_RX 16


constexpr char TAG[] = "pcb_robot";
constexpr size_t ROS_DOMAIN_ID = 15;


// 로봇 크기 (수업가이드 H)
constexpr float WHEEL_RADIUS = 0.0325f;
constexpr float WHEEL_SEPARATION = 0.145f;
// 4륜이라 돌 때 바퀴가 미끄러짐 -> 제자리 360도 돌려보고 보정
constexpr float TRACK_SCALE = 1.0f;
constexpr float EFFECTIVE_SEPARATION = WHEEL_SEPARATION * TRACK_SCALE;

// 엔코더 1바퀴 2083 pulse (encoder_check), A/B 양쪽 에지 다 세서 x4
constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;
constexpr float METERS_PER_COUNT =
    2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS / static_cast<float>(COUNT_PER_REV);

enum Wheel { FL = 0, FR = 1, RL = 2, RR = 3, WHEEL_COUNT = 4 };

// 앞으로 밀었을 때 count가 +가 되도록 (오른쪽은 반대로 달려 있음)
constexpr int ENCODER_SIGN[WHEEL_COUNT] = {+1, -1, +1, -1};

// speed > 0 이면 IN1에 PWM (motor_teleop이랑 같게)
constexpr int MOTOR_SIGN[WHEEL_COUNT] = {+1, +1, +1, +1};

// 속도 제어
constexpr int CONTROL_PERIOD_MS = 20;          // 50 Hz
constexpr int64_t CMD_TIMEOUT_US = 500000;     // cmd_vel 0.5초 안 오면 정지
constexpr float MAX_LINEAR = 0.30f;
constexpr float MAX_ANGULAR = 2.00f;
constexpr int PWM_MAX = 230;
constexpr int PWM_MIN = 45;                    // 이것보다 작으면 바퀴가 안 돎
constexpr float PWM_PER_MPS = 500.0f;
constexpr bool USE_SPEED_PI = true;            // false면 motor_teleop처럼 PWM만
constexpr float SPEED_KP = 300.0f;
constexpr float SPEED_KI = 1500.0f;
constexpr float SPEED_I_LIMIT = 0.05f;

// LiDAR (LD06, 230400, 패킷 47바이트)
constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;
constexpr int LIDAR_PACKET_SIZE = 47;
constexpr bool LIDAR_CHECK_CRC = true;
// lidar_check 기준 앞 = 180도, 왼쪽 = 90도 (시계 방향)
constexpr float LIDAR_FRONT_DEG = 180.0f;
constexpr int SCAN_SIZE = 360;
constexpr float SCAN_RANGE_MIN = 0.12f;        // 너무 가까운 건 로봇 몸체라서 버림
constexpr float SCAN_RANGE_MAX = 12.0f;

// task 설정
constexpr UBaseType_t CONTROL_TASK_PRIO = 7;
constexpr UBaseType_t LIDAR_TASK_PRIO = 6;
constexpr BaseType_t CONTROL_TASK_CORE = 1;
constexpr BaseType_t LIDAR_TASK_CORE = 1;
constexpr BaseType_t MICRO_ROS_TASK_CORE = 0;
constexpr uint32_t CONTROL_TASK_STACK = 4096;
constexpr uint32_t LIDAR_TASK_STACK = 4096;

constexpr unsigned int ODOM_PERIOD_MS = 50;    // 20 Hz
constexpr int64_t PING_PERIOD_US = 1000000;
constexpr int64_t TIME_SYNC_PERIOD_US = 30000000;
constexpr int MAX_PING_FAILS = 5;
constexpr int MAX_PUBLISH_FAILS = 40;


// task끼리 공유하는 값
struct OdomState {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    float v = 0.0f;
    float w = 0.0f;
    int64_t stamp_us = 0;
};

struct CmdState {
    float v = 0.0f;
    float w = 0.0f;
    int64_t stamp_us = 0;
};

OdomState g_odom;
CmdState g_cmd;
portMUX_TYPE g_odom_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE g_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

float g_scan_ranges[SCAN_SIZE];
int64_t g_scan_stamp_us = 0;
float g_scan_time = 0.1f;
bool g_scan_ready = false;
portMUX_TYPE g_scan_mux = portMUX_INITIALIZER_UNLOCKED;

// 로그 확인용
volatile uint32_t g_lidar_packets = 0;
volatile uint32_t g_lidar_crc_errors = 0;
volatile uint32_t g_scans_completed = 0;


rcl_publisher_t scan_publisher;
rcl_publisher_t odom_publisher;
rcl_subscription_t cmd_vel_subscriber;

sensor_msgs__msg__LaserScan scan_message;
nav_msgs__msg__Odometry odom_message;
geometry_msgs__msg__Twist cmd_vel_message;

char scan_frame_id[] = "base_scan";
char odom_frame_id[] = "odom";
char base_frame_id[] = "base_footprint";
float scan_ranges_buffer[SCAN_SIZE];

// ROS 시간(ns) = esp_timer(us) * 1000 + epoch_offset_ns
int64_t epoch_offset_ns = 0;
int publish_fail_streak = 0;


// 샘플은 실패하면 task만 끝나서 리셋 버튼을 눌러야 했음 -> 재부팅으로 바꿈
#define RCCHECK(fn)                                                  \
    do {                                                             \
        rcl_ret_t rc = (fn);                                         \
        if (rc != RCL_RET_OK) {                                      \
            ESP_LOGE(TAG, "%s failed (%d) -> restart", #fn, (int)rc); \
            restart_robot();                                         \
        }                                                            \
    } while (0)


float clampf(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
}


double normalize_angle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}


// 모터 멈추고 재부팅
void restart_robot() {
    portENTER_CRITICAL(&g_cmd_mux);
    g_cmd.v = 0.0f;
    g_cmd.w = 0.0f;
    g_cmd.stamp_us = 0;
    portEXIT_CRITICAL(&g_cmd_mux);

    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}


// 모터 (motor_teleop 샘플 참고)
constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;

struct MotorPins {
    int in1_gpio;
    int in2_gpio;
    ledc_channel_t in1_channel;
    ledc_channel_t in2_channel;
};

const MotorPins MOTORS[WHEEL_COUNT] = {
    {FL_IN1, FL_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1},
    {FR_IN1, FR_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3},
    {RL_IN1, RL_IN2, LEDC_CHANNEL_4, LEDC_CHANNEL_5},
    {RR_IN1, RR_IN2, LEDC_CHANNEL_6, LEDC_CHANNEL_7},
};


void set_pwm(ledc_channel_t channel, uint32_t duty) {
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}


// pwm: -255 ~ 255
void set_wheel(int wheel, int pwm) {
    pwm *= MOTOR_SIGN[wheel];
    pwm = pwm > 255 ? 255 : (pwm < -255 ? -255 : pwm);

    const MotorPins &m = MOTORS[wheel];
    if (pwm > 0) {
        set_pwm(m.in2_channel, 0);
        set_pwm(m.in1_channel, static_cast<uint32_t>(pwm));
    } else if (pwm < 0) {
        set_pwm(m.in1_channel, 0);
        set_pwm(m.in2_channel, static_cast<uint32_t>(-pwm));
    } else {
        set_pwm(m.in1_channel, 0);
        set_pwm(m.in2_channel, 0);
    }
}


void drive(int left_pwm, int right_pwm) {
    set_wheel(FL, left_pwm);
    set_wheel(RL, left_pwm);
    set_wheel(FR, right_pwm);
    set_wheel(RR, right_pwm);
}


void motor_init() {
    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = LEDC_TIMER_8_BIT;
    timer_config.freq_hz = 5000;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    for (const auto &m : MOTORS) {
        const int gpios[2] = {m.in1_gpio, m.in2_gpio};
        const ledc_channel_t channels[2] = {m.in1_channel, m.in2_channel};

        for (int i = 0; i < 2; ++i) {
            ledc_channel_config_t config = {};
            config.gpio_num = gpios[i];
            config.speed_mode = MOTOR_LEDC_MODE;
            config.channel = channels[i];
            config.intr_type = LEDC_INTR_DISABLE;
            config.timer_sel = MOTOR_LEDC_TIMER;
            config.duty = 0;
            config.hpoint = 0;
            ESP_ERROR_CHECK(ledc_channel_config(&config));
        }
    }
}


// 엔코더
// encoder_check 샘플처럼 GPIO 인터럽트로 세면 바퀴 4개라 인터럽트가 너무 많이 걸림
// (0.3 m/s에서 초당 5만 번 정도) -> ESP32 PCNT로 하드웨어에서 셈
struct EncoderPins {
    int a;
    int b;
};

const EncoderPins ENCODERS[WHEEL_COUNT] = {
    {FL_ENC_A, FL_ENC_B},
    {FR_ENC_A, FR_ENC_B},
    {RL_ENC_A, RL_ENC_B},
    {RR_ENC_A, RR_ENC_B},
};

pcnt_unit_handle_t encoder_units[WHEEL_COUNT];


// 채널 2개로 A, B 에지를 다 셈 (x4)
void encoder_init_one(int wheel) {
    constexpr int LIMIT = 30000;

    pcnt_unit_config_t unit_config = {};
    unit_config.low_limit = -LIMIT;
    unit_config.high_limit = LIMIT;
    unit_config.flags.accum_count = 1;  // 16비트 넘어가도 계속 누적
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &encoder_units[wheel]));

    pcnt_glitch_filter_config_t filter_config = {};
    filter_config.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoder_units[wheel], &filter_config));

    pcnt_chan_config_t chan_a_config = {};
    chan_a_config.edge_gpio_num = ENCODERS[wheel].a;
    chan_a_config.level_gpio_num = ENCODERS[wheel].b;
    pcnt_channel_handle_t chan_a = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(encoder_units[wheel], &chan_a_config, &chan_a));

    pcnt_chan_config_t chan_b_config = {};
    chan_b_config.edge_gpio_num = ENCODERS[wheel].b;
    chan_b_config.level_gpio_num = ENCODERS[wheel].a;
    pcnt_channel_handle_t chan_b = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(encoder_units[wheel], &chan_b_config, &chan_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // accum_count 쓰려면 watch point 필요
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_units[wheel], LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_units[wheel], -LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(encoder_units[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder_units[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_start(encoder_units[wheel]));
}


int read_encoder(int wheel) {
    int count = 0;
    pcnt_unit_get_count(encoder_units[wheel], &count);
    return count * ENCODER_SIGN[wheel];
}


// 왼쪽/오른쪽 속도 제어
// PWM = 목표 속도 비례값 + 최소 PWM + PI
struct SideController {
    float integral = 0.0f;

    int update(float target, float measured, float dt) {
        // 멈출 때는 적분값 비우고 바로 0 (안 그러면 떨림)
        if (std::fabs(target) < 0.005f) {
            integral = 0.0f;
            return 0;
        }

        float pwm = std::copysign(PWM_MIN + std::fabs(target) * PWM_PER_MPS, target);

        if (USE_SPEED_PI) {
            const float error = target - measured;
            integral = clampf(integral + error * dt, -SPEED_I_LIMIT, SPEED_I_LIMIT);
            pwm += SPEED_KP * error + SPEED_KI * integral;
        }

        // 반대 방향으로는 안 돌림
        if (pwm * target < 0.0f) {
            pwm = 0.0f;
        }
        return static_cast<int>(clampf(pwm, -PWM_MAX, PWM_MAX));
    }
};


// 제어 task (우선순위 제일 높음)
// 주기가 흔들리면 속도 계산이 틀어져서 vTaskDelayUntil로 20ms 맞춤
// 통신이 멈춰도 cmd_vel 0.5초 안 오면 여기서 알아서 정지
void control_task(void *argument) {
    (void)argument;

    for (int i = 0; i < WHEEL_COUNT; ++i) {
        encoder_init_one(i);
    }

    int last_count[WHEEL_COUNT];
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        last_count[i] = read_encoder(i);
    }

    SideController left_controller;
    SideController right_controller;

    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;

    int64_t last_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "control_task started (%d ms)", CONTROL_PERIOD_MS);

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        const int64_t now_us = esp_timer_get_time();
        const float dt = static_cast<float>(now_us - last_us) * 1e-6f;
        last_us = now_us;
        if (dt <= 0.0f) {
            continue;
        }

        // 바퀴마다 이동 거리
        float distance[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; ++i) {
            const int count = read_encoder(i);
            distance[i] = static_cast<float>(count - last_count[i]) * METERS_PER_COUNT;
            last_count[i] = count;
        }

        // 앞뒤 바퀴 평균
        const float d_left = 0.5f * (distance[FL] + distance[RL]);
        const float d_right = 0.5f * (distance[FR] + distance[RR]);

        // odom 적분
        const double d_center = 0.5 * (d_left + d_right);
        const double d_yaw = (d_right - d_left) / EFFECTIVE_SEPARATION;
        x += d_center * std::cos(yaw + 0.5 * d_yaw);
        y += d_center * std::sin(yaw + 0.5 * d_yaw);
        yaw = normalize_angle(yaw + d_yaw);

        portENTER_CRITICAL(&g_odom_mux);
        g_odom.x = x;
        g_odom.y = y;
        g_odom.yaw = yaw;
        g_odom.v = static_cast<float>(d_center) / dt;
        g_odom.w = static_cast<float>(d_yaw) / dt;
        g_odom.stamp_us = now_us;
        portEXIT_CRITICAL(&g_odom_mux);

        CmdState cmd;
        portENTER_CRITICAL(&g_cmd_mux);
        cmd = g_cmd;
        portEXIT_CRITICAL(&g_cmd_mux);

        if (now_us - cmd.stamp_us > CMD_TIMEOUT_US) {
            cmd.v = 0.0f;
            cmd.w = 0.0f;
        }

        // (v, w) -> 왼쪽/오른쪽 목표 속도
        const float target_left = cmd.v - cmd.w * EFFECTIVE_SEPARATION * 0.5f;
        const float target_right = cmd.v + cmd.w * EFFECTIVE_SEPARATION * 0.5f;

        const int left_pwm = left_controller.update(target_left, d_left / dt, dt);
        const int right_pwm = right_controller.update(target_right, d_right / dt, dt);

        drive(left_pwm, right_pwm);
    }
}


// LiDAR
uint8_t packet[LIDAR_PACKET_SIZE];


uint16_t read_uint16(uint8_t low, uint8_t high) {
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}


// LD06 CRC8 (0x4D), 깨진 패킷 거르기용
uint8_t crc8(const uint8_t *data, int length) {
    uint8_t crc = 0;
    for (int i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x4D)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}


void lidar_uart_init() {
    uart_config_t config = {};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(
        LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}


bool read_exact(uint8_t *buffer, size_t length) {
    size_t received = 0;
    while (received < length) {
        const int count = uart_read_bytes(
            LIDAR_UART, buffer + received, length - received, pdMS_TO_TICKS(50));
        if (count <= 0) {
            return false;
        }
        received += static_cast<size_t>(count);
    }
    return true;
}


// 헤더 0x54 0x2C 찾고 나머지 45바이트 읽기
// uart_read_bytes가 기다리는 동안은 다른 task가 돎
bool read_lidar_packet() {
    uint8_t value = 0;
    while (true) {
        if (!read_exact(&value, 1)) {
            return false;
        }
        if (value != 0x54) {
            continue;
        }
        if (!read_exact(&value, 1)) {
            return false;
        }
        if (value != 0x2C) {
            continue;
        }
        packet[0] = 0x54;
        packet[1] = 0x2C;
        return read_exact(&packet[2], LIDAR_PACKET_SIZE - 2);
    }
}


// 라이다 각도(시계 방향, 180 = 앞) -> ROS 인덱스(반시계, 0 = 앞)
// 180 -> 0, 90 -> 90, 270 -> 270
int lidar_angle_to_index(float lidar_deg) {
    float ros_deg = LIDAR_FRONT_DEG - lidar_deg;
    while (ros_deg < 0.0f) {
        ros_deg += 360.0f;
    }
    while (ros_deg >= 360.0f) {
        ros_deg -= 360.0f;
    }
    int index = static_cast<int>(ros_deg + 0.5f);
    return index >= SCAN_SIZE ? 0 : index;
}


// 라이다 task
// 패킷 하나에 점 12개, 같은 칸에 여러 개 들어오면 가까운 값
// 안 들어온 칸은 inf, 각도가 360 -> 0 으로 넘어가면 한 바퀴 끝
void lidar_task(void *argument) {
    (void)argument;

    lidar_uart_init();

    static float bins[SCAN_SIZE];
    const float inf = std::numeric_limits<float>::infinity();
    for (float &b : bins) {
        b = inf;
    }

    float previous_angle = -1.0f;
    int64_t rotation_start_us = esp_timer_get_time();

    ESP_LOGI(TAG, "lidar_task started");

    while (true) {
        if (!read_lidar_packet()) {
            continue;
        }
        if (LIDAR_CHECK_CRC && crc8(packet, LIDAR_PACKET_SIZE - 1) != packet[LIDAR_PACKET_SIZE - 1]) {
            g_lidar_crc_errors = g_lidar_crc_errors + 1;
            continue;
        }
        g_lidar_packets = g_lidar_packets + 1;

        // 각도 단위 0.01도
        const float start_angle = read_uint16(packet[4], packet[5]) / 100.0f;
        float end_angle = read_uint16(packet[42], packet[43]) / 100.0f;
        if (end_angle < start_angle) {
            end_angle += 360.0f;
        }
        const float step = (end_angle - start_angle) / 11.0f;

        for (int i = 0; i < 12; ++i) {
            const int offset = 6 + i * 3;  // 거리 2 + 신뢰도 1
            const uint16_t distance_mm = read_uint16(packet[offset], packet[offset + 1]);

            float angle = start_angle + step * static_cast<float>(i);
            if (angle >= 360.0f) {
                angle -= 360.0f;
            }

            // 한 바퀴 끝 -> 공유 버퍼로 복사
            if (previous_angle > 300.0f && angle < 60.0f) {
                const int64_t now_us = esp_timer_get_time();
                const int64_t scan_us = now_us - rotation_start_us;

                portENTER_CRITICAL(&g_scan_mux);
                std::memcpy(g_scan_ranges, bins, sizeof(bins));
                // stamp는 한 바퀴 중간 시간으로
                g_scan_stamp_us = now_us - scan_us / 2;
                g_scan_time = static_cast<float>(scan_us) * 1e-6f;
                g_scan_ready = true;
                portEXIT_CRITICAL(&g_scan_mux);

                g_scans_completed = g_scans_completed + 1;
                rotation_start_us = now_us;
                for (float &b : bins) {
                    b = inf;
                }
            }
            previous_angle = angle;

            const float range = distance_mm / 1000.0f;
            if (distance_mm == 0 || range < SCAN_RANGE_MIN || range > SCAN_RANGE_MAX) {
                continue;
            }
            const int index = lidar_angle_to_index(angle);
            if (range < bins[index]) {
                bins[index] = range;
            }
        }
    }
}


// micro-ROS
builtin_interfaces__msg__Time to_ros_time(int64_t esp_time_us) {
    const int64_t ns = esp_time_us * 1000 + epoch_offset_ns;
    builtin_interfaces__msg__Time t;
    t.sec = static_cast<int32_t>(ns / 1000000000LL);
    t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    return t;
}


// PC랑 시간 맞추기
// stamp가 PC 시간이랑 다르면 Nav2가 TF를 못 찾음
bool sync_time() {
    if (rmw_uros_sync_session(1000) != RMW_RET_OK || !rmw_uros_epoch_synchronized()) {
        return false;
    }
    epoch_offset_ns = rmw_uros_epoch_nanos() - esp_timer_get_time() * 1000;
    return true;
}


void count_publish(rcl_ret_t rc) {
    publish_fail_streak = (rc == RCL_RET_OK) ? 0 : publish_fail_streak + 1;
}


void cmd_vel_callback(const void *msg_in) {
    if (msg_in == nullptr) {
        return;
    }
    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);

    portENTER_CRITICAL(&g_cmd_mux);
    g_cmd.v = clampf(static_cast<float>(msg->linear.x), -MAX_LINEAR, MAX_LINEAR);
    g_cmd.w = clampf(static_cast<float>(msg->angular.z), -MAX_ANGULAR, MAX_ANGULAR);
    g_cmd.stamp_us = esp_timer_get_time();
    portEXIT_CRITICAL(&g_cmd_mux);
}


// 50ms마다 /odom 발행 (PC의 odom_dynamic_tf가 이걸로 TF 만듦)
void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    (void)last_call_time;
    if (timer == nullptr) {
        return;
    }

    OdomState odom;
    portENTER_CRITICAL(&g_odom_mux);
    odom = g_odom;
    portEXIT_CRITICAL(&g_odom_mux);

    odom_message.header.stamp = to_ros_time(odom.stamp_us);
    odom_message.pose.pose.position.x = odom.x;
    odom_message.pose.pose.position.y = odom.y;
    odom_message.pose.pose.position.z = 0.0;
    odom_message.pose.pose.orientation.x = 0.0;
    odom_message.pose.pose.orientation.y = 0.0;
    odom_message.pose.pose.orientation.z = std::sin(odom.yaw * 0.5);
    odom_message.pose.pose.orientation.w = std::cos(odom.yaw * 0.5);
    odom_message.twist.twist.linear.x = odom.v;
    odom_message.twist.twist.angular.z = odom.w;

    count_publish(rcl_publish(&odom_publisher, &odom_message, nullptr));
}


// 스캔 완성됐으면 /scan 발행
void publish_scan_if_ready() {
    bool ready = false;
    int64_t stamp_us = 0;
    float scan_time = 0.0f;

    portENTER_CRITICAL(&g_scan_mux);
    if (g_scan_ready) {
        std::memcpy(scan_ranges_buffer, g_scan_ranges, sizeof(scan_ranges_buffer));
        stamp_us = g_scan_stamp_us;
        scan_time = g_scan_time;
        g_scan_ready = false;
        ready = true;
    }
    portEXIT_CRITICAL(&g_scan_mux);

    if (!ready) {
        return;
    }

    scan_message.header.stamp = to_ros_time(stamp_us);
    scan_message.scan_time = scan_time;
    count_publish(rcl_publish(&scan_publisher, &scan_message, nullptr));
}


void init_messages() {
    // LaserScan 0 ~ 359도, 1도 간격
    scan_message.header.frame_id.data = scan_frame_id;
    scan_message.header.frame_id.size = std::strlen(scan_frame_id);
    scan_message.header.frame_id.capacity = sizeof(scan_frame_id);
    scan_message.angle_min = 0.0f;
    scan_message.angle_increment = 2.0f * static_cast<float>(M_PI) / SCAN_SIZE;
    scan_message.angle_max = scan_message.angle_increment * (SCAN_SIZE - 1);
    scan_message.time_increment = 0.0f;
    scan_message.scan_time = 0.1f;
    scan_message.range_min = SCAN_RANGE_MIN;
    scan_message.range_max = SCAN_RANGE_MAX;
    scan_message.ranges.data = scan_ranges_buffer;
    scan_message.ranges.size = SCAN_SIZE;
    scan_message.ranges.capacity = SCAN_SIZE;
    scan_message.intensities.data = nullptr;
    scan_message.intensities.size = 0;
    scan_message.intensities.capacity = 0;

    // Odometry: odom -> base_footprint
    odom_message.header.frame_id.data = odom_frame_id;
    odom_message.header.frame_id.size = std::strlen(odom_frame_id);
    odom_message.header.frame_id.capacity = sizeof(odom_frame_id);
    odom_message.child_frame_id.data = base_frame_id;
    odom_message.child_frame_id.size = std::strlen(base_frame_id);
    odom_message.child_frame_id.capacity = sizeof(base_frame_id);

    // 공분산 (x, y, z, roll, pitch, yaw), 평면이라 z/roll/pitch는 크게
    const double pose_cov[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.05};
    const double twist_cov[6] = {0.01, 1e6, 1e6, 1e6, 1e6, 0.05};
    for (int i = 0; i < 6; ++i) {
        odom_message.pose.covariance[i * 7] = pose_cov[i];
        odom_message.twist.covariance[i * 7] = twist_cov[i];
    }
}


// 통신 task (우선순위 제일 낮음)
// Wi-Fi가 느려져도 control_task, lidar_task는 영향 없음
// agent 끊기면 (ping 실패, 발행 실패) 멈추고 재부팅
void micro_ros_task(void *argument) {
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(
        CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));

    // agent 켜질 때까지 대기
    while (rmw_uros_ping_agent_options(1000, 1, rmw_options) != RMW_RET_OK) {
        ESP_LOGW(TAG, "waiting for micro-ROS agent %s:%s",
                 CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "pcb_robot_mcu", "", &support));

    // LaserScan(1.5KB), Odometry(0.7KB)가 MTU(512)보다 커서 reliable로 보냄
    RCCHECK(rclc_publisher_init_default(
        &scan_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));
    RCCHECK(rclc_publisher_init_default(
        &odom_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    // reliable 발행이 너무 오래 막히지 않게
    rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&scan_publisher), 100);
    rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom_publisher), 50);

    rcl_timer_t odom_timer;
    RCCHECK(rclc_timer_init_default2(
        &odom_timer, &support, RCL_MS_TO_NS(ODOM_PERIOD_MS), odom_timer_callback, true));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &cmd_vel_subscriber, &cmd_vel_message, cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));

    init_messages();

    bool synced = false;
    for (int i = 0; i < 10 && !synced; ++i) {
        synced = sync_time();
    }
    ESP_LOGI(TAG, "micro-ROS ready (domain %d, time sync %s)",
             static_cast<int>(ROS_DOMAIN_ID), synced ? "ok" : "FAILED");

    int64_t last_ping_us = esp_timer_get_time();
    int64_t last_sync_us = last_ping_us;
    int64_t last_log_us = last_ping_us;
    int ping_fails = 0;

    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
        publish_scan_if_ready();

        const int64_t now_us = esp_timer_get_time();

        if (now_us - last_ping_us > PING_PERIOD_US) {
            last_ping_us = now_us;
            ping_fails = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) ? 0 : ping_fails + 1;
        }
        if (ping_fails >= MAX_PING_FAILS || publish_fail_streak >= MAX_PUBLISH_FAILS) {
            ESP_LOGE(TAG, "agent lost (ping fails %d, publish fails %d) -> restart",
                     ping_fails, publish_fail_streak);
            restart_robot();
        }

        if (now_us - last_sync_us > TIME_SYNC_PERIOD_US) {
            last_sync_us = now_us;
            sync_time();
        }

        // 2초마다 상태 출력 (monitor로 확인)
        if (now_us - last_log_us > 2000000) {
            last_log_us = now_us;
            OdomState odom;
            portENTER_CRITICAL(&g_odom_mux);
            odom = g_odom;
            portEXIT_CRITICAL(&g_odom_mux);
            ESP_LOGI(TAG, "odom x=%.2f y=%.2f yaw=%.1f | lidar pkt=%u crc_err=%u scans=%u",
                     odom.x, odom.y, odom.yaw * 180.0 / M_PI,
                     static_cast<unsigned>(g_lidar_packets),
                     static_cast<unsigned>(g_lidar_crc_errors),
                     static_cast<unsigned>(g_scans_completed));
        }

        vTaskDelay(1);
    }
}

}


extern "C" void app_main(void) {
    // 켜지자마자 모터가 움직이지 않게 먼저 0
    motor_init();
    drive(0, 0);

    // Wi-Fi 연결 (menuconfig SSID/Password)
    ESP_ERROR_CHECK(uros_network_interface_initialize());

    // 제어(7) > 라이다(6) > 통신(5)
    // Wi-Fi가 core 0에서 돌아서 제어, 라이다는 core 1
    xTaskCreatePinnedToCore(control_task, "control_task", CONTROL_TASK_STACK,
                            nullptr, CONTROL_TASK_PRIO, nullptr, CONTROL_TASK_CORE);

    xTaskCreatePinnedToCore(lidar_task, "lidar_task", LIDAR_TASK_STACK,
                            nullptr, LIDAR_TASK_PRIO, nullptr, LIDAR_TASK_CORE);

    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                            nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr, MICRO_ROS_TASK_CORE);
}
