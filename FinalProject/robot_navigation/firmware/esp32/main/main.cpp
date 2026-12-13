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
#error "menuconfig: micro-ROS network interface 를 WLAN interface 로 설정해야 한다"
#endif

/*
 * PCB 로봇 ESP32 펌웨어 (micro-ROS, Wi-Fi UDP)
 *
 *   control_task   (우선순위 7, core 1, 50 Hz)
 *       엔코더(PCNT) 4개 읽기 -> 바퀴 속도 -> 오도메트리 적분 -> 좌/우 속도 PI 제어 -> 모터 PWM
 *   lidar_task     (우선순위 6, core 1, UART 수신 대기)
 *       LD06 패킷 수신 -> CRC 검사 -> 각도별 거리 360개 채우기 -> 한 바퀴마다 스캔 완성
 *   micro_ros_task (우선순위 5, core 0)
 *       Agent 연결, 시간 동기화, /cmd_vel 구독, /odom 20 Hz 발행, /scan 발행(한 바퀴마다)
 *
 * 세 task 는 아래 shared 데이터(spinlock 보호)로만 값을 주고받는다.
 *   control_task  --(g_odom)-->  micro_ros_task  --(g_cmd)-->  control_task
 *   lidar_task    --(g_scan)-->  micro_ros_task
 */


namespace
{

// ===================================================================================
// 하드웨어 핀 (수업가이드 G. PCB–ESP32 GPIO 구성)
// ===================================================================================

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


// ===================================================================================
// 설정값 (로봇마다 다를 수 있는 값은 수업 시간에 확인 후 수정)
// ===================================================================================

constexpr char TAG[] = "pcb_robot";
constexpr size_t ROS_DOMAIN_ID = 15;

// 로봇 치수 (수업가이드 H, pcb_robot.urdf)
constexpr float WHEEL_RADIUS = 0.0325f;       // R = 3.25 cm
constexpr float WHEEL_SEPARATION = 0.145f;    // L = 14.5 cm
// 4륜 스키드 스티어는 회전 시 바퀴가 미끄러져 실제 회전량이 L 로 계산한 값보다 작다.
// 제자리 360도 회전 시험으로 보정한다 (엔코더 yaw / 실제 yaw 비율).
constexpr float TRACK_SCALE = 1.0f;
constexpr float EFFECTIVE_SEPARATION = WHEEL_SEPARATION * TRACK_SCALE;

// 엔코더 (encoder_check 샘플: 1회전 2083 pulse, A/B 상승/하강 에지를 모두 세는 4체배)
constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;
constexpr float METERS_PER_COUNT =
    2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS / static_cast<float>(COUNT_PER_REV);

// 바퀴 순서
enum Wheel { FL = 0, FR = 1, RL = 2, RR = 3, WHEEL_COUNT = 4 };

// 로봇이 앞으로 갈 때 count 가 증가하도록 맞추는 부호 (손으로 밀어서 확인)
// 좌/우 모터가 거울 대칭으로 달려 있어 한쪽은 반대로 센다
constexpr int ENCODER_SIGN[WHEEL_COUNT] = {+1, -1, +1, -1};

// 모터 (motor_teleop 샘플과 같은 방향: speed > 0 이면 IN1 에 PWM)
constexpr int MOTOR_SIGN[WHEEL_COUNT] = {+1, +1, +1, +1};

// 속도 제어
constexpr int CONTROL_PERIOD_MS = 20;          // 50 Hz
constexpr int64_t CMD_TIMEOUT_US = 500000;     // 0.5초 동안 cmd_vel 이 없으면 정지
constexpr float MAX_LINEAR = 0.30f;            // m/s
constexpr float MAX_ANGULAR = 2.00f;           // rad/s
constexpr int PWM_MAX = 230;                   // 0 ~ 255
constexpr int PWM_MIN = 45;                    // 바퀴가 돌기 시작하는 최소 PWM (데드밴드)
constexpr float PWM_PER_MPS = 500.0f;          // 피드포워드: 1 m/s 당 PWM
constexpr bool USE_SPEED_PI = true;            // false 면 피드포워드만 (motor_teleop 방식)
constexpr float SPEED_KP = 300.0f;             // PWM / (m/s)
constexpr float SPEED_KI = 1500.0f;            // PWM / m
constexpr float SPEED_I_LIMIT = 0.05f;         // 적분값 제한 (anti-windup)

// LiDAR (LD06 계열: 230400 baud, 0x54 0x2C 헤더, 47바이트 패킷)
constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;
constexpr int LIDAR_PACKET_SIZE = 47;
constexpr bool LIDAR_CHECK_CRC = true;
// lidar_check 샘플 기준 라이다 각도: Front = 180, Left = 90, Right = 270, Back = 0 (시계 방향 증가)
constexpr float LIDAR_FRONT_DEG = 180.0f;
constexpr int SCAN_SIZE = 360;                 // 1도 간격
constexpr float SCAN_RANGE_MIN = 0.12f;        // m, 이보다 가까운 값은 로봇 자신으로 보고 버림
constexpr float SCAN_RANGE_MAX = 12.0f;        // m

// Task 우선순위 / 코어 / 스택
constexpr UBaseType_t CONTROL_TASK_PRIO = 7;
constexpr UBaseType_t LIDAR_TASK_PRIO = 6;
constexpr BaseType_t CONTROL_TASK_CORE = 1;
constexpr BaseType_t LIDAR_TASK_CORE = 1;
constexpr BaseType_t MICRO_ROS_TASK_CORE = 0;
constexpr uint32_t CONTROL_TASK_STACK = 4096;
constexpr uint32_t LIDAR_TASK_STACK = 4096;

// micro-ROS 발행 주기 / 연결 감시
constexpr unsigned int ODOM_PERIOD_MS = 50;    // 20 Hz
constexpr int64_t PING_PERIOD_US = 1000000;
constexpr int64_t TIME_SYNC_PERIOD_US = 30000000;
constexpr int MAX_PING_FAILS = 5;
constexpr int MAX_PUBLISH_FAILS = 40;


// ===================================================================================
// Task 간 공유 데이터
// ===================================================================================

// control_task -> micro_ros_task
struct OdomState {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    float v = 0.0f;
    float w = 0.0f;
    int64_t stamp_us = 0;
};

// micro_ros_task(/cmd_vel 콜백) -> control_task
struct CmdState {
    float v = 0.0f;
    float w = 0.0f;
    int64_t stamp_us = 0;
};

OdomState g_odom;
CmdState g_cmd;
portMUX_TYPE g_odom_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE g_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

// lidar_task -> micro_ros_task (완성된 스캔 1개)
float g_scan_ranges[SCAN_SIZE];
int64_t g_scan_stamp_us = 0;
float g_scan_time = 0.1f;
bool g_scan_ready = false;
portMUX_TYPE g_scan_mux = portMUX_INITIALIZER_UNLOCKED;

// 상태 로그용 카운터
volatile uint32_t g_lidar_packets = 0;
volatile uint32_t g_lidar_crc_errors = 0;
volatile uint32_t g_scans_completed = 0;


// ===================================================================================
// micro-ROS 객체
// ===================================================================================

rcl_publisher_t scan_publisher;
rcl_publisher_t odom_publisher;
rcl_subscription_t cmd_vel_subscriber;

sensor_msgs__msg__LaserScan scan_message;
nav_msgs__msg__Odometry odom_message;
geometry_msgs__msg__Twist cmd_vel_message;

// 메시지 문자열/배열 필드가 가리킬 고정 메모리 (micro-ROS 는 동적 할당을 피한다)
char scan_frame_id[] = "base_scan";
char odom_frame_id[] = "odom";
char base_frame_id[] = "base_footprint";
float scan_ranges_buffer[SCAN_SIZE];

// 시간 동기화: ROS 시간(ns) = esp_timer 시간(us) * 1000 + epoch_offset_ns
int64_t epoch_offset_ns = 0;
int publish_fail_streak = 0;


/**
 * @brief rcl/rclc 함수의 반환값을 검사하는 치명적 오류 처리 매크로.
 *
 * 초기화에 실패하면 Agent 와의 연결이 정상이 아니므로 ESP32 를 재시작해
 * 처음부터 다시 접속을 시도한다. (샘플은 task 만 종료해 리셋 버튼이 필요했다)
 */
#define RCCHECK(fn)                                                  \
    do {                                                             \
        rcl_ret_t rc = (fn);                                         \
        if (rc != RCL_RET_OK) {                                      \
            ESP_LOGE(TAG, "%s failed (%d) -> restart", #fn, (int)rc); \
            restart_robot();                                         \
        }                                                            \
    } while (0)


// ===================================================================================
// 공통 함수
// ===================================================================================

float clampf(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}


double normalize_angle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}


/**
 * @brief 모터를 멈추도록 명령을 0으로 만들고 ESP32 를 재시작한다.
 *
 * control_task 가 다음 주기(20ms)에 0 명령을 보고 PWM 을 끈 뒤 재시작된다.
 */
[[noreturn]] void restart_robot()
{
    portENTER_CRITICAL(&g_cmd_mux);
    g_cmd.v = 0.0f;
    g_cmd.w = 0.0f;
    g_cmd.stamp_us = 0;
    portEXIT_CRITICAL(&g_cmd_mux);

    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}


// ===================================================================================
// 모터 (LEDC PWM) — motor_teleop 샘플 구조
// ===================================================================================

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


void set_pwm(ledc_channel_t channel, uint32_t duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}


/**
 * @brief 바퀴 하나에 부호 있는 PWM(-255 ~ 255)을 적용한다.
 *
 * 양수면 IN1 에, 음수면 IN2 에 PWM 을 주고 반대쪽은 0 으로 둔다.
 */
void set_wheel(int wheel, int pwm)
{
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


void drive(int left_pwm, int right_pwm)
{
    set_wheel(FL, left_pwm);
    set_wheel(RL, left_pwm);
    set_wheel(FR, right_pwm);
    set_wheel(RR, right_pwm);
}


void motor_init()
{
    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = LEDC_TIMER_8_BIT;  // duty 0 ~ 255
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


// ===================================================================================
// 엔코더 (PCNT 하드웨어 카운터)
// ===================================================================================

/*
 * encoder_check 샘플은 GPIO 인터럽트로 A/B 상 변화를 하나씩 셌다.
 * 바퀴 4개 x 2상 x 양 에지를 인터럽트로 세면 0.3 m/s 에서 초당 약 5만 번 인터럽트가 걸려
 * Wi-Fi 와 LiDAR UART 처리에 지연을 줄 수 있으므로, ESP32 에 내장된 PCNT(Pulse Counter)로
 * 같은 4체배 디코딩을 하드웨어에서 수행한다. CPU 는 주기마다 누적값만 읽는다.
 */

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


/**
 * @brief 바퀴 하나의 A/B 상을 PCNT 유닛 하나에 연결해 4체배 쿼드러처 카운터로 설정한다.
 *
 * 채널 A: A상 에지를 세고 B상 레벨로 방향 판단
 * 채널 B: B상 에지를 세고 A상 레벨로 방향 판단
 * -> A/B 상승/하강 에지 4개를 모두 세므로 encoder_check 의 transition table 과 같은 결과
 */
void encoder_init_one(int wheel)
{
    constexpr int LIMIT = 30000;

    pcnt_unit_config_t unit_config = {};
    unit_config.low_limit = -LIMIT;
    unit_config.high_limit = LIMIT;
    unit_config.flags.accum_count = 1;  // 16비트 한계를 넘으면 소프트웨어로 누적
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &encoder_units[wheel]));

    pcnt_glitch_filter_config_t filter_config = {};
    filter_config.max_glitch_ns = 1000;  // 1us 보다 짧은 노이즈 무시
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

    // accum_count 가 동작하려면 한계값에 watch point 가 있어야 한다
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_units[wheel], LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_units[wheel], -LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(encoder_units[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder_units[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_start(encoder_units[wheel]));
}


int read_encoder(int wheel)
{
    int count = 0;
    pcnt_unit_get_count(encoder_units[wheel], &count);
    return count * ENCODER_SIGN[wheel];
}


// ===================================================================================
// control_task: 엔코더 -> 오도메트리 -> 속도 제어 -> PWM
// ===================================================================================

struct SideController {
    float integral = 0.0f;

    /**
     * @brief 한쪽(좌 또는 우) 바퀴들의 목표 속도와 측정 속도로 PWM 을 계산한다.
     *
     * PWM = 피드포워드(목표 속도에 비례 + 데드밴드 보상) + PI(속도 오차)
     * 목표가 0 이면 적분값을 비우고 바로 0 을 낸다 (정지 시 떨림 방지).
     */
    int update(float target, float measured, float dt)
    {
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

        // 목표와 반대 방향으로는 구동하지 않는다 (감속은 PWM 을 줄여서)
        if (pwm * target < 0.0f) {
            pwm = 0.0f;
        }
        return static_cast<int>(clampf(pwm, -PWM_MAX, PWM_MAX));
    }
};


/**
 * @brief 50 Hz 로 엔코더를 읽어 오도메트리를 계산하고 모터 속도를 제어하는 FreeRTOS task.
 *
 * 가장 높은 우선순위로 정확한 주기(vTaskDelayUntil)를 지킨다.
 * 속도 = 거리 / 시간 이므로 주기가 흔들리면 속도와 오도메트리가 바로 틀어지기 때문이다.
 * 통신(micro_ros_task)이 Wi-Fi 지연으로 멈춰도 이 task 는 계속 돌며,
 * cmd_vel 이 0.5초 이상 끊기면 스스로 모터를 멈춘다.
 */
void control_task(void *argument)
{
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

        // 1. 바퀴별 이동 거리
        float distance[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; ++i) {
            const int count = read_encoder(i);
            distance[i] = static_cast<float>(count - last_count[i]) * METERS_PER_COUNT;
            last_count[i] = count;
        }

        // 2. 좌/우 평균 (앞뒤 바퀴가 같은 쪽을 구동)
        const float d_left = 0.5f * (distance[FL] + distance[RL]);
        const float d_right = 0.5f * (distance[FR] + distance[RR]);

        // 3. 차동 구동 오도메트리 (중간 각도로 적분)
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

        // 4. 최신 cmd_vel (끊겼으면 정지)
        CmdState cmd;
        portENTER_CRITICAL(&g_cmd_mux);
        cmd = g_cmd;
        portEXIT_CRITICAL(&g_cmd_mux);

        if (now_us - cmd.stamp_us > CMD_TIMEOUT_US) {
            cmd.v = 0.0f;
            cmd.w = 0.0f;
        }

        // 5. (v, w) -> 좌/우 목표 속도 -> PWM
        const float target_left = cmd.v - cmd.w * EFFECTIVE_SEPARATION * 0.5f;
        const float target_right = cmd.v + cmd.w * EFFECTIVE_SEPARATION * 0.5f;

        const int left_pwm = left_controller.update(target_left, d_left / dt, dt);
        const int right_pwm = right_controller.update(target_right, d_right / dt, dt);

        drive(left_pwm, right_pwm);
    }
}


// ===================================================================================
// lidar_task: LD06 패킷 -> 360개 거리 배열
// ===================================================================================

uint8_t packet[LIDAR_PACKET_SIZE];


uint16_t read_uint16(uint8_t low, uint8_t high)
{
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}


/**
 * @brief LD06 패킷의 CRC8 (다항식 0x4D) 을 계산한다.
 *
 * 패킷 앞 46바이트로 계산한 값이 마지막 바이트와 같아야 정상 패킷이다.
 * Wi-Fi 등 노이즈로 깨진 패킷이 엉뚱한 거리(벽이 없는 곳의 점)로 들어가는 것을 막는다.
 */
uint8_t crc8(const uint8_t *data, int length)
{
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


void lidar_uart_init()
{
    uart_config_t config = {};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    // 230400 baud = 약 23 KB/s, 4 KB 버퍼면 약 170 ms 분량을 보관
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(
        LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}


bool read_exact(uint8_t *buffer, size_t length)
{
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


/**
 * @brief 0x54, 0x2C 헤더를 찾은 뒤 나머지 45바이트를 읽어 패킷 하나를 완성한다.
 *
 * uart_read_bytes 는 데이터가 올 때까지 task 를 block 시키므로
 * 데이터를 기다리는 동안 CPU 는 다른 task 에 양보된다.
 */
bool read_lidar_packet()
{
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


/**
 * @brief 라이다 각도(시계 방향, 0도 = 로봇 뒤)를 ROS 스캔 인덱스(반시계 방향, 0 = 로봇 앞)로 바꾼다.
 *
 * ROS 각도 = 정면 각도 - 라이다 각도
 *   라이다 180 (앞) -> 0,  라이다 90 (왼쪽) -> 90,  라이다 270 (오른쪽) -> -90 = 270
 */
int lidar_angle_to_index(float lidar_deg)
{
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


/**
 * @brief LD06 를 계속 읽어 한 바퀴마다 360개 거리 배열(LaserScan ranges)을 만드는 FreeRTOS task.
 *
 * 패킷 하나에는 12개 측정점이 있고, 1도 칸 하나에 점이 여러 개 들어오면 가장 가까운 값을 쓴다.
 * 측정되지 않은 칸은 +inf (REP-117: 반사 없음) 로 둔다.
 * 라이다 각도가 360 -> 0 으로 넘어가면 한 바퀴 완료로 보고 공유 버퍼로 복사한다.
 */
void lidar_task(void *argument)
{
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

        // 각도는 0.01도 단위
        const float start_angle = read_uint16(packet[4], packet[5]) / 100.0f;
        float end_angle = read_uint16(packet[42], packet[43]) / 100.0f;
        if (end_angle < start_angle) {
            end_angle += 360.0f;
        }
        const float step = (end_angle - start_angle) / 11.0f;

        for (int i = 0; i < 12; ++i) {
            const int offset = 6 + i * 3;  // 거리 2바이트 + 신뢰도 1바이트
            const uint16_t distance_mm = read_uint16(packet[offset], packet[offset + 1]);

            float angle = start_angle + step * static_cast<float>(i);
            if (angle >= 360.0f) {
                angle -= 360.0f;
            }

            // 한 바퀴 완료: 완성된 스캔을 공유 버퍼로 넘기고 새 바퀴 시작
            if (previous_angle > 300.0f && angle < 60.0f) {
                const int64_t now_us = esp_timer_get_time();
                const int64_t scan_us = now_us - rotation_start_us;

                portENTER_CRITICAL(&g_scan_mux);
                std::memcpy(g_scan_ranges, bins, sizeof(bins));
                // 스캔 시각은 한 바퀴의 가운데 시점으로 (로봇이 움직이는 동안의 평균 위치)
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


// ===================================================================================
// micro_ros_task: Agent 연결, 발행/구독
// ===================================================================================

builtin_interfaces__msg__Time to_ros_time(int64_t esp_time_us)
{
    const int64_t ns = esp_time_us * 1000 + epoch_offset_ns;
    builtin_interfaces__msg__Time t;
    t.sec = static_cast<int32_t>(ns / 1000000000LL);
    t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    return t;
}


/**
 * @brief Agent(PC)의 시계와 시간을 맞춘다.
 *
 * Nav2 는 /scan 시각에 맞는 TF 를 찾기 때문에 ESP32 가 찍는 stamp 가 PC 시간과 같아야 한다.
 * 부팅 후 경과 시간(esp_timer)과 PC epoch 시간의 차이를 저장해 두고 stamp 계산에 쓴다.
 */
bool sync_time()
{
    if (rmw_uros_sync_session(1000) != RMW_RET_OK || !rmw_uros_epoch_synchronized()) {
        return false;
    }
    epoch_offset_ns = rmw_uros_epoch_nanos() - esp_timer_get_time() * 1000;
    return true;
}


void count_publish(rcl_ret_t rc)
{
    publish_fail_streak = (rc == RCL_RET_OK) ? 0 : publish_fail_streak + 1;
}


/**
 * @brief /cmd_vel 수신 콜백: 최신 속도 명령을 control_task 에 넘긴다.
 */
void cmd_vel_callback(const void *msg_in)
{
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


/**
 * @brief 50ms 마다 control_task 가 계산한 오도메트리를 /odom 으로 발행한다.
 *
 * PC 의 odom_dynamic_tf 노드가 이 메시지로 odom -> base_footprint TF 를 만든다.
 */
void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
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


/**
 * @brief lidar_task 가 스캔을 완성했으면 /scan 으로 발행한다.
 */
void publish_scan_if_ready()
{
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


void init_messages()
{
    // LaserScan: 0 ~ 359도, 1도 간격, base_scan 기준 (x = 로봇 정면, 반시계 방향)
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

    // 공분산 대각 성분 (x, y, z, roll, pitch, yaw): 평면 로봇이라 z/roll/pitch 는 크게
    const double pose_cov[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.05};
    const double twist_cov[6] = {0.01, 1e6, 1e6, 1e6, 1e6, 0.05};
    for (int i = 0; i < 6; ++i) {
        odom_message.pose.covariance[i * 7] = pose_cov[i];
        odom_message.twist.covariance[i * 7] = twist_cov[i];
    }
}


/**
 * @brief micro-ROS 노드를 만들고 /scan, /odom 발행과 /cmd_vel 구독을 처리하는 FreeRTOS task.
 *
 * 세 task 중 우선순위가 가장 낮다. Wi-Fi 통신은 지연이 생길 수 있는데,
 * 여기서 기다리는 동안에도 control_task 와 lidar_task 는 영향을 받지 않는다.
 * Agent 연결이 끊기면(ping 실패, 발행 연속 실패) 모터를 멈추고 재시작해 다시 접속한다.
 */
void micro_ros_task(void *argument)
{
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(
        CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));

    // Agent 가 켜질 때까지 기다린다 (먼저 켜도 리셋 버튼이 필요 없도록)
    while (rmw_uros_ping_agent_options(1000, 1, rmw_options) != RMW_RET_OK) {
        ESP_LOGW(TAG, "waiting for micro-ROS agent %s:%s",
                 CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "pcb_robot_mcu", "", &support));

    // LaserScan(약 1.5 KB), Odometry(약 0.7 KB)는 UDP 패킷 하나(MTU 512)보다 커서
    // 조각 전송이 되는 Reliable QoS 로 발행한다 (Best Effort 는 MTU 를 넘을 수 없음)
    RCCHECK(rclc_publisher_init_default(
        &scan_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));
    RCCHECK(rclc_publisher_init_default(
        &odom_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    // Reliable 발행이 Wi-Fi 상태에 따라 오래 block 되지 않도록 대기 시간 제한
    // (이 함수는 rmw 계층 핸들을 받으므로 rcl publisher 에서 꺼내서 넘긴다)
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

        // 2초마다 상태 출력 (idf.py monitor)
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

} // namespace


extern "C" void app_main(void)
{
    // 부팅 직후 모터가 움직이지 않도록 PWM 을 먼저 0 으로 설정
    motor_init();
    drive(0, 0);

    // Wi-Fi 연결 (menuconfig 의 SSID/Password)
    ESP_ERROR_CHECK(uros_network_interface_initialize());

    // 우선순위: 제어(7) > 라이다(6) > 통신(5)
    // Wi-Fi 내부 task 가 core 0 에서 돌기 때문에 시간에 민감한 제어/라이다는 core 1 에 고정
    xTaskCreatePinnedToCore(control_task, "control_task", CONTROL_TASK_STACK,
                            nullptr, CONTROL_TASK_PRIO, nullptr, CONTROL_TASK_CORE);

    xTaskCreatePinnedToCore(lidar_task, "lidar_task", LIDAR_TASK_STACK,
                            nullptr, LIDAR_TASK_PRIO, nullptr, LIDAR_TASK_CORE);

    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                            nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr, MICRO_ROS_TASK_CORE);
}
