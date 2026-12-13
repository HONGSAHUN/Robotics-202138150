// 최종 프로젝트 펌웨어: PCB 로봇 (ESP32 + micro-ROS, WiFi UDP)
//
//   /cmd_vel 구독 → vL, vR → 좌우 모터 PWM   [1단계] motor_teleop 샘플 + 수업 차동 구동 식
//   /scan    발행 ← LiDAR 한 바퀴 (360개)     [2단계] lidar_check 샘플 기반
//   /odom    발행 ← 좌우 바퀴 엔코더 적분     [3단계] encoder_check 샘플 기반
//
// 실행 구조 (FreeRTOS)
//   - 엔코더 ISR    : 바퀴 엔코더 A/B 신호가 바뀔 때마다 count 증감 (interrupt)
//   - lidar_task    : UART로 LiDAR packet을 계속 읽어 한 바퀴를 모음 (우선순위 4)
//   - micro_ros_task: /cmd_vel 처리, 20 Hz로 odom 계산과 발행, 모인 scan 발행 (우선순위 5)
//   micro-ROS의 rcl 함수는 여러 Task에서 동시에 부르면 안전하지 않아서,
//   발행과 구독은 micro_ros_task 하나에서만 하고 lidar_task는 데이터만 넘긴다.

#include <unistd.h>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/laser_scan.h>

#include <rmw_microros/rmw_microros.h>
#include <rmw_microxrcedds_c/config.h>

// 통신 방식은 app-colcon.meta로 정한다
//   WiFi UDP : app-colcon.meta 없음 (RMW_UXRCE_TRANSPORT_UDP)
//   USB 시리얼 : app-colcon.meta에 -DRMW_UXRCE_TRANSPORT=custom (RMW_UXRCE_TRANSPORT_CUSTOM)
#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
#include "esp32_serial_transport.h"
#endif


namespace
{

// =====================================================================
// 실제 로봇에서 확인하고 고칠 값 (수업가이드 69, 70번 테스트 결과로 정함)
// 12/13 확인 결과는 각 항목에 적었다 (README 7.2, 8.3.1)
// =====================================================================

// 수업 실습 환경의 Domain ID. PC의 echo $ROS_DOMAIN_ID 값과 같아야 한다
constexpr size_t ROS_DOMAIN_ID = 9;

// 엔코더 방향: 로봇을 손으로 앞으로 밀었을 때 count가 줄어드는 바퀴는 -1로 바꾼다
// 12/13 확인함 : 앞으로 밀면 /odom의 x가 늘어나 모두 1 그대로 둔다
constexpr int ENC_SIGN_FL = 1;
constexpr int ENC_SIGN_RL = 1;
constexpr int ENC_SIGN_FR = 1;
constexpr int ENC_SIGN_RR = 1;

// LiDAR 방향: lidar_check 샘플 기준 원시 각도로 정면 = 180도, 왼쪽 = 90도, 오른쪽 = 270도
// (각도가 시계 방향으로 커짐). RViz에서 스캔이 실제 벽과 다르게 보이면 여기를 확인한다
// 12/13 확인함 : 로봇 주변 물체 위치가 RViz와 일치해 180 그대로 둔다
constexpr int LIDAR_FRONT_RAW_DEG = 180;
constexpr bool LIDAR_CLOCKWISE = true;

// 로봇 치수 (수업가이드 H)
constexpr float WHEEL_RADIUS = 0.0325f;      // R [m]
constexpr float WHEEL_SEPARATION = 0.145f;   // L [m], 제자리 한 바퀴 회전으로 보정 가능

// 엔코더 1회전 pulse 수 (encoder_check 샘플), A/B 상승과 하강을 모두 세므로 4배
// 확인하지 못함 : 바퀴를 손으로 정확히 한 바퀴 돌려 count가 약 8332 늘어나는지 (수업 : 이미 4배인 값에 또 4를 곱하지 않기)
constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;


// =====================================================================
// 공통
// =====================================================================

constexpr char TAG[] = "pcb_robot_mcu";
constexpr float PI_F = 3.14159265f;

// node, publisher처럼 실패하면 더 진행할 수 없는 초기화에 사용
#define RCCHECK(fn)                           \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        if (rc != RCL_RET_OK) {               \
            ESP_LOGE(TAG, "RCCHECK failed: %s (%d)", #fn, static_cast<int>(rc)); \
            vTaskDelete(nullptr);             \
        }                                     \
    } while (0)

// node, publisher, subscriber 생성처럼 Agent 응답을 기다리는 호출에 사용.
// WiFi(특히 휴대폰 핫스팟)에서 응답이 늦어 한 번 시간 초과가 나도, 잠시 뒤 다시 시도한다
#define RCRETRY(fn)                           \
    do {                                      \
        rcl_ret_t rc = RCL_RET_ERROR;         \
        for (int attempt = 1; attempt <= 10; ++attempt) { \
            rc = (fn);                        \
            if (rc == RCL_RET_OK) break;      \
            ESP_LOGW(TAG, "retry %d/10: %s (%d)", attempt, #fn, static_cast<int>(rc)); \
            vTaskDelay(pdMS_TO_TICKS(500));   \
        }                                     \
        if (rc != RCL_RET_OK) {               \
            ESP_LOGE(TAG, "RCRETRY failed: %s (%d)", #fn, static_cast<int>(rc)); \
            vTaskDelete(nullptr);             \
        }                                     \
    } while (0)

// publish처럼 한 번 실패해도 계속 진행해도 되는 호출에 사용
#define RCSOFTCHECK(fn)                       \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        (void)rc;                             \
    } while (0)


// ROS 메시지의 문자열 필드가 고정 버퍼를 가리키게 한다 (동적 할당 없이)
void set_string(rosidl_runtime_c__String &field, char *buffer) {
    field.data = buffer;
    field.size = strlen(buffer);
    field.capacity = field.size + 1;
}


// PC(Agent)와 맞춘 시간으로 stamp를 채운다.
// 동기화 전이면 0으로 둔다 (PC의 odom_dynamic_tf는 0이면 PC 시간으로 대신함)
void fill_stamp(builtin_interfaces__msg__Time &stamp) {
    if (rmw_uros_epoch_synchronized()) {
        int64_t ns = rmw_uros_epoch_nanos();
        stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
        stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    }
    else {
        stamp.sec = 0;
        stamp.nanosec = 0;
    }
}


// =====================================================================
// [1단계] 모터: /cmd_vel → 좌우 PWM  (motor_teleop 샘플과 같음)
// =====================================================================

// Motor GPIO (수업가이드 G)
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

// 바퀴 선속도가 이 값일 때 PWM 최대값(MOTOR_MAX_PWM)을 낸다 (motor_teleop 샘플의 MAX_LINEAR 0.30)
// 확인하지 못함 : 최대 PWM으로 직진시켜 /odom의 속도를 보고 실제 값으로 고칠 수 있다
// Nav2 MPPI의 vx_max도 이 값 이하로 맞춘다
constexpr float MAX_WHEEL_SPEED = 0.30f;   // m/s

// PWM 0 ~ 255 중 실제로 쓸 최대값
constexpr int MOTOR_MAX_PWM = 180;

// 바퀴가 돌기 시작하는 최소 PWM. 이보다 작으면 마찰 때문에 안 돌 수 있다
// 확인하지 못함 : 느린 회전 명령에서 바퀴가 안 돌면 올린다 (0이면 보정 없음)
// 12/13 teleop 기본 회전(1.0 rad/s, 계산상 PWM 약 43)에서 제자리 회전이 안 됐다 (README 8.3.1의 ⑤)
constexpr int MOTOR_MIN_PWM = 0;

// 명령이 1초 끊기면 자동 정지 (통신이 끊겨도 로봇이 계속 달리지 않게)
constexpr int64_t CMD_TIMEOUT_US = 1000000;

// LEDC (ESP32의 PWM 장치)
constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 5000;

constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;

rcl_subscription_t cmd_vel_subscriber;
geometry_msgs__msg__Twist cmd_vel_message;

int64_t last_cmd_time_us = 0;
bool command_active = false;


void set_pwm(ledc_channel_t channel, uint32_t duty) {
    if (duty > 255) {
        duty = 255;
    }
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}


// speed > 0 이면 IN1, speed < 0 이면 IN2에 PWM을 준다 (방향 전환)
void set_motor(ledc_channel_t in1, ledc_channel_t in2, int speed) {
    set_pwm(in1, 0);
    set_pwm(in2, 0);

    if (speed > 0) {
        set_pwm(in1, static_cast<uint32_t>(speed));
    }
    else if (speed < 0) {
        set_pwm(in2, static_cast<uint32_t>(-speed));
    }
}


void drive(int left_speed, int right_speed) {
    set_motor(FL_IN1_CH, FL_IN2_CH, left_speed);
    set_motor(RL_IN1_CH, RL_IN2_CH, left_speed);
    set_motor(FR_IN1_CH, FR_IN2_CH, right_speed);
    set_motor(RR_IN1_CH, RR_IN2_CH, right_speed);
}


void stop_motors() {
    drive(0, 0);
}


void motor_init() {
    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_config.freq_hz = MOTOR_PWM_FREQUENCY;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    struct MotorChannel {
        int gpio;
        ledc_channel_t channel;
    };

    const MotorChannel motor_channels[] = {
        {FR_IN1, FR_IN1_CH}, {FR_IN2, FR_IN2_CH},
        {FL_IN1, FL_IN1_CH}, {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH}, {RR_IN2, RR_IN2_CH},
        {RL_IN1, RL_IN1_CH}, {RL_IN2, RL_IN2_CH}
    };

    for (const auto &motor : motor_channels) {
        ledc_channel_config_t config = {};
        config.gpio_num = motor.gpio;
        config.speed_mode = MOTOR_LEDC_MODE;
        config.channel = motor.channel;
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = MOTOR_LEDC_TIMER;
        config.duty = 0;
        config.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }
}


// 바퀴 선속도 [m/s] → PWM (부호는 방향)
int wheel_speed_to_pwm(float wheel_speed) {
    if (std::fabs(wheel_speed) < 0.001f) {
        return 0;
    }
    float ratio = std::fmin(std::fabs(wheel_speed) / MAX_WHEEL_SPEED, 1.0f);
    int pwm = MOTOR_MIN_PWM + static_cast<int>(ratio * (MOTOR_MAX_PWM - MOTOR_MIN_PWM));
    return wheel_speed > 0.0f ? pwm : -pwm;
}


void cmd_vel_callback(const void *msg_in) {
    if (msg_in == nullptr) {
        return;
    }

    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);

    float v = static_cast<float>(msg->linear.x);       // 선속도 [m/s]
    float w = static_cast<float>(msg->angular.z);      // 각속도 [rad/s], 반시계 +

    // 차동 구동 (수업 녹음) : vL = v − ωL/2,  vR = v + ωL/2
    float v_left = v - w * WHEEL_SEPARATION / 2.0f;
    float v_right = v + w * WHEEL_SEPARATION / 2.0f;

    // 한쪽이 최대 속도를 넘으면 좌우 비율을 유지한 채 함께 줄인다 (회전 반경 유지)
    float scale = std::fmax(1.0f, std::fmax(std::fabs(v_left), std::fabs(v_right)) / MAX_WHEEL_SPEED);
    v_left /= scale;
    v_right /= scale;

    // 바퀴 속도는 PWM과 같은 값이 아니므로, 최대 속도 대비 비율로 PWM을 정한다
    drive(wheel_speed_to_pwm(v_left), wheel_speed_to_pwm(v_right));

    last_cmd_time_us = esp_timer_get_time();
    command_active = std::fabs(v_left) > 0.001f || std::fabs(v_right) > 0.001f;
}


// =====================================================================
// [2단계] LiDAR → /scan  (packet 읽기는 lidar_check 샘플과 같음)
// =====================================================================

#define LIDAR_RX 16

constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;
constexpr int SCAN_POINTS = 360;   // 1도 간격

// LiDAR packet은 총 47바이트 (header 0x54 0x2C + 12개 측정점)
uint8_t packet[47];

// lidar_task 안에서만 쓰는 원시 데이터: 원시 각도(0 ~ 359) 별 거리 [mm]
uint16_t distances[SCAN_POINTS] = {0};
float previous_angle = -1.0f;

// lidar_task → micro_ros_task 로 넘기는 한 바퀴 데이터 (ROS 각도 순서, [m])
float shared_ranges[SCAN_POINTS] = {0};
float shared_scan_period_s = 0.1f;
bool scan_ready = false;
portMUX_TYPE scan_mux = portMUX_INITIALIZER_UNLOCKED;

// micro_ros_task가 발행할 때 쓰는 메시지와 버퍼
sensor_msgs__msg__LaserScan scan_msg = {};
float scan_ranges_out[SCAN_POINTS] = {0};
char scan_frame_id[] = "base_scan";
rcl_publisher_t scan_publisher;


uint16_t read_uint16(uint8_t low, uint8_t high) {
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}


void lidar_uart_init() {
    uart_config_t config = {};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    // RX buffer를 샘플(2048)보다 넉넉히: 통신 Task가 먼저 돌아도 데이터가 넘치지 않게
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(
        uart_set_pin(LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}


// 요청한 길이만큼 다 받을 때까지 읽는다 (중간에 20ms 동안 안 오면 실패)
bool read_exact(uint8_t *buffer, size_t length) {
    size_t received = 0;

    while (received < length) {
        int count = uart_read_bytes(
            LIDAR_UART, buffer + received, length - received, pdMS_TO_TICKS(20));

        if (count <= 0) {
            return false;
        }
        received += static_cast<size_t>(count);
    }
    return true;
}


// header 0x54 0x2C를 찾아 packet 하나(47바이트)를 읽는다
bool read_lidar_packet() {
    uint8_t value;

    while (true) {
        if (uart_read_bytes(LIDAR_UART, &value, 1, pdMS_TO_TICKS(20)) != 1) {
            return false;
        }
        if (value != 0x54) {
            continue;
        }

        uint8_t second;
        if (!read_exact(&second, 1)) {
            return false;
        }
        if (second != 0x2C) {
            continue;
        }

        packet[0] = 0x54;
        packet[1] = 0x2C;
        return read_exact(&packet[2], 45);
    }
}


// packet의 12개 측정점을 원시 각도별로 저장. 한 바퀴가 끝났으면 true
bool process_packet() {
    float start_angle = read_uint16(packet[4], packet[5]) / 100.0f;
    float end_angle = read_uint16(packet[42], packet[43]) / 100.0f;

    if (end_angle < start_angle) {
        end_angle += 360.0f;
    }

    float angle_step = (end_angle - start_angle) / 11.0f;
    bool scan_complete = false;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;   // 측정점 하나 = 거리 2바이트 + confidence 1바이트
        uint16_t distance = read_uint16(packet[index], packet[index + 1]);

        float angle = start_angle + angle_step * i;
        if (angle >= 360.0f) {
            angle -= 360.0f;
        }

        // 360도 → 0도로 넘어가면 한 바퀴 완료
        if (previous_angle > 300.0f && angle < 60.0f) {
            scan_complete = true;
        }

        int degree = static_cast<int>(angle + 0.5f);
        if (degree >= SCAN_POINTS) {
            degree = 0;
        }

        if (distance > 0) {
            distances[degree] = distance;
        }
        previous_angle = angle;
    }

    return scan_complete;
}


// ROS 각도(로봇 정면 0도, 반시계 방향 +)를 LiDAR 원시 각도 index로 바꾼다
//   예) 샘플 기준: 정면 ROS 0도 → 원시 180도, 왼쪽 ROS 90도 → 원시 90도
int ros_to_raw_index(int ros_deg) {
    int raw = LIDAR_CLOCKWISE ? (LIDAR_FRONT_RAW_DEG - ros_deg) : (LIDAR_FRONT_RAW_DEG + ros_deg);
    raw %= SCAN_POINTS;
    if (raw < 0) {
        raw += SCAN_POINTS;
    }
    return raw;
}


// LiDAR를 계속 읽다가 한 바퀴가 모이면 ROS 순서로 바꿔 micro_ros_task에 넘긴다
void lidar_task(void *argument) {
    (void)argument;

    lidar_uart_init();
    int64_t last_revolution_us = esp_timer_get_time();

    while (true) {
        if (!read_lidar_packet()) {
            continue;   // uart_read_bytes가 최대 20ms 기다리므로 그동안 다른 Task가 실행된다
        }
        if (!process_packet()) {
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        float period_s = static_cast<float>(now_us - last_revolution_us) / 1e6f;
        last_revolution_us = now_us;

        portENTER_CRITICAL(&scan_mux);
        for (int i = 0; i < SCAN_POINTS; i++) {
            uint16_t mm = distances[ros_to_raw_index(i)];
            shared_ranges[i] = (mm > 0) ? mm / 1000.0f : 0.0f;   // 0 = 측정 없음 (range_min 미만이라 Nav2가 무시)
        }
        shared_scan_period_s = period_s;
        scan_ready = true;
        portEXIT_CRITICAL(&scan_mux);

        // 이전 바퀴의 값이 남아 유령 장애물이 되지 않도록 비운다
        memset(distances, 0, sizeof(distances));
    }
}


void scan_msg_init() {
    set_string(scan_msg.header.frame_id, scan_frame_id);

    scan_msg.angle_min = 0.0f;
    scan_msg.angle_increment = 2.0f * PI_F / SCAN_POINTS;
    scan_msg.angle_max = scan_msg.angle_increment * (SCAN_POINTS - 1);
    scan_msg.range_min = 0.05f;
    scan_msg.range_max = 12.0f;   // LiDAR 사양에 맞게 확인

    scan_msg.ranges.data = scan_ranges_out;
    scan_msg.ranges.size = SCAN_POINTS;
    scan_msg.ranges.capacity = SCAN_POINTS;

    scan_msg.intensities.data = nullptr;
    scan_msg.intensities.size = 0;
    scan_msg.intensities.capacity = 0;
}


// lidar_task가 넘긴 한 바퀴가 있으면 /scan으로 발행
void publish_scan_if_ready() {
    bool have_scan = false;
    float period_s = 0.1f;

    portENTER_CRITICAL(&scan_mux);
    if (scan_ready) {
        memcpy(scan_ranges_out, shared_ranges, sizeof(scan_ranges_out));
        period_s = shared_scan_period_s;
        scan_ready = false;
        have_scan = true;
    }
    portEXIT_CRITICAL(&scan_mux);

    if (!have_scan) {
        return;
    }

    scan_msg.scan_time = period_s;
    scan_msg.time_increment = period_s / SCAN_POINTS;
    fill_stamp(scan_msg.header.stamp);

    RCSOFTCHECK(rcl_publish(&scan_publisher, &scan_msg, nullptr));
}


// =====================================================================
// [3단계] 엔코더 → /odom  (quadrature 판별은 encoder_check 샘플과 같음)
// =====================================================================

// Encoder GPIO (수업가이드 G)
#define FL_ENC_A 4
#define FL_ENC_B 14
#define RL_ENC_A 18
#define RL_ENC_B 13
#define FR_ENC_A 35
#define FR_ENC_B 34
#define RR_ENC_A 33
#define RR_ENC_B 32

struct Encoder {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    int sign;                     // 앞으로 갈 때 +가 되도록 맞추는 부호
    volatile int32_t count;
    volatile uint8_t previous_state;
};

enum WheelIndex { FL = 0, RL = 1, FR = 2, RR = 3, WHEEL_COUNT = 4 };

Encoder encoders[WHEEL_COUNT] = {
    {static_cast<gpio_num_t>(FL_ENC_A), static_cast<gpio_num_t>(FL_ENC_B), ENC_SIGN_FL, 0, 0},
    {static_cast<gpio_num_t>(RL_ENC_A), static_cast<gpio_num_t>(RL_ENC_B), ENC_SIGN_RL, 0, 0},
    {static_cast<gpio_num_t>(FR_ENC_A), static_cast<gpio_num_t>(FR_ENC_B), ENC_SIGN_FR, 0, 0},
    {static_cast<gpio_num_t>(RR_ENC_A), static_cast<gpio_num_t>(RR_ENC_B), ENC_SIGN_RR, 0, 0},
};

portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

// (이전 상태 2bit, 현재 상태 2bit) → +1, -1, 0. ISR에서 읽으므로 RAM에 둔다
DRAM_ATTR const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


// A 또는 B 신호가 바뀔 때마다 실행. arg = 해당 바퀴의 Encoder
void IRAM_ATTR encoder_isr(void *arg) {
    Encoder *encoder = static_cast<Encoder *>(arg);

    uint8_t current_state = static_cast<uint8_t>(
        (gpio_get_level(encoder->pin_a) << 1) | gpio_get_level(encoder->pin_b));
    uint8_t transition = static_cast<uint8_t>((encoder->previous_state << 2) | current_state);

    portENTER_CRITICAL_ISR(&encoder_mux);
    encoder->count += transition_table[transition];
    encoder->previous_state = current_state;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}


void encoder_init() {
    gpio_config_t config = {};
    config.pin_bit_mask = 0;
    for (const auto &encoder : encoders) {
        config.pin_bit_mask |= (1ULL << encoder.pin_a) | (1ULL << encoder.pin_b);
    }
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&config));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    for (auto &encoder : encoders) {
        encoder.previous_state = static_cast<uint8_t>(
            (gpio_get_level(encoder.pin_a) << 1) | gpio_get_level(encoder.pin_b));
        ESP_ERROR_CHECK(gpio_isr_handler_add(encoder.pin_a, encoder_isr, &encoder));
        ESP_ERROR_CHECK(gpio_isr_handler_add(encoder.pin_b, encoder_isr, &encoder));
    }
}


// 네 바퀴의 count를 한꺼번에 읽는다 (ISR이 중간에 바꾸지 못하게)
void read_counts(int32_t counts[WHEEL_COUNT]) {
    portENTER_CRITICAL(&encoder_mux);
    for (int i = 0; i < WHEEL_COUNT; i++) {
        counts[i] = encoders[i].sign * encoders[i].count;
    }
    portEXIT_CRITICAL(&encoder_mux);
}


constexpr unsigned int ODOM_PERIOD_MS = 50;   // 20 Hz

nav_msgs__msg__Odometry odom_msg = {};
char odom_frame_id[] = "odom";
char base_frame_id[] = "base_footprint";
rcl_publisher_t odom_publisher;

// 적분 중인 로봇 위치와 방향
float odom_x = 0.0f;
float odom_y = 0.0f;
float odom_theta = 0.0f;
float previous_left_count = 0.0f;
float previous_right_count = 0.0f;
int64_t previous_odom_us = 0;
bool odom_started = false;


void odom_msg_init() {
    set_string(odom_msg.header.frame_id, odom_frame_id);
    set_string(odom_msg.child_frame_id, base_frame_id);
}


// 20 Hz timer: 엔코더 변화량 → 이동 거리 → x, y, θ 적분 → /odom 발행
void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    (void)last_call_time;
    if (timer == nullptr) {
        return;
    }

    int32_t counts[WHEEL_COUNT];
    read_counts(counts);
    int64_t now_us = esp_timer_get_time();

    // 좌우 각각 앞뒤 두 바퀴의 평균
    float left_count = 0.5f * static_cast<float>(counts[FL] + counts[RL]);
    float right_count = 0.5f * static_cast<float>(counts[FR] + counts[RR]);

    if (!odom_started) {
        previous_left_count = left_count;
        previous_right_count = right_count;
        previous_odom_us = now_us;
        odom_started = true;
        return;
    }

    float dt = static_cast<float>(now_us - previous_odom_us) / 1e6f;
    if (dt <= 0.0f) {
        return;
    }

    // Δs = 2πR × ΔN / C
    float meters_per_count = 2.0f * PI_F * WHEEL_RADIUS / COUNT_PER_REV;
    float ds_left = (left_count - previous_left_count) * meters_per_count;
    float ds_right = (right_count - previous_right_count) * meters_per_count;

    previous_left_count = left_count;
    previous_right_count = right_count;
    previous_odom_us = now_us;

    // Δs_robot = (Δs_R + Δs_L) / 2,  Δθ = (Δs_R − Δs_L) / L
    float ds = 0.5f * (ds_right + ds_left);
    float dtheta = (ds_right - ds_left) / WHEEL_SEPARATION;

    // 구간 중간 방향(θ + Δθ/2)으로 이동했다고 보고 누적
    odom_x += ds * cosf(odom_theta + 0.5f * dtheta);
    odom_y += ds * sinf(odom_theta + 0.5f * dtheta);
    odom_theta += dtheta;
    if (odom_theta > PI_F) {
        odom_theta -= 2.0f * PI_F;
    }
    else if (odom_theta < -PI_F) {
        odom_theta += 2.0f * PI_F;
    }

    fill_stamp(odom_msg.header.stamp);

    odom_msg.pose.pose.position.x = odom_x;
    odom_msg.pose.pose.position.y = odom_y;
    odom_msg.pose.pose.position.z = 0.0;

    // 평면 회전(yaw)만 있으므로 quaternion = (0, 0, sin(θ/2), cos(θ/2))
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = sinf(0.5f * odom_theta);
    odom_msg.pose.pose.orientation.w = cosf(0.5f * odom_theta);

    odom_msg.twist.twist.linear.x = ds / dt;
    odom_msg.twist.twist.angular.z = dtheta / dt;

    RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, nullptr));
}


// =====================================================================
// micro-ROS: node, publisher, subscriber, timer, executor
// =====================================================================

void micro_ros_task(void *argument) {
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();

    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
    // USB 시리얼: Agent가 응답할 때까지 기다린다 (로그는 시리얼을 쓰므로 꺼져 있음)
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif defined(RMW_UXRCE_TRANSPORT_UDP)
    // menuconfig에 입력한 PC(Agent)의 IP와 포트로 접속
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(
        rmw_uros_options_set_udp_address(
            CONFIG_MICRO_ROS_AGENT_IP,
            CONFIG_MICRO_ROS_AGENT_PORT,
            rmw_options));

    // Agent가 응답할 때까지 기다린 뒤 node, publisher를 만든다.
    // ESP32를 Agent보다 먼저 켜도, Agent를 켜는 순간 이어서 연결된다.
    while (rmw_uros_ping_agent_options(1000, 1, rmw_options) != RMW_RET_OK) {
        ESP_LOGW(TAG, "Agent ping failed, retry in 1 s");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "Agent reachable");
#endif

    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    // PC(Agent) 시간과 맞춘다. /scan, /odom의 stamp가 PC 시간과 같아야 TF와 Nav2가 쓸 수 있다
    rmw_uros_sync_session(1000);
    int64_t last_sync_us = esp_timer_get_time();

    rcl_node_t node;
    RCRETRY(rclc_node_init_default(&node, "pcb_robot_mcu", "", &support));

    // /scan, /odom 발행 (reliable: 메시지가 커서 여러 조각으로 나눠 보내야 함)
    scan_msg_init();
    RCRETRY(
        rclc_publisher_init_default(
            &scan_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
            "scan"));

    odom_msg_init();
    RCRETRY(
        rclc_publisher_init_default(
            &odom_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
            "odom"));

    // /cmd_vel 구독 (Twist). teleop이 Twist로 보내는 것은 12/13 ros2 topic info /cmd_vel로 확인함
    // Nav2가 보내는 타입은 아직 확인하지 못함 (README 10장)
    RCRETRY(
        rclc_subscription_init_default(
            &cmd_vel_subscriber, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel"));

    // 20 Hz odom timer
    rcl_timer_t odom_timer;
    RCCHECK(
        rclc_timer_init_default(
            &odom_timer, &support,
            RCL_MS_TO_NS(ODOM_PERIOD_MS),
            odom_timer_callback));

    // executor가 관리할 handle: subscriber 1개 + timer 1개
    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    RCCHECK(
        rclc_executor_add_subscription(
            &executor, &cmd_vel_subscriber, &cmd_vel_message,
            cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));

    stop_motors();
    ESP_LOGI(TAG, "PCB robot MCU initialized (domain %d): /scan /odom pub, /cmd_vel sub",
             static_cast<int>(ROS_DOMAIN_ID));

    while (true) {
        // 들어온 /cmd_vel, 시간이 된 odom timer 처리 (최대 10ms 대기)
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

        // lidar_task가 한 바퀴를 모았으면 발행
        publish_scan_if_ready();

        // 명령이 끊기면 정지
        if (command_active && esp_timer_get_time() - last_cmd_time_us > CMD_TIMEOUT_US) {
            stop_motors();
            command_active = false;
            ESP_LOGW(TAG, "cmd_vel timeout -> STOP");
        }

        // 10초마다 시간 다시 맞추기 (처음 동기화에 실패했어도 여기서 다시 시도)
        if (esp_timer_get_time() - last_sync_us > 10000000LL) {
            rmw_uros_sync_session(100);
            last_sync_us = esp_timer_get_time();
        }

        vTaskDelay(1);   // 1 tick(10ms) 쉬어 lidar_task 등 다른 Task에 CPU를 넘긴다
    }
}

} // namespace


extern "C" void app_main(void)
{
    // 전원이 켜지자마자 모터를 멈춘 상태로 둔다
    motor_init();
    stop_motors();

    // 엔코더 interrupt는 WiFi 연결 전부터 바퀴 회전을 센다
    encoder_init();

#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
    // USB 시리얼(UART0)로 Agent와 통신한다.
    // UART0는 로그 출력에도 쓰이므로, 로그가 micro-ROS 데이터에 섞이지 않게 모두 끈다
    esp_log_level_set("*", ESP_LOG_NONE);
    static size_t uart_port = UART_NUM_0;
    rmw_uros_set_custom_transport(
        true,
        static_cast<void *>(&uart_port),
        esp32_serial_open,
        esp32_serial_close,
        esp32_serial_write,
        esp32_serial_read);
#else
    // WiFi 연결
    ESP_ERROR_CHECK(uros_network_interface_initialize());

    // WiFi 절전 끄기: 절전 중에는 응답이 수백 ms 늦어져 publisher 생성이 시간 초과로 실패할 수 있다
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif

    // LiDAR 읽기는 통신보다 낮은 우선순위로: 통신과 모터 명령 처리가 밀리지 않게
    xTaskCreate(lidar_task, "lidar_task", 4096, nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO - 1, nullptr);

    xTaskCreate(
        micro_ros_task,
        "micro_ros_task",
        CONFIG_MICRO_ROS_APP_STACK,
        nullptr,
        CONFIG_MICRO_ROS_APP_TASK_PRIO,
        nullptr);
}
