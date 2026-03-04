#include <Arduino.h>
#include <ESP32Encoder.h>

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <AS5600.h>

#include <micro_ros_platformio.h>
#include <stdio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h> 
#include <rclc/executor.h>

#include <std_msgs/msg/string.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int8.h>
#include <std_msgs/msg/int16_multi_array.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>

#include "config.h"

///////////////////////////////////////////////////////////////////////////////
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){rclErrorLoop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}
#define EXECUTE_EVERY_N_MS(MS, X) do { static volatile int64_t init = -1; if (init == -1) { init = uxr_millis(); } if (uxr_millis() - init > MS) { X; init = uxr_millis(); } } while (0)
///////////////////////////////////////////////////////////////////////////////
rcl_subscription_t pwm_subscriber;
geometry_msgs__msg__Twist pwm_command;

rcl_subscription_t angle_subscriber;
geometry_msgs__msg__Twist angle_command;

rcl_publisher_t debug_motor_publisher;
rcl_publisher_t debug_encoder_publisher;

geometry_msgs__msg__Twist debug_motor_msg;
geometry_msgs__msg__Twist debug_encoder_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t control_timer;
rcl_init_options_t init_options;

enum states {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} state;

enum ArmZeroState {
    IDLE,
    MOVE_TO_LIMIT,
    SET_ZERO,
    COMPLETE
};

ArmZeroState arm_zero_state[2] = {IDLE, IDLE}; // สถานะแยกสำหรับแต่ละแกน (0 และ 1)

void rclErrorLoop();
void syncTime();
bool createEntities();
bool destroyEntities();
void publishData();
struct timespec getTime();
void wheel_control();
void arm_control();

unsigned long long time_offset = 0;
unsigned long prev_cmd_time = 0;
///////////////////////////////////////////////////////////////////////////////
#define limit_z_axis 13
#define limit_x_axis 5
int limit_axis[2] = {limit_z_axis, limit_x_axis};
int state_axis[2] = {0, 0};
int servoMin = 125;  // 0-degree position
int servoMax = 600;  // 180-degree position

#define I2C_SDA 21  // ESP32 SDA Pin
#define I2C_SCL 22  // ESP32 SCL Pin

#define TCA_ADDR 0x70  // TCA9548A I2C Address
#define PCA_ADDR 0x40  // PCA9685 I2C Address
#define AS_ADDR 0x36   // AS5600 I2C Address

Adafruit_PWMServoDriver pca9685 = Adafruit_PWMServoDriver(PCA_ADDR);
AMS_5600 as5600;

bool isArmInitialized = false;
int prev_angle[2];
int raw_angle[2];
int angle[2];
int rev[2] = {0, 0};
int set_angle[2];
double angular_position[4] = {0, 0, 90, 0};
double arm_threshold = 10.0;
int error[2];

#define PWM1 25                                                               
#define INA1 33
#define INB1 18
#define PWM2 12
#define INA2 14
#define INB2 27
#define PWM3 15
#define INA3 2
#define INB3 4

#define ENA1 16  // Encoder 1 Channel A
#define ENB1 17  // Encoder 1 Channel B
#define ENA2 34  // Encoder 2 Channel A
#define ENB2 39  // Encoder 2 Channel B
#define ENA3 32  // Encoder 3 Channel A
#define ENB3 35  // Encoder 3 Channel B

#define PWM_CHANNEL_1  0
#define PWM_CHANNEL_2  1
#define PWM_CHANNEL_3  2

#define PWM_FREQ  1000  // 1 kHz PWM
#define PWM_RESOLUTION  8 // 8-bit (0-255)

const float CPR = 1.3; // คงไว้เผื่อใช้ในอนาคต แต่ไม่ใช้ใน micro-ROS

ESP32Encoder encoder1, encoder2, encoder3;

double pwm1 = 0.0, input1; // PWM และ input (raw count) สำหรับล้อ 1
double pwm2 = 0.0, input2; // PWM และ input (raw count) สำหรับล้อ 2
double pwm3 = 0.0, input3; // PWM และ input (raw count) สำหรับล้อ 3

typedef struct {
    ESP32Encoder* encoder;
    double* pwm;
    double* input;
    int pwmChannel;
    int dir1;
    int dir2;
} Wheel;

Wheel wheels[3] = {
    {&encoder1, &pwm1, &input1, PWM_CHANNEL_1, INA1, INB1},
    {&encoder2, &pwm2, &input2, PWM_CHANNEL_2, INA2, INB2},
    {&encoder3, &pwm3, &input3, PWM_CHANNEL_3, INA3, INB3}
};
///////////////////////////////////////////////////////////////////////////////

void tca_select(uint8_t channel) {
    Wire.beginTransmission(TCA_ADDR);
    Wire.write(1 << channel);
    Wire.endTransmission();
}

void Angle(int i, int j) {
    // i is 0 or 1 only
    for (i; i <= j; i++) {
        tca_select(i + 2); // Select the I2C channel for AS5600

        prev_angle[i] = raw_angle[i];
        raw_angle[i] = map(as5600.getRawAngle(), 0, 4095, abs(360 - (i * 360)), (360 * i)); // Convert raw value to degrees
    
        if ((prev_angle[i] > 300) && (raw_angle[i] < 60)) { 
            rev[i] += 1; // Forward rotation past 360 degrees
        } 
        else if ((prev_angle[i] < 60) && (raw_angle[i] > 300)) {
            rev[i] -= 1; // Reverse rotation past 0 degrees
        }
    
        angle[i] = (rev[i] * 360) + raw_angle[i] - set_angle[i];
    }
}

void setZeroArm(int i, int j) {
    if ((state_axis[0] == 0) && (state_axis[1] == 0)) {
        tca_select(1);
        pca9685.setPWM(2, 0, (servoMin + ((servoMax - servoMin) / 2))); // ตั้งค่าเริ่มต้น
        pca9685.setPWM(3, 0, servoMin);
    }

    for (int axis = i; axis >= j; axis--) {
        if (state_axis[axis] == 0) {
            switch (arm_zero_state[axis]) {
                case IDLE:
                    // เริ่มกระบวนการเคลื่อนไปหา limit switch
                    tca_select(1);
                    pca9685.setPWM(axis, 0, (475 - (axis * 250))); // เริ่มเคลื่อนที่
                    arm_zero_state[axis] = MOVE_TO_LIMIT;
                    break;

                case MOVE_TO_LIMIT:
                    // ตรวจสอบ limit switch
                    if (digitalRead(limit_axis[axis]) == HIGH) {
                        tca_select(1);
                        pca9685.setPWM(axis, 0, (servoMax + servoMin) / 2); // หยุด
                        arm_zero_state[axis] = SET_ZERO;
                    }
                    break;

                case SET_ZERO:
                    // ตั้งค่า zero position
                    tca_select(axis + 2);
                    set_angle[axis] = map(as5600.getRawAngle(), 0, 4095, abs(360 - (axis * 360)), (360 * axis));
                    rev[axis] = 0;
                    state_axis[axis] = 1; // แกนนี้เสร็จสิ้น
                    arm_zero_state[axis] = COMPLETE;
                    break;

                case COMPLETE:
                    // ไม่ต้องทำอะไร แกนนี้เสร็จแล้ว
                    break;
            }
        }
    }
}

void armControl() {
    // เรียก tca_select(1) เพียงครั้งเดียวก่อนใช้งาน PCA9685
    tca_select(1);
    
    // ตั้งค่าเซอร์โว 2 และ 3 (ไม่มีการควบคุมแบบปิด loop)
    pca9685.setPWM(2, 0, map(angular_position[2], 0, 180, servoMin, servoMax));
    pca9685.setPWM(3, 0, map(angular_position[3], 0, 180, servoMin, servoMax));

    // ควบคุมเซอร์โว 0 และ 1 (มีการควบคุมแบบปิด loop)
    if ((state_axis[0] == 1) && (state_axis[1] == 1)) {
        Angle(0, 1); // คำนวณมุม (เรียก tca_select ภายใน Angle แล้ว)
        
        for (int i = 0; i <= 1; i++) {
            error[i] = angular_position[i] - angle[i];
            tca_select(1);
            // ใช้ tca_select(1) ที่เรียกไว้ก่อนหน้านี้ ไม่ต้องเรียกซ้ำ
            if (abs(error[i]) <= arm_threshold) {  
                pca9685.setPWM(i, 0, (servoMax + servoMin) / 2);  // หยุดเซอร์โว
            } else {
                int pwm_value;
                if (error[i] > 0) {  
                    pwm_value = constrain(300 + (i * 80), servoMin, servoMax);  // จำกัดค่า PWM
                } else {  
                    pwm_value = constrain(375 - (i * 80), servoMin, servoMax);  // จำกัดค่า PWM
                }
                pca9685.setPWM(i, 0, pwm_value);
            }
        }
    }
}

void driveMotor(int pwmChannel, int dir1, int dir2, double pwm) {
    int absSpeed = abs((int)pwm); // แปลงเป็น int และใช้ค่า absolute
    absSpeed = constrain(absSpeed, 0, 255); // จำกัดค่า 0-255
    if (pwm < 0) {
        digitalWrite(dir1, HIGH);
        digitalWrite(dir2, LOW);
    } else if (pwm > 0) {
        digitalWrite(dir1, LOW);
        digitalWrite(dir2, HIGH);
    } else {
        digitalWrite(dir1, HIGH); 
        digitalWrite(dir2, HIGH);
    }
    ledcWrite(pwmChannel, absSpeed);
}

void controlWheel(int64_t last_call_time) {
    static int64_t prev_time = 0;
    if (prev_time == 0) prev_time = last_call_time;

    for (int i = 0; i < 3; i++) {
        int32_t count = wheels[i].encoder->getCount();
        wheels[i].encoder->clearCount();

        *wheels[i].input = (double)count; // ส่ง raw count โดยตรง ไม่คำนวณ RPM

        if (abs(count) > 1000) { // ปรับ threshold ให้เหมาะสม
            // Serial.printf("Wheel %d Encoder Error: %ld\n", i, count);
            *wheels[i].input = 0;
        }

        driveMotor(wheels[i].pwmChannel, wheels[i].dir1, wheels[i].dir2, *wheels[i].pwm);

        switch (i) {
            case 0: debug_encoder_msg.linear.x = *wheels[i].input; break;
            case 1: debug_encoder_msg.linear.y = *wheels[i].input; break;
            case 2: debug_encoder_msg.linear.z = *wheels[i].input; break;
        }
    }

    prev_time = last_call_time;
    rcl_publish(&debug_encoder_publisher, &debug_encoder_msg, NULL);
}

void setup() {
    Serial.begin(115200);
    set_microros_serial_transports(Serial);

    pinMode(INA1, OUTPUT); pinMode(INB1, OUTPUT);
    pinMode(INA2, OUTPUT); pinMode(INB2, OUTPUT);
    pinMode(INA3, OUTPUT); pinMode(INB3, OUTPUT);

    ledcSetup(PWM_CHANNEL_1, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(PWM1, PWM_CHANNEL_1);
    ledcSetup(PWM_CHANNEL_2, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(PWM2, PWM_CHANNEL_2);
    ledcSetup(PWM_CHANNEL_3, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(PWM3, PWM_CHANNEL_3);

    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    encoder1.attachHalfQuad(ENA1, ENB1); encoder1.clearCount();
    encoder2.attachHalfQuad(ENA2, ENB2); encoder2.clearCount();
    encoder3.attachHalfQuad(ENA3, ENB3); encoder3.clearCount();

    pinMode(limit_z_axis, INPUT);
    pinMode(limit_x_axis, INPUT);

    Wire.begin(I2C_SDA, I2C_SCL);
    tca_select(1);
    pca9685.begin();
    pca9685.setPWMFreq(60);
}

void loop() {
    switch (state) {
    case WAITING_AGENT:
        EXECUTE_EVERY_N_MS(500, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
        break;
    case AGENT_AVAILABLE:
        state = (true == createEntities()) ? AGENT_CONNECTED : WAITING_AGENT;
        if (state == WAITING_AGENT) destroyEntities();
        break;
    case AGENT_CONNECTED:
        if (!isArmInitialized) {
            setZeroArm(1, 0); // เรียกฟังก์ชัน non-blocking
            if (state_axis[0] == 1 && state_axis[1] == 1) {
                isArmInitialized = true; // เมื่อทั้งสองแกนเสร็จสิ้น
            }
        }
        EXECUTE_EVERY_N_MS(200, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_CONNECTED : AGENT_DISCONNECTED;);
        if (state == AGENT_CONNECTED) {
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)); // ใช้ 10 ms
        }
        break;
    case AGENT_DISCONNECTED:
        pwm1 = 0.0; pwm2 = 0.0; pwm3 = 0.0;
        isArmInitialized = false;
        state_axis[0] = 0;
        state_axis[1] = 0;
        arm_zero_state[0] = IDLE; // รีเซ็ตสถานะ state machine
        arm_zero_state[1] = IDLE;
        pca9685.setPWM(0, 0, (servoMax + servoMin) / 2);
        pca9685.setPWM(1, 0, (servoMax + servoMin) / 2);  
        destroyEntities();
        state = WAITING_AGENT;
        break;
    default:
        break;
    }
}

void controlCallback(rcl_timer_t *timer, int64_t last_call_time) {
    if (timer != NULL) {
        publishData();
        wheel_control();
        controlWheel(last_call_time);
        arm_control();
        armControl();
        
    }
}

void pwm_callback(const void *msgin) {
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    pwm1 = msg->linear.x;
    pwm2 = msg->linear.y;
    pwm3 = msg->linear.z;
    prev_cmd_time = millis();
}

void angle_callback(const void *msgin) {
    const geometry_msgs__msg__Twist *arm = (const geometry_msgs__msg__Twist *)msgin;
    angular_position[0] = arm->linear.x;
    angular_position[1] = arm->linear.y;
    angular_position[2] = arm->linear.z;
    angular_position[3] = arm->angular.z;
    prev_cmd_time = millis();
}

bool createEntities() {
    allocator = rcl_get_default_allocator();
    init_options = rcl_get_zero_initialized_init_options();
    rcl_init_options_init(&init_options, allocator);
    rcl_init_options_set_domain_id(&init_options, 22);

    rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
    RCCHECK(rclc_node_init_default(&node, "micro_ros_subscriber_rclc", "", &support));

    RCCHECK(rclc_publisher_init_best_effort(
        &debug_motor_publisher, 
        &node, 
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/debug/motor/move"));
    RCCHECK(rclc_publisher_init_best_effort(
        &debug_encoder_publisher, 
        &node, 
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/debug/encoder"));

    RCCHECK(rclc_subscription_init_default(
        &pwm_subscriber, 
        &node, 
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/wheel_pwm"));

    RCCHECK(rclc_subscription_init_default(
        &angle_subscriber, 
        &node, 
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/arm_position"));

    const unsigned int control_timeout = 20; // 20 ms = 50 Hz
    RCCHECK(rclc_timer_init_default(
        &control_timer, 
        &support, 
        RCL_MS_TO_NS(control_timeout), controlCallback));
    executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor, 
        &pwm_subscriber, 
        &pwm_command, 
        &pwm_callback, 
        ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &control_timer));
    RCCHECK(rclc_executor_add_subscription(
        &executor, 
        &angle_subscriber, 
        &angle_command, 
        &angle_callback, 
        ON_NEW_DATA));
    // RCCHECK(rclc_executor_add_timer(&executor, &control_timer));

    syncTime();
    return true;
}

bool destroyEntities() {
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    rcl_publisher_fini(&debug_motor_publisher, &node);
    rcl_publisher_fini(&debug_encoder_publisher, &node);
    rcl_subscription_fini(&pwm_subscriber, &node);
    rcl_subscription_fini(&angle_subscriber, &node);
    rcl_node_fini(&node);
    rcl_timer_fini(&control_timer);
    rclc_executor_fini(&executor);
    rclc_support_fini(&support);
    return true;
}

void wheel_control() {
    pwm1 = (double)pwm_command.linear.x;
    pwm2 = (double)pwm_command.linear.y;
    pwm3 = (double)pwm_command.linear.z;
}

void arm_control() {
    angular_position[0] = (double)angle_command.linear.x;
    angular_position[1] = (double)angle_command.linear.y;
    angular_position[2] = (double)angle_command.linear.z;
    angular_position[3] = (double)angle_command.angular.z;
}

void publishData() {
    debug_motor_msg.linear.x = pwm_command.linear.x;
    debug_motor_msg.linear.y = pwm_command.linear.y;
    debug_motor_msg.linear.z = pwm_command.linear.z;
    struct timespec time_stamp = getTime();
    rcl_publish(&debug_motor_publisher, &debug_motor_msg, NULL);
}

void syncTime() {
    unsigned long now = millis();
    RCCHECK(rmw_uros_sync_session(10));
    unsigned long long ros_time_ms = rmw_uros_epoch_millis();
    time_offset = ros_time_ms - now;
}

struct timespec getTime() {
    struct timespec tp = {0};
    unsigned long long now = millis() + time_offset;
    tp.tv_sec = now / 1000;
    tp.tv_nsec = (now % 1000) * 1000000;
    return tp;
}

void rclErrorLoop() {
    while (true) {}
}