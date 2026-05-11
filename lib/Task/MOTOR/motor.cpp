#include <Arduino.h>
#include "motor.h"

// 小车整体速度结构体
struct ros_robot {
    bool Enable;
    float X_speed; // mm/s
    float Z_speed; // rad/s (轮距L=71mm)
};

extern ros_robot ESP32_CAR;  // Ble发布
extern float yaw;            // Ins发布
// 参数定义
const int ENCODER_PULSES_PER_REVOLUTION = 7;  // 编码器每转脉冲数
const float REDUCTION_RATIO = 50.0;           // 电机减速比
const float WHEEL_DIAMETER = 44.0;            // 轮子直径，单位mm
const float WHEEL_CIRCUMFERENCE = 3.14 * WHEEL_DIAMETER;  // 轮子周长，单位mm
const float WHEEL_SPACING = 71;               // 轮距，单位mm

// 采样频率
const int freq = 100;       // 100Hz采样频率
const float dt = 1.0f / freq; // 采样时间间隔(秒)
float max_turn_speed = 100; // 最大转向PWM值

class PIDController {
public:
    PIDController(float kp, float ki, float kd) : kp(kp), ki(ki), kd(kd), previousError(0), integral(0) {}

    float compute(float setpoint, float measurement, float dt) {
        float error = setpoint - measurement;
        integral += error * dt;
        float derivative = (error - previousError) / dt;
        previousError = error;
        return kp * error + ki * integral + kd * derivative;
    }

    void reset() {
        integral = 0;
        previousError = 0;
    }

private:
    float kp, ki, kd;
    float previousError;
    float integral;
};

// PID控制器 - 左轮速度
PIDController leftSpeedPID(0.1, 0.01, 0.05);
// PID控制器 - 右轮速度
PIDController rightSpeedPID(0.1, 0.01, 0.05);
// PID控制器 - 转向
PIDController yawPID(0.5, 0, 0);

// 电机引脚定义
#define AIN1 4   // 左电机的输入端口1
#define AIN2 5   // 左电机的输入端口2
#define BIN1 6   // 右电机的输入端口1
#define BIN2 7   // 右电机的输入端口2
#define PWMA 1   // 左电机的PWM控制引脚
#define PWMB 2   // 右电机的PWM控制引脚

// 电机使能引脚定义
#define ENABLE_PIN 36
#define startPWM 40

// 编码器方向常量
#define CW 1    // 顺时针
#define CCW -1  // 逆时针
#define STOP 0

// 方向检测表（查表法）
static const int8_t dirTable[4][4] = {
    {STOP, CW,  CCW, STOP},  // 00 -> 00,01,10,11
    {CCW, STOP, STOP, CW},   // 01 -> ...
    {CW,  STOP, STOP, CCW},  // 10 -> ...
    {STOP, CCW, CW,  STOP}   // 11 -> ...
};

// 编码器引脚定义
#define LEFT_ENCODER_A 39   // 左侧电机编码器 A 相引脚
#define LEFT_ENCODER_B 40   // 左侧电机编码器 B 相引脚
#define RIGHT_ENCODER_A 37  // 右侧电机编码器 A 相引脚
#define RIGHT_ENCODER_B 38  // 右侧电机编码器 B 相引脚

// 编码器状态结构体
struct EncoderState {
    bool lastA : 1;  // 上一次A通道状态
    bool lastB : 1;  // 上一次B通道状态
    bool flagA : 1;  // A通道边沿标志
    bool flagB : 1;  // B通道边沿标志
    int8_t dir;      // 旋转方向
    int32_t val;     // 脉冲计数器（带方向）
    float distance = 0;
    float speed = 0;
};

// 刷新时间定义
struct TimeSample {
    float sampleTime = 100;
    unsigned long refreshTime = 0;
};

// 初始化编码器状态和时间采样
EncoderState leftEncoder;
EncoderState rightEncoder;
TimeSample encoderTime;

// 电机控制函数
void motor(int left_EN, int right_EN) {
    // 左电机控制
    if (left_EN == 0) {
        analogWrite(PWMA, 0);
        digitalWrite(AIN1, LOW);
        digitalWrite(AIN2, LOW);
    } else if (left_EN > 0) {
        analogWrite(PWMA, left_EN);
        digitalWrite(AIN1, HIGH);
        digitalWrite(AIN2, LOW);
    } else {
        analogWrite(PWMA, -left_EN);
        digitalWrite(AIN1, LOW);
        digitalWrite(AIN2, HIGH);
    }

    // 右电机控制
    if (right_EN == 0) {
        analogWrite(PWMB, 0);
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, LOW);
    } else if (right_EN > 0) {
        analogWrite(PWMB, right_EN);
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
    } else {
        analogWrite(PWMB, -right_EN);
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    }
}

// 更新单个编码器的状态和计数
void updateEncoder(uint8_t pinA, uint8_t pinB, EncoderState &encoder) {
    // 读取当前引脚状态
    bool currentA = digitalRead(pinA);
    bool currentB = digitalRead(pinB);

    // 方向检测（查表法）
    uint8_t lastState = (encoder.lastA << 1) | encoder.lastB;
    uint8_t currentState = (currentA << 1) | currentB;
    encoder.dir = dirTable[lastState][currentState];
    encoder.lastA = currentA;
    encoder.lastB = currentB;

    // 四倍频计数（带方向）
    if (currentA == HIGH && !encoder.flagA) {
        encoder.val += encoder.dir;
        encoder.flagA = true;
    }
    if (currentA == LOW && encoder.flagA) {
        encoder.val += encoder.dir;
        encoder.flagA = false;
    }
    if (currentB == HIGH && !encoder.flagB) {
        encoder.val += encoder.dir;
        encoder.flagB = true;
    }
    if (currentB == LOW && encoder.flagB) {
        encoder.val += encoder.dir;
        encoder.flagB = false;
    }
}

// 将全局速度转换为轮速并计算PWM
void computeWheelSpeedsAndPWM() {
    static float targetLeftSpeed = 0;
    static float targetRightSpeed = 0;
    static float leftPWM = 0;
    static float rightPWM = 0;
    static bool lastEnable = false;
    static float yaw_center = 0;

    if (ESP32_CAR.Enable) {
        if (!lastEnable) {
            // 使能后第一次循环，记录当前yaw为归中角度
            yaw_center = yaw;
        }
        lastEnable = true;
        digitalWrite(ENABLE_PIN, HIGH); //使能状态
        // 将全局速度转换为左右轮速度
        // X_speed 是全局X轴线速度，Z_speed 是全局Z轴角速度
        targetLeftSpeed = ESP32_CAR.X_speed - ESP32_CAR.Z_speed * WHEEL_SPACING / 2.0;
        targetRightSpeed = ESP32_CAR.X_speed + ESP32_CAR.Z_speed * WHEEL_SPACING / 2.0;
        
        // 计算当前轮速（从编码器读取）
        float revolutionsLeft = (float)leftEncoder.val / (ENCODER_PULSES_PER_REVOLUTION * REDUCTION_RATIO * 4);
        float currentLeftSpeed = revolutionsLeft * WHEEL_CIRCUMFERENCE / (encoderTime.sampleTime / 1000.0);
        
        float revolutionsRight = -((float)rightEncoder.val / (ENCODER_PULSES_PER_REVOLUTION * REDUCTION_RATIO * 4));
        float currentRightSpeed = revolutionsRight * WHEEL_CIRCUMFERENCE / (encoderTime.sampleTime / 1000.0);
        
        // 使用PID计算PWM
        leftPWM = leftSpeedPID.compute(targetLeftSpeed, currentLeftSpeed, dt);
        rightPWM = rightSpeedPID.compute(targetRightSpeed, currentRightSpeed, dt);
        
        // 限制PWM范围并确保不低于启动值
        leftPWM = constrain(leftPWM, -255, 255);
        rightPWM = constrain(rightPWM, -255, 255);
        
        if (fabs(leftPWM) < startPWM && leftPWM != 0) {
            leftPWM = (leftPWM > 0) ? startPWM : -startPWM;
        }
        if (fabs(rightPWM) < startPWM && rightPWM != 0) {
            rightPWM = (rightPWM > 0) ? startPWM : -startPWM;
        }
        
        // 输出到电机
        motor((int)leftPWM, (int)rightPWM);
    } else {
        lastEnable = false;
        // 停止电机
        digitalWrite(ENABLE_PIN, LOW); //失能状态
        motor(0, 0);
    }
    
    // 重置编码器计数器
    leftEncoder.val = 0;
    rightEncoder.val = 0;
}

// ENCODER控制任务 - 减小堆栈大小到1024
void Encoder_Task_Control(void *pvParameters) {
    while (1) {
        // 采样周期开始
        uint32_t startTime = millis();
        
        // 更新左右编码器状态
        while ((millis() - startTime) < encoderTime.sampleTime) {
            updateEncoder(LEFT_ENCODER_A, LEFT_ENCODER_B, leftEncoder);
            updateEncoder(RIGHT_ENCODER_A, RIGHT_ENCODER_B, rightEncoder);
        }
        
        // 计算速度（不计算里程计）
        float revolutionsLeft = (float)leftEncoder.val / (ENCODER_PULSES_PER_REVOLUTION * REDUCTION_RATIO * 4);
        leftEncoder.speed = revolutionsLeft * WHEEL_CIRCUMFERENCE / (encoderTime.sampleTime / 1000.0);
        
        float revolutionsRight = -((float)rightEncoder.val / (ENCODER_PULSES_PER_REVOLUTION * REDUCTION_RATIO * 4));
        rightEncoder.speed = revolutionsRight * WHEEL_CIRCUMFERENCE / (encoderTime.sampleTime / 1000.0);
        
        // 调试输出
        Serial.print("Left Speed: ");
        Serial.print(leftEncoder.speed);
        Serial.print(" mm/s, Right Speed: ");
        Serial.print(rightEncoder.speed);
        Serial.println(" mm/s");
        
        // 重置计数器
        leftEncoder.val = 0;
        rightEncoder.val = 0;
    }
}

// MOTOR控制任务 - 减小堆栈大小到1024
void Motor_Task_Control(void *pvParameters) {
    while (1) {
        computeWheelSpeedsAndPWM();
        vTaskDelay(pdMS_TO_TICKS(encoderTime.sampleTime));
    }
}

void Motor_Task_Init() {
    printf("********************MOTOR初始化开始********************\n");

    // 初始化电机
    pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, LOW); // 初始化为失能状态
    
    // 初始化电机引脚
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(PWMB, OUTPUT);
    
    // 初始化电机为停止状态
    motor(0, 0);

    // 初始化编码器
    pinMode(LEFT_ENCODER_A, INPUT);
    pinMode(LEFT_ENCODER_B, INPUT);
    pinMode(RIGHT_ENCODER_A, INPUT);
    pinMode(RIGHT_ENCODER_B, INPUT);
    
    encoderTime.sampleTime = 10; // 10ms采样时间

    // 创建任务 - 使用更小的堆栈大小
    //xTaskCreate(Encoder_Task_Control, "ENCODER_TASK", 1024, NULL, 1, NULL);
    xTaskCreate(Motor_Task_Control, "MOTOR_TASK", 1024*4, NULL, 2, NULL);
    
    printf("********************MOTOR初始化完成********************\n\n");
}