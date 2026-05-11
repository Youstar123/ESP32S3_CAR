#include <Arduino.h>
#include <MPU6050_tockn.h>
#include <Wire.h>
#include "ins.h"

// MPU6050对象
MPU6050 mpu6050(Wire);
float yaw = 0.0f;   // Yaw角

// MPU6050 数据更新任务
void Ins_Task_Control(void *pvParameters) {
    for (;;) {
        mpu6050.update();
        yaw = mpu6050.getAngleZ();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
void Ins_Task_Init(){ //mpu6050器件初始化
	printf("********************INS初始化开始********************\n");
        // 初始化I2C
    Wire.begin(41, 42); // SDA = 41, SCL = 42

    // 测试MPU6050连接
    Wire.beginTransmission(0x68); // MPU6050的I2C地址通常是0x68
    byte error = Wire.endTransmission();
    if (error == 0) {
        Serial.println("MPU6050 连接成功！");
    // 初始化MPU6050
    mpu6050.begin();
    //mpu6050.calcGyroOffsets(true); // 计算陀螺仪偏移量（可选）
    mpu6050.setGyroOffsets(8.24, 1.43, 0.295);

    xTaskCreate(Ins_Task_Control, "MPU6050 Task", 10000, NULL, 1, NULL);//创建MPU6050数据读取任务

    printf("********************INS初始化完成********************\n\n");
    } else {
        Serial.println("MPU6050 连接失败！请检查硬件连接。");
        while (1); // 卡住程序
    }
}