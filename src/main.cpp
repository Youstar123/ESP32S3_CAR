//OTG口既可以烧录又可以查看串口,对应Serial.begin(115200)和Serial.println("xxxxx");
//TTL口功能相同，对应Serial1.begin(115200, SERIAL_8N1, 44, 43)和Serial1.println("xxxxx");
#include <Arduino.h>
#include "ble.h"
#include "ins.h"
#include "motor.h"

void setup() {
    // 初始化串口通信（用于调试）
    Serial.begin(115200);
    Serial.println("ESP32三轮小车BLE控制程序已启动！");

    //Led_Task_Init();
    Ins_Task_Init();
    Ble_Task_Init();
    Motor_Task_Init();
    
	//printf("剩余空闲堆栈: %d 字节\n", xPortGetFreeHeapSize());	//打印剩余堆栈大小
}
void loop() {
    // 主循环中可以处理其他非实时任务
    //vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1秒
}