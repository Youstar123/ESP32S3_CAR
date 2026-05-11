#ifndef BLE_H
#define BLE_H
#include <Arduino.h>
// 小车状态结构体
struct ros_robot {
    bool Enable;
    float X_speed;  // mm/s（实际使用时再转换）
    float Z_speed;  // rad/s（实际使用时再转换）
};
void Ble_Task_Init();
#endif
