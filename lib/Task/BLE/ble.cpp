// OTG口既可以烧录又可以查看串口,对应Serial.begin(115200)和Serial.println("xxxxx");
// TTL口功能相同，对应Serial1.begin(115200, SERIAL_8N1, 44(rx), 43(tx))和Serial1.println("xxxxx");
// BluetoothSerial是经典蓝牙，ESP32S3只有低功耗蓝牙不能用这个库
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "ble.h"
// BLE相关定义
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// 数据帧结构（固定长度6字节）
#define FRAME_HEADER 0xA5
#define FRAME_TAIL   0x5A
#define FRAME_LENGTH 6
#define RECEIVE_BUFFER_SIZE (FRAME_LENGTH * 2)  // 接收缓冲区大小为数据帧的两倍（12字节）
#define X_SPEED_MAX 100.0    // X速度最大值（mm/s）
#define Z_SPEED_MAX 3.0      // Z速度最大值（rad/s）

void processDataFrame(uint8_t *frameData);

ros_robot ESP32_CAR;  // Ble发布
 
typedef struct {
    uint8_t header;      // 帧头 (0xA5)
    bool enable;         // 使能标志
    int8_t x_speed;      // X轴速度 (-128~127)
    int8_t z_speed;      // Z轴速度 (-128~127)
    uint8_t checksum;    // 校验和
    uint8_t tail;        // 帧尾 (0x5A)
} __attribute__((packed)) BleDataFrame;

// BLE相关定义
static BLECharacteristic *pTxCharacteristic = NULL;
static BLECharacteristic *pRxCharacteristic = NULL;
static bool deviceConnected = false;

// 数据接收相关
volatile bool newDataAvailable = false;
uint8_t receivedFrame[RECEIVE_BUFFER_SIZE] = {0};  // 修改为更大的接收缓冲区

// BLE服务器回调
class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *pServer) {
        deviceConnected = true;
        Serial.println("设备已连接");
    };
    
    void onDisconnect(BLEServer *pServer) {
        deviceConnected = false;
        Serial.println("设备已断开");
        pServer->startAdvertising();
        ESP32_CAR.Enable = false; // 若蓝牙断开则失能
    }
};

// BLE特性回调
class MyCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pChar) {
        std::string rxData = pChar->getValue();
        if (rxData.length() == FRAME_LENGTH) {
            // 复制数据到接收缓冲区（确保不会溢出）
            size_t copyLength = (rxData.length() > RECEIVE_BUFFER_SIZE) ? RECEIVE_BUFFER_SIZE : rxData.length();
            memcpy(receivedFrame, rxData.data(), copyLength);
            newDataAvailable = true; // 设置新数据标志
        } else {
            Serial.println("[ERROR] 数据帧长度错误");
        }
    }
};

// BLE初始化函数
void setupBLE() {
    BLEDevice::init("ESP32 Car");

    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService *pService = pServer->createService(SERVICE_UUID);

    pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
    pTxCharacteristic->addDescriptor(new BLE2902());

    pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
    pRxCharacteristic->setCallbacks(new MyCallbacks());

    pService->start();
    pServer->getAdvertising()->start();
    Serial.println("等待BLE客户端连接...");
}

// 校验和计算（简单累加和）
uint8_t calculateChecksum(const uint8_t *data, size_t length) {
    uint8_t sum = 0;
    for (size_t i = 0; i < length; i++) {
        sum += data[i];
    }
    return sum;
}
 
// 数据帧处理
void processDataFrame(uint8_t *frameData) {
    // 只处理前FRAME_LENGTH字节的有效数据
    BleDataFrame *frame = (BleDataFrame*)frameData;
    
    // 帧完整性验证
    if (frame->header != FRAME_HEADER || frame->tail != FRAME_TAIL) {
        Serial.println("[ERROR] 帧头/帧尾错误");
        return;
    }
    
    // 校验和验证（跳过header/tail）
    uint8_t computedChecksum = calculateChecksum((uint8_t*)frame + 1, FRAME_LENGTH - 3);
    if (frame->checksum != computedChecksum) {
        Serial.println("[ERROR] 校验和错误");
        return;
    }
    
    // 更新小车状态
    ESP32_CAR.Enable = frame->enable;
    ESP32_CAR.X_speed = (frame->x_speed / 128.0) * X_SPEED_MAX;
    ESP32_CAR.Z_speed = (frame->z_speed / 128.0) * Z_SPEED_MAX;
    // 打印有效数据
    Serial.print("  使能: ");
    Serial.println(ESP32_CAR.Enable ? "启用" : "禁用");
    
    Serial.print("  X速度: ");
    Serial.println(ESP32_CAR.X_speed);
    
    Serial.print("  Z速度: ");
    Serial.println(ESP32_CAR.Z_speed);
}
 
// BLE控制任务
void Ble_Task_Control(void *pvParameters) {
    for (;;) {
        // 检查是否有新数据需要处理
        if (newDataAvailable) {
            // 处理接收到的数据帧（只处理前FRAME_LENGTH字节）
            processDataFrame(receivedFrame);
            newDataAvailable = false; // 清除标志位
        }
        
        // 这里可以添加其他BLE相关的处理逻辑
        // 例如定期发送状态更新等
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Ble_Task_Init() {
    printf("********************BLE初始化开始********************\n");
    setupBLE();
    xTaskCreate(Ble_Task_Control, "BLE Control Task", 4096, NULL, 1, NULL);
    printf("********************BLE初始化完成********************\n\n");
}
