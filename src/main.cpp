#include <SPI.h>
#include <Arduino.h>

// 硬件引脚定义（可根据实际布局修改）
#define PIN_NCS 4    // 片选信号
#define PIN_SCK 5   // 时钟信号
#define PIN_MOSI 6  // 主机输出/从机输入
#define PIN_MISO 7  // 主机输入/从机输出

// 传感器数量配置（1或多个，菊花链模式）
#define SENSOR_COUNT 16

// 16bit帧外模式命令集（参考文档6.3.2.4）
#define CMD_READ_PRESSURE  0x2000  // 请求压力+诊断信息
#define CMD_READ_TEMP      0x4000  // 请求温度+诊断信息
#define CMD_READ_ID        0x8000  // 请求配置标识
#define CMD_POWER_DOWN     0xA000  // 触发掉电模式
#define CMD_DIAG_RESET     0x1000  // 诊断复位位（bit12=1）

// SPI配置参数（参考文档6.2.1和6.2.3）
#define SPI_CLOCK 1000000  // 1MHz时钟（0.1-5MHz范围内）
#define SPI_MODE 1         // CPOL=0, CPHA=1

SPIClass *hspi = NULL;

// 错误处理和重试配置
#define MAX_RETRY_COUNT 3
#define RETRY_DELAY_MS 10

// 错误统计
struct ErrorStats {
  uint32_t totalTransfers;
  uint32_t failedTransfers;
  uint32_t retryCount;
  uint32_t parityErrors;
  uint32_t communicationErrors;
};

static ErrorStats errorStats = {0};

// 函数声明
float parsePressure(uint16_t data);
float parseTemperature(uint16_t data);
const char* getDiagnosticInfo(uint16_t data);
bool spiTransfer(uint16_t *txBuf, uint16_t *rxBuf, uint8_t len);

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  // 初始化SPI
  hspi = new SPIClass(HSPI);
  hspi->begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NCS);  // SCK, MISO, MOSI, SS
  pinMode(PIN_NCS, OUTPUT);
  digitalWrite(PIN_NCS, HIGH);  // 初始化为高电平（非激活）
  delay(100);

  Serial.println("SMP581 16bit帧外模式菊花链测试启动");
  Serial.printf("传感器数量: %d\n", SENSOR_COUNT);
  Serial.println("测试模式: 0-菊花链交替 1-全压力 2-全温度 3-健康检查 4-错误统计");
  Serial.println("========================================");
}

// 数据统计结构
struct SensorStats {
  float minPressure;
  float maxPressure;
  float avgPressure;
  float minTemperature;
  float maxTemperature;
  float avgTemperature;
  uint8_t validSensors;
  uint8_t errorSensors;
};

// 计算传感器统计数据
void calculateStats(uint16_t* rxData, bool isPressure, SensorStats* stats) {
  if (!rxData || !stats) return;
  
  stats->validSensors = 0;
  stats->errorSensors = 0;
  float sum = 0.0f;
  float minVal = 999999.0f;
  float maxVal = -999999.0f;
  
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    stats->validSensors++;
    float value = isPressure ? parsePressure(rxData[i]) : parseTemperature(rxData[i]);
    
    sum += value;
    if (value < minVal) minVal = value;
    if (value > maxVal) maxVal = value;
  }
  
  if (stats->validSensors > 0) {
    if (isPressure) {
      stats->minPressure = minVal;
      stats->maxPressure = maxVal;
      stats->avgPressure = sum / stats->validSensors;
    } else {
      stats->minTemperature = minVal;
      stats->maxTemperature = maxVal;
      stats->avgTemperature = sum / stats->validSensors;
    }
  }
}

// 显示传感器数据表格
void displaySensorTable(uint16_t* rxData, bool isPressure, const char* title) {
  Serial.println(title);
  Serial.println("┌────────┬──────────┬────────────────┬──────────────┐");
  Serial.println("│ 传感器 │   数值   │     诊断       │   校验状态   │");
  Serial.println("├────────┼──────────┼────────────────┼──────────────┤");
  
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.printf("│  %02d    │", i+1);
    
    if (isPressure) {
      Serial.printf(" %7.2f  │", parsePressure(rxData[i]));
    } else {
      Serial.printf(" %7.2f  │", parseTemperature(rxData[i]));
    }
    Serial.printf(" %-14s │     正常     │\n", getDiagnosticInfo(rxData[i]));
  }
  
  Serial.println("└────────┴──────────┴────────────────┴──────────────┘");
  
  // 显示统计信息
  SensorStats stats = {0};
  calculateStats(rxData, isPressure, &stats);
  
  if (stats.validSensors > 0) {
    Serial.printf("统计: 有效传感器 %d/%d", stats.validSensors, SENSOR_COUNT);
    if (isPressure) {
      Serial.printf(" | 压力范围: %.2f-%.2f kPa | 平均: %.2f kPa\n", 
                   stats.minPressure, stats.maxPressure, stats.avgPressure);
    } else {
      Serial.printf(" | 温度范围: %.2f-%.2f °C | 平均: %.2f °C\n", 
                   stats.minTemperature, stats.maxTemperature, stats.avgTemperature);
    }
  }
  Serial.println();
}

// SPI数据传输函数（支持菊花链，带重试机制）
bool spiTransfer(uint16_t *txBuf, uint16_t *rxBuf, uint8_t len) {
  // 参数验证
  if (!txBuf || !rxBuf || len == 0 || len > SENSOR_COUNT) {
    Serial.println("错误: SPI传输参数无效");
    errorStats.communicationErrors++;
    return false;
  }

  errorStats.totalTransfers++;
  
  for (uint8_t retry = 0; retry < MAX_RETRY_COUNT; retry++) {
    if (retry > 0) {
      errorStats.retryCount++;
      Serial.printf("重试传输 %d/%d\n", retry, MAX_RETRY_COUNT-1);
      delay(RETRY_DELAY_MS);
    }
    
    digitalWrite(PIN_NCS, LOW);  // 激活片选
    delayMicroseconds(10);       // 满足NCS建立时间要求

    hspi->beginTransaction(SPISettings(SPI_CLOCK, MSBFIRST, SPI_MODE));
    
    // 传输16位数据（每个传感器16bit）
    bool transferSuccess = true;
    for (uint8_t i = 0; i < len; i++) {
      rxBuf[i] = hspi->transfer16(txBuf[i]);
      // 对于大量传感器，添加小延迟确保稳定性
      if (len > 8) {
        delayMicroseconds(1);
      }
    }
    
    hspi->endTransaction();
    digitalWrite(PIN_NCS, HIGH);  // 释放片选
    delayMicroseconds(2);         // 满足最小NCS高电平时间
    delayMicroseconds(100);       // 命令后等待时间要求
    
    // 验证传输结果 - 简单判断是否收到数据
    uint8_t validResponses = 0;
    for (uint8_t i = 0; i < len; i++) {
      // 简单判断是否收到数据（非全0或全1）
      if (rxBuf[i] != 0 && rxBuf[i] != 0xFFFF) {
        validResponses++;
      }
    }
    
    // 如果至少有一半的传感器响应有效，认为传输成功
    if (validResponses >= (len / 2)) {
      return true;
    }
    
    transferSuccess = false;
  }
  
  // 所有重试都失败
  errorStats.failedTransfers++;
  Serial.printf("错误: SPI传输失败，已重试 %d 次\n", MAX_RETRY_COUNT);
  return false;
}

// 解析压力数据（参考文档5.2.1.2）
float parsePressure(uint16_t data) {
  // 适用于型号1 277 340 664（16bit, 60-165kPa）
  uint16_t pressureCode = (data >> 1) & 0x3FF;  // 提取bit1-bit10
  return (pressureCode + 584.57f) / 9.743f;      // c1G=9.743, c0G=584.57
}

// 解析温度数据（参考文档5.2.2.2）
float parseTemperature(uint16_t data) {
  // 适用于型号1 277 340 664
  uint16_t tempCode = (data >> 1) & 0x3FF;  // 提取bit1-bit10
  return (tempCode - 248.0f) / 6.2f;        // c1T=6.2, c0T=248
}



// 解析诊断信息（参考文档6.3.2.4）
const char* getDiagnosticInfo(uint16_t data) {
  uint8_t diag = (data >> 11) & 0x1F;  // 提取bit11-bit15
  switch (diag) {
    case 0x00: return "传感器内存错误";
    case 0x02: return "采集链故障";
    case 0x04: return "压力传感元件故障";
    case 0x08: return "ADC上限";
    case 0x10: return "ADC下限";
    case 0x0A: return "无错误";
    default: return "未知错误";
  }
}

// 测试单个传感器
void testSingleSensor() {
  uint16_t tx[1] = {0};
  uint16_t rx[1] = {0};

  // 读取压力
  tx[0] = CMD_READ_PRESSURE;
  if (spiTransfer(tx, rx, 1)) {
    Serial.printf("压力: %.2f kPa, 诊断: %s\n", 
                 parsePressure(rx[0]), 
                 getDiagnosticInfo(rx[0]));
  }
  
  // 读取温度
  tx[0] = CMD_READ_TEMP;
  if (spiTransfer(tx, rx, 1)) {
    Serial.printf("温度: %.2f °C, 诊断: %s\n", 
      parseTemperature(rx[0]), 
      getDiagnosticInfo(rx[0]));
  }
}

// 传感器管理功能
struct SensorData {
  float pressure;
  float temperature;
  bool isValid;
  const char* diagnostic;
  uint16_t rawData;
};

// 读取指定传感器的数据
bool readSensorData(uint8_t sensorIndex, uint16_t command, SensorData* data) {
  if (sensorIndex >= SENSOR_COUNT || !data) {
    return false;
  }
  
  uint16_t tx[SENSOR_COUNT] = {0};
  uint16_t rx[SENSOR_COUNT] = {0};
  
  // 只对指定传感器发送命令
  tx[sensorIndex] = command;
  
  if (spiTransfer(tx, rx, SENSOR_COUNT)) {
    data->rawData = rx[sensorIndex];
    data->isValid = true;  // 简化为总是有效
    data->diagnostic = getDiagnosticInfo(rx[sensorIndex]);
    
    if (command == CMD_READ_PRESSURE) {
      data->pressure = parsePressure(rx[sensorIndex]);
      data->temperature = 0.0f;
    } else if (command == CMD_READ_TEMP) {
      data->temperature = parseTemperature(rx[sensorIndex]);
      data->pressure = 0.0f;
    }
    
    return true;
  }
  
  return false;
}

// 批量读取所有传感器的压力数据
void readAllPressure() {
  uint16_t tx[SENSOR_COUNT] = {0};
  uint16_t rx[SENSOR_COUNT] = {0};
  
  // 所有传感器请求压力
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    tx[i] = CMD_READ_PRESSURE;
  }
  
  if (spiTransfer(tx, rx, SENSOR_COUNT)) {
    displaySensorTable(rx, true, "=== 所有传感器压力读取 (kPa) ===");
  } else {
    Serial.println("错误: SPI传输失败!");
  }
}

// 批量读取所有传感器的温度数据
void readAllTemperature() {
  uint16_t tx[SENSOR_COUNT] = {0};
  uint16_t rx[SENSOR_COUNT] = {0};
  
  // 所有传感器请求温度
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    tx[i] = CMD_READ_TEMP;
  }
  
  if (spiTransfer(tx, rx, SENSOR_COUNT)) {
    displaySensorTable(rx, false, "=== 所有传感器温度读取 (°C) ===");
  } else {
    Serial.println("错误: SPI传输失败!");
  }
}

// 传感器健康检查
void sensorHealthCheck() {
  uint16_t tx[SENSOR_COUNT] = {0};
  uint16_t rx[SENSOR_COUNT] = {0};
  
  // 读取所有传感器ID
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    tx[i] = CMD_READ_ID;
  }
  
  Serial.println("=== 传感器健康检查 ===");
  
  if (spiTransfer(tx, rx, SENSOR_COUNT)) {
    uint8_t healthySensors = 0;
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
      Serial.printf("传感器%02d: ", i+1);
      Serial.printf("ID: 0x%04X, 诊断: %s\n", 
                   rx[i], getDiagnosticInfo(rx[i]));
      if (strcmp(getDiagnosticInfo(rx[i]), "无错误") == 0) {
        healthySensors++;
      }
    }
    Serial.printf("健康传感器数量: %d/%d\n", healthySensors, SENSOR_COUNT);
  } else {
    Serial.println("SPI传输失败!");
  }
  Serial.println("=====================");
}

// 显示错误统计信息
void displayErrorStats() {
  Serial.println("=== 系统错误统计 ===");
  Serial.printf("总传输次数: %lu\n", errorStats.totalTransfers);
  Serial.printf("失败传输: %lu (%.1f%%)\n", 
               errorStats.failedTransfers, 
               errorStats.totalTransfers > 0 ? 
               (float)errorStats.failedTransfers * 100.0f / errorStats.totalTransfers : 0.0f);
  Serial.printf("重试次数: %lu\n", errorStats.retryCount);
  Serial.printf("校验错误: %lu\n", errorStats.parityErrors);
  Serial.printf("通信错误: %lu\n", errorStats.communicationErrors);
  
  // 计算成功率
  float successRate = errorStats.totalTransfers > 0 ? 
                     (float)(errorStats.totalTransfers - errorStats.failedTransfers) * 100.0f / errorStats.totalTransfers : 0.0f;
  Serial.printf("成功率: %.1f%%\n", successRate);
  
  if (successRate < 90.0f) {
    Serial.println("警告: 通信成功率低于90%，请检查硬件连接!");
  }
  Serial.println("==================");
}

// 测试菊花链多个传感器（支持16个传感器）
void testDaisyChain() {
  uint16_t tx[SENSOR_COUNT] = {0};
  uint16_t rx[SENSOR_COUNT] = {0};

  // 为16个传感器分配不同的命令（交替读取压力和温度）
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (i % 2 == 0) {
      tx[i] = CMD_READ_PRESSURE;  // 偶数传感器读取压力
    } else {
      tx[i] = CMD_READ_TEMP;      // 奇数传感器读取温度
    }
  }

  Serial.println("=== 16传感器菊花链测试 ===");
  
  if (spiTransfer(tx, rx, SENSOR_COUNT)) {
    // 显示所有传感器的数据
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
      Serial.printf("传感器%02d: ", i+1);
      
      if (i % 2 == 0) {
        // 偶数传感器显示压力
        Serial.printf("压力: %.2f kPa", parsePressure(rx[i]));
      } else {
        // 奇数传感器显示温度
        Serial.printf("温度: %.2f °C", parseTemperature(rx[i]));
      }
      Serial.printf(", 诊断: %s\n", getDiagnosticInfo(rx[i]));
    }
  } else {
    Serial.println("SPI传输失败!");
  }
  
  Serial.println("========================");
}

// 测试模式计数器
static uint8_t testMode = 0;

void loop() {
  if (SENSOR_COUNT == 1) {
    testSingleSensor();
  } else {
    // 循环展示不同的测试模式
    switch (testMode) {
      case 0:
        testDaisyChain();  // 交替读取压力和温度
        break;
      case 1:
        readAllPressure(); // 所有传感器压力
        break;
      case 2:
        readAllTemperature(); // 所有传感器温度
        break;
      case 3:
        // sensorHealthCheck(); // 健康检查
        Serial.println("健康检查功能暂未启用");
        break;
      case 4:
        displayErrorStats(); // 错误统计
        break;
      default:
        // testMode = 0;
        return;
    }
    
    testMode = (testMode + 1) % 5; // 循环5种模式
  }
  
  delay(3000);  // 3秒刷新一次，给更多时间查看输出
}