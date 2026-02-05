#include <SPI.h>
#include <Arduino.h>

// 硬件引脚定义（可根据实际布局修改）
#define PIN_NCS 4    // 片选信号
#define PIN_SCK 5   // 时钟信号
#define PIN_MOSI 6  // 主机输出/从机输入
#define PIN_MISO 7  // 主机输入/从机输出

// 传感器数量配置（1或多个，菊花链模式）
#define MAX_SENSORS 16
static uint8_t sensorCount = MAX_SENSORS;

// 16bit帧外模式命令集（参考文档6.3.2.4）
#define CMD_READ_PRESSURE  0x2000  // 请求压力+诊断信息
#define CMD_READ_TEMP      0x4000  // 请求温度+诊断信息
#define CMD_READ_ID        0x8000  // 请求配置标识
#define CMD_POWER_DOWN     0xA000  // 触发掉电模式
#define CMD_DIAG_RESET     0x1000  // 诊断复位位（bit12=1）

static uint16_t currentCommand = CMD_READ_PRESSURE;

// SPI配置参数（参考文档6.2.1和6.2.3）
#define SPI_CLOCK 1000000  // 1MHz时钟（0.1-5MHz范围内）
#define SPI_MODE_SETTING SPI_MODE1         // CPOL=0, CPHA=1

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

  Serial.println("SMP581 16-bit out-of-frame daisy-chain test started");
  Serial.printf("Sensor count: %d\n", sensorCount);
  Serial.println("Serial command mode ready");
  Serial.println("Use AA + command. Examples: AAA05, AAB2000");
  Serial.println("Register Access: AAC<Addr> (Read), AAD<Addr><Val> (Write)");
  Serial.println("Examples: AAC10 (Read Reg 0x10), AAD10FF (Write 0xFF to 0x10)");
  Serial.println("SPI mode: CPOL=0, CPHA=1 (MODE1)");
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
  
  for (uint8_t i = 0; i < sensorCount; i++) {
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
  Serial.println("+--------+----------+----------------+-----------+--------+");
  Serial.println("| Sensor |  Value   |  Diagnostic    |  Status   |  Raw   |");
  Serial.println("+--------+----------+----------------+-----------+--------+");
  
  for (uint8_t i = 0; i < sensorCount; i++) {
    float value = isPressure ? parsePressure(rxData[i]) : parseTemperature(rxData[i]);
    Serial.printf("|  %02d    | %7.2f  | %-14s | %-9s | 0x%04X |\n",
                  i+1,
                  value,
                  getDiagnosticInfo(rxData[i]),
                  "OK",
                  rxData[i]);
  }
  
  Serial.println("+--------+----------+----------------+-----------+--------+");
  
  // 显示统计信息
  SensorStats stats = {0};
  calculateStats(rxData, isPressure, &stats);
  
  if (stats.validSensors > 0) {
    Serial.printf("Stats: valid sensors %d/%d", stats.validSensors, sensorCount);
    if (isPressure) {
      Serial.printf(" | Pressure range: %.2f-%.2f kPa | Avg: %.2f kPa\n", 
                   stats.minPressure, stats.maxPressure, stats.avgPressure);
    } else {
      Serial.printf(" | Temperature range: %.2f-%.2f C | Avg: %.2f C\n", 
                   stats.minTemperature, stats.maxTemperature, stats.avgTemperature);
    }
  }
  Serial.println();
}

// SPI数据传输函数（支持菊花链，带重试机制）
bool spiTransfer(uint16_t *txBuf, uint16_t *rxBuf, uint8_t len) {
  // 参数验证
  if (!txBuf || !rxBuf || len == 0 || len > MAX_SENSORS) {
    Serial.println("Error: Invalid SPI transfer parameters");
    errorStats.communicationErrors++;
    return false;
  }

  errorStats.totalTransfers++;
  
  for (uint8_t retry = 0; retry < MAX_RETRY_COUNT; retry++) {
    if (retry > 0) {
      errorStats.retryCount++;
      Serial.printf("Retry transfer %d/%d\n", retry, MAX_RETRY_COUNT-1);
      delay(RETRY_DELAY_MS);
    }
    
    digitalWrite(PIN_NCS, LOW);  // 激活片选
    delayMicroseconds(10);       // 满足NCS建立时间要求

    hspi->beginTransaction(SPISettings(SPI_CLOCK, MSBFIRST, SPI_MODE_SETTING));
    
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
  Serial.printf("Error: SPI transfer failed after %d retries\n", MAX_RETRY_COUNT);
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
    case 0x00: return "Sensor memory error";
    case 0x02: return "Acquisition chain fault";
    case 0x04: return "Pressure sensing element fault";
    case 0x08: return "ADC high limit";
    case 0x10: return "ADC low limit";
    case 0x0A: return "No error";
    default: return "Unknown error";
  }
}

// 测试单个传感器
void testSingleSensor() {
  uint16_t tx[1] = {0};
  uint16_t rx[1] = {0};

  // 读取压力
  tx[0] = CMD_READ_PRESSURE;
  if (spiTransfer(tx, rx, 1)) {
    Serial.printf("Pressure: %.2f kPa, Diagnostic: %s\n", 
                 parsePressure(rx[0]), 
                 getDiagnosticInfo(rx[0]));
  }
  
  // 读取温度
  tx[0] = CMD_READ_TEMP;
  if (spiTransfer(tx, rx, 1)) {
    Serial.printf("Temperature: %.2f C, Diagnostic: %s\n", 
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
  if (sensorIndex >= sensorCount || !data) {
    return false;
  }
  
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};
  
  // 只对指定传感器发送命令
  tx[sensorIndex] = command;
  
  if (spiTransfer(tx, rx, sensorCount)) {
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
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};
  
  // 所有传感器请求压力
  for (uint8_t i = 0; i < sensorCount; i++) {
    tx[i] = CMD_READ_PRESSURE;
  }
  
  if (spiTransfer(tx, rx, sensorCount)) {
    displaySensorTable(rx, true, "=== All Sensors Pressure (kPa) ===");
  } else {
    Serial.println("Error: SPI transfer failed!");
  }
}

// 批量读取所有传感器的温度数据
void readAllTemperature() {
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};
  
  // 所有传感器请求温度
  for (uint8_t i = 0; i < sensorCount; i++) {
    tx[i] = CMD_READ_TEMP;
  }
  
  if (spiTransfer(tx, rx, sensorCount)) {
    displaySensorTable(rx, false, "=== All Sensors Temperature (C) ===");
  } else {
    Serial.println("Error: SPI transfer failed!");
  }
}

// 传感器健康检查
void sensorHealthCheck() {
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};
  
  // 读取所有传感器ID
  for (uint8_t i = 0; i < sensorCount; i++) {
    tx[i] = CMD_READ_ID;
  }
  
  Serial.println("=== Sensor Health Check ===");
  
  if (spiTransfer(tx, rx, sensorCount)) {
    uint8_t healthySensors = 0;
    for (uint8_t i = 0; i < sensorCount; i++) {
      Serial.printf("Sensor %02d: ", i+1);
      Serial.printf("ID: 0x%04X, Diagnostic: %s\n", 
                   rx[i], getDiagnosticInfo(rx[i]));
      if (strcmp(getDiagnosticInfo(rx[i]), "No error") == 0) {
        healthySensors++;
      }
    }
    Serial.printf("Healthy sensors: %d/%d\n", healthySensors, sensorCount);
  } else {
    Serial.println("SPI transfer failed!");
  }
  Serial.println("=====================");
}

// 显示错误统计信息
void displayErrorStats() {
  Serial.println("=== System Error Stats ===");
  Serial.printf("Total transfers: %lu\n", errorStats.totalTransfers);
  Serial.printf("Failed transfers: %lu (%.1f%%)\n", 
               errorStats.failedTransfers, 
               errorStats.totalTransfers > 0 ? 
               (float)errorStats.failedTransfers * 100.0f / errorStats.totalTransfers : 0.0f);
  Serial.printf("Retry count: %lu\n", errorStats.retryCount);
  Serial.printf("Parity errors: %lu\n", errorStats.parityErrors);
  Serial.printf("Communication errors: %lu\n", errorStats.communicationErrors);
  
  // 计算成功率
  float successRate = errorStats.totalTransfers > 0 ? 
                     (float)(errorStats.totalTransfers - errorStats.failedTransfers) * 100.0f / errorStats.totalTransfers : 0.0f;
  Serial.printf("Success rate: %.1f%%\n", successRate);
  
  if (successRate < 90.0f) {
    Serial.println("Warning: Communication success rate below 90%, check hardware connections!");
  }
  Serial.println("==================");
}

// 测试菊花链多个传感器（支持16个传感器）
void testDaisyChain() {
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};

  // 为16个传感器分配不同的命令（交替读取压力和温度）
  for (uint8_t i = 0; i < sensorCount; i++) {
    if (i % 2 == 0) {
      tx[i] = CMD_READ_PRESSURE;  // 偶数传感器读取压力
    } else {
      tx[i] = CMD_READ_TEMP;      // 奇数传感器读取温度
    }
  }

  Serial.println("=== 16-Sensor Daisy-Chain Test ===");
  
  if (spiTransfer(tx, rx, sensorCount)) {
    // 显示所有传感器的数据
    for (uint8_t i = 0; i < sensorCount; i++) {
      Serial.printf("Sensor %02d: ", i+1);
      
      if (i % 2 == 0) {
        // 偶数传感器显示压力
        Serial.printf("Pressure: %.2f kPa", parsePressure(rx[i]));
      } else {
        // 奇数传感器显示温度
    Serial.printf("Temperature: %.2f C", parseTemperature(rx[i]));
      }
      Serial.printf(", Diagnostic: %s\n", getDiagnosticInfo(rx[i]));
    }
  } else {
    Serial.println("SPI transfer failed!");
  }
  
  Serial.println("========================");
}

// 测试模式计数器
void runAndPrint(uint16_t cmd) {
  uint16_t tx[MAX_SENSORS] = {0};
  uint16_t rx[MAX_SENSORS] = {0};
  for (uint8_t i = 0; i < sensorCount; i++) tx[i] = cmd;
  if (spiTransfer(tx, rx, sensorCount)) {
    if (cmd == CMD_READ_PRESSURE) {
      displaySensorTable(rx, true, "=== All Sensors Pressure (kPa) ===");
    } else if (cmd == CMD_READ_TEMP) {
      displaySensorTable(rx, false, "=== All Sensors Temperature (°C) ===");
    } else if (cmd == CMD_READ_ID) {
      Serial.println("=== Sensor IDs ===");
      uint8_t healthySensors = 0;
      for (uint8_t i = 0; i < sensorCount; i++) {
        Serial.printf("Sensor %02d: ID: 0x%04X, Diagnostic: %s\n", i+1, rx[i], getDiagnosticInfo(rx[i]));
        if (strcmp(getDiagnosticInfo(rx[i]), "No error") == 0) healthySensors++;
      }
      Serial.printf("Healthy sensors: %d/%d\n", healthySensors, sensorCount);
      Serial.println("=====================");
    } else {
      Serial.printf("Unknown command 0x%04X\n", cmd);
    }
  } else {
    Serial.println("SPI transfer failed!");
  }
}

// 读寄存器
uint8_t spiReadRegister(uint8_t regAddr) {
  // C和D指令要求使用SPI_MODE0 (CPOL=0, CPHA=0)
  hspi->beginTransaction(SPISettings(SPI_CLOCK, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_NCS, LOW);
  
  // 发送寄存器地址（最高位为1表示读，根据具体设备协议可能需要调整）
  hspi->transfer(regAddr | 0x80); 
  uint8_t value = hspi->transfer(0x00); // 发送空字节以读取数据
  
  digitalWrite(PIN_NCS, HIGH);
  hspi->endTransaction();
  
  Serial.printf("Read Register 0x%02X: 0x%02X\n", regAddr, value);
  return value;
}

// 写寄存器
void spiWriteRegister(uint8_t regAddr, uint8_t value) {
  // C和D指令要求使用SPI_MODE0 (CPOL=0, CPHA=0)
  hspi->beginTransaction(SPISettings(SPI_CLOCK, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_NCS, LOW);
  
  // 发送寄存器地址（最高位为0表示写，根据具体设备协议可能需要调整）
  hspi->transfer(regAddr & 0x7F);
  hspi->transfer(value);
  
  digitalWrite(PIN_NCS, HIGH);
  hspi->endTransaction();
  
  Serial.printf("Write Register 0x%02X: 0x%02X\n", regAddr, value);
}

void processSerialInput() {
  static String buf;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      String s = buf;
      buf = "";
      s.trim();
      s.toUpperCase();
      if (s.length() < 3) return;
      if (!s.startsWith("AA")) {
        Serial.println("Invalid header");
        return;
      }
      char cmd = s.charAt(2);
      String payload = s.substring(3);
      if (cmd == 'A') {
        int n = payload.toInt();
        if (n >= 1 && n <= MAX_SENSORS) {
          sensorCount = (uint8_t)n;
          Serial.printf("Sensor count set to %d\n", sensorCount);
        } else {
          Serial.println("Invalid sensor count");
        }
      } else if (cmd == 'B') {
        uint16_t v = (uint16_t)strtoul(payload.c_str(), NULL, 16);
        if (v == CMD_READ_PRESSURE || v == CMD_READ_TEMP || v == CMD_READ_ID || v == CMD_POWER_DOWN) {
          currentCommand = v;
          Serial.printf("Command set to 0x%04X\n", currentCommand);
          runAndPrint(currentCommand);
        } else {
          currentCommand = v;
          Serial.printf("Command set to 0x%04X\n", currentCommand);
          runAndPrint(currentCommand);
        }
      } else if (cmd == 'C') {
        if (payload.length() == 2) {
          uint8_t regAddr = (uint8_t)strtoul(payload.substring(0, 2).c_str(), NULL, 16);
          spiReadRegister(regAddr);
        } else {
          Serial.println("Invalid format for Read Register. Use AAC<RegAddr>");
        }
      } else if (cmd == 'D') {
        if (payload.length() == 4) {
          uint8_t regAddr = (uint8_t)strtoul(payload.substring(0, 2).c_str(), NULL, 16);
          uint8_t value = (uint8_t)strtoul(payload.substring(2, 4).c_str(), NULL, 16);
          spiWriteRegister(regAddr, value);
        } else {
          Serial.println("Invalid format for Write Register. Use AAD<RegAddr><Value>");
        }
      } else {
        Serial.println("Unknown command");
      }
    } else {
      buf += c;
    }
  }
}

void loop() {
  processSerialInput();
  delay(10);
}
