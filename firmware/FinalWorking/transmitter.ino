#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>

#define SDA_PIN 8
#define SCL_PIN 9

#define MPU_ADDR 0x68

// MPU6500/6050 register map (compatible between both chips)
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H  0x43
#define WHO_AM_I     0x75

int16_t axRaw, ayRaw, azRaw;
int16_t gxRaw, gyRaw, gzRaw;

float pitch = 0, roll = 0, yaw = 0;
unsigned long lastTime = 0;
const float alpha = 0.98;

uint8_t receiverMacAddress[] = {0x3C, 0x84, 0x27, 0x1D, 0x41, 0xA0};

struct PacketData 
{
  byte xAxisValue;
  byte yAxisValue;
  byte zAxisValue;  
};
PacketData data;

void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status)
{
  // Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Message sent" : "Message failed");
}

void writeRegister(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void readRegisters(uint8_t startReg, uint8_t count, uint8_t *buffer)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(startReg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, count);
  for (int i = 0; i < count && Wire.available(); i++)
  {
    buffer[i] = Wire.read();
  }
}

void setup()
{
  Serial.begin(115200);
  // Add a 2 second delay so the Serial Monitor has time to open before it prints
  delay(2000); 
  Serial.println("\n\n--- TRANSMITTER BOOTING ---");

  // 1. Init I2C FIRST (This prevents crashing if ESP-NOW fails later)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Serial.println("I2C Pins Configured.");

  // 2. Init Wi-Fi
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) 
  {
    Serial.println("ERROR: Failed initializing ESP-NOW");
    while(1) { delay(100); } // Stop the code here instead of crashing loop
  }
  Serial.println("Success: Initialized ESP-NOW");

  esp_now_register_send_cb(OnDataSent);

  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo)); 
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = 0;   
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK)
  {
    Serial.println("ERROR: Failed to add peer MAC address");
    while(1) { delay(100); } // Stop the code here instead of crashing loop
  }
  Serial.println("Success: Added peer");

  // 3. Check Sensor Wiring
  uint8_t whoAmI;
  readRegisters(WHO_AM_I, 1, &whoAmI);
  Serial.print("WHO_AM_I Register returns: 0x");
  Serial.println(whoAmI, HEX);

  if (whoAmI == 0 || whoAmI == 0xFF) {
    Serial.println("CRITICAL ERROR: Sensor not found! Check SDA and SCL wiring.");
    while(1) { delay(100); } // Stop here to prevent crashing
  }

  // Wake up the sensor (clears sleep bit)
  writeRegister(PWR_MGMT_1, 0x00);
  delay(100);

  Serial.println("MPU6500 successfully initialized!");
  Serial.println("--- STARTING TO SEND DATA ---");

  lastTime = millis();
}

void loop() 
{
  uint8_t accelBuffer[6];
  uint8_t gyroBuffer[6];

  readRegisters(ACCEL_XOUT_H, 6, accelBuffer);
  readRegisters(GYRO_XOUT_H, 6, gyroBuffer);

  axRaw = (accelBuffer[0] << 8) | accelBuffer[1];
  ayRaw = (accelBuffer[2] << 8) | accelBuffer[3];
  azRaw = (accelBuffer[4] << 8) | accelBuffer[5];

  gxRaw = (gyroBuffer[0] << 8) | gyroBuffer[1];
  gyRaw = (gyroBuffer[2] << 8) | gyroBuffer[3];
  gzRaw = (gyroBuffer[4] << 8) | gyroBuffer[5];

  // Convert to physical units (default sensitivity: accel ±2g, gyro ±250°/s)
  float accelX = axRaw / 16384.0;
  float accelY = ayRaw / 16384.0;
  float accelZ = azRaw / 16384.0;

  float gyroX = gxRaw / 131.0; // deg/s
  float gyroY = gyRaw / 131.0;
  float gyroZ = gzRaw / 131.0;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float accelPitch = atan2(accelY, sqrt(accelX * accelX + accelZ * accelZ)) * 180 / PI;
  float accelRoll  = atan2(-accelX, accelZ) * 180 / PI;

  pitch = alpha * (pitch + gyroX * dt) + (1 - alpha) * accelPitch;
  roll  = alpha * (roll + gyroY * dt) + (1 - alpha) * accelRoll;
  yaw   += gyroZ * dt;

  int xAxisValue = constrain((int)roll, -90, 90);
  int yAxisValue = constrain((int)pitch, -90, 90);
  int zAxisValue = constrain((int)yaw, -90, 90);

  data.xAxisValue = map(xAxisValue, -90, 90, 0, 254); 
  data.yAxisValue = map(yAxisValue, -90, 90, 0, 254);
  data.zAxisValue = map(zAxisValue, -90, 90, 0, 254);    

  esp_now_send(receiverMacAddress, (uint8_t *) &data, sizeof(data));

  Serial.printf("values X: %d | Y: %d | Z: %d\n", xAxisValue, yAxisValue, zAxisValue);

  delay(50);
}
