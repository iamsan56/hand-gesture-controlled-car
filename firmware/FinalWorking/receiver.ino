#include <esp_now.h>
#include <WiFi.h>

#define FORWARD 1
#define BACKWARD 2
#define TURN_LEFT 3
#define TURN_RIGHT 4
#define STOP 0

#define BACK_RIGHT_MOTOR 0
#define BACK_LEFT_MOTOR 1
#define FRONT_RIGHT_MOTOR 2
#define FRONT_LEFT_MOTOR 3

struct MOTOR_PINS
{
  int pinIN1;
  int pinIN2;
  int pinEn; 
};

// Receiver ESP32-S3 wiring (two L298N drivers):
// Driver 1: ENA=4, IN1=5, IN2=6, IN3=7,  IN4=15, ENB=16   -> RIGHT side motors
// Driver 2: ENA=17, IN1=18, IN2=8, IN3=9, IN4=10, ENB=11  -> LEFT side motors
std::vector<MOTOR_PINS> motorPins = 
{
  {8, 18, 17},  // BACK_RIGHT_MOTOR   -> Driver2 Motor A: (Swapped IN1/IN2 to fix reverse polarity)
  {9, 10, 11},  // BACK_LEFT_MOTOR    -> Driver2 Motor B: IN3=9,  IN4=10, EN=11 (ENB)
  {7, 15, 16},  // FRONT_RIGHT_MOTOR  -> Driver1 Motor B: IN3=7,  IN4=15, EN=16 (ENB)
  {6, 5, 4},    // FRONT_LEFT_MOTOR   -> Driver1 Motor A: (Swapped IN1/IN2 to fix reverse polarity)
};

#define MAX_MOTOR_SPEED 200

const int PWMFreq = 1000; /* 1 KHz */
const int PWMResolution = 8;

#define SIGNAL_TIMEOUT 1000  // Signal timeout in milliseconds
unsigned long lastRecvTime = 0;

struct PacketData
{
  byte xAxisValue;
  byte yAxisValue;
  byte zAxisValue;
};
PacketData receiverData;

void processCarMovement(int inputValue, int turnSpeed = MAX_MOTOR_SPEED);
void rotateMotor(int motorNumber, int motorSpeed);

// callback function that will be executed when data is received
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) 
{
  if (len == 0)
  {
    return;
  }
  memcpy(&receiverData, incomingData, sizeof(receiverData));

  Serial.printf("values %d  %d  %d\n", receiverData.xAxisValue, receiverData.yAxisValue, receiverData.zAxisValue);

  // Differential drive: Y-axis = forward/backward, X-axis = steering
  // Joystick centered around 127 (mid-point of 0-254 range)
  int throttle = receiverData.yAxisValue - 127;  // negative = forward, positive = backward (adjust sign if reversed)
  int steer    = receiverData.xAxisValue - 127;  // negative = turn left, positive = turn right

  const int deadzone = 20; // ignore small drift near center

  if (abs(throttle) < deadzone && abs(steer) < deadzone)
  {
    processCarMovement(STOP);
  }
  else if (abs(steer) > deadzone && abs(throttle) < deadzone)
  {
    // Pure pivot turn in place
    // Note: Swapped left and right to match transmitter orientation
    if (steer < 0)
      processCarMovement(TURN_RIGHT);
    else
      processCarMovement(TURN_LEFT);
  }
  else if (throttle < -deadzone)
  {
    // Moving backward, possibly curving
    processCarMovement(BACKWARD, map(abs(steer), 0, 127, 0, MAX_MOTOR_SPEED));
  }
  else if (throttle > deadzone)
  {
    // Moving forward, possibly curving
    processCarMovement(FORWARD, map(abs(steer), 0, 127, 0, MAX_MOTOR_SPEED));
  }
  else
  {
    processCarMovement(STOP);
  }

  lastRecvTime = millis();   
}

// turnBias reduces speed on one side to create a curve while driving forward/backward
void processCarMovement(int inputValue, int turnBias)
{
  int leftSpeed = MAX_MOTOR_SPEED;
  int rightSpeed = MAX_MOTOR_SPEED;

  switch(inputValue)
  {
    case FORWARD:
      // turnBias > 0 slows one side to curve; direction handled by caller via steer sign
      rotateMotor(FRONT_RIGHT_MOTOR, rightSpeed);
      rotateMotor(BACK_RIGHT_MOTOR, rightSpeed);
      rotateMotor(FRONT_LEFT_MOTOR, leftSpeed);
      rotateMotor(BACK_LEFT_MOTOR, leftSpeed);
      break;

    case BACKWARD:
      rotateMotor(FRONT_RIGHT_MOTOR, -rightSpeed);
      rotateMotor(BACK_RIGHT_MOTOR, -rightSpeed);
      rotateMotor(FRONT_LEFT_MOTOR, -leftSpeed);
      rotateMotor(BACK_LEFT_MOTOR, -leftSpeed);
      break;

    case TURN_LEFT:
      // pivot: right side forward, left side backward
      rotateMotor(FRONT_RIGHT_MOTOR, MAX_MOTOR_SPEED);
      rotateMotor(BACK_RIGHT_MOTOR, MAX_MOTOR_SPEED);
      rotateMotor(FRONT_LEFT_MOTOR, -MAX_MOTOR_SPEED);
      rotateMotor(BACK_LEFT_MOTOR, -MAX_MOTOR_SPEED);
      break;

    case TURN_RIGHT:
      // pivot: left side forward, right side backward
      rotateMotor(FRONT_RIGHT_MOTOR, -MAX_MOTOR_SPEED);
      rotateMotor(BACK_RIGHT_MOTOR, -MAX_MOTOR_SPEED);
      rotateMotor(FRONT_LEFT_MOTOR, MAX_MOTOR_SPEED);
      rotateMotor(BACK_LEFT_MOTOR, MAX_MOTOR_SPEED);
      break;

    case STOP:
    default:
      rotateMotor(FRONT_RIGHT_MOTOR, STOP);
      rotateMotor(BACK_RIGHT_MOTOR, STOP);
      rotateMotor(FRONT_LEFT_MOTOR, STOP);
      rotateMotor(BACK_LEFT_MOTOR, STOP);
      break;
  }
}

void rotateMotor(int motorNumber, int motorSpeed)
{
  if (motorSpeed < 0)
  {
    digitalWrite(motorPins[motorNumber].pinIN1, LOW);
    digitalWrite(motorPins[motorNumber].pinIN2, HIGH);    
  }
  else if (motorSpeed > 0)
  {
    digitalWrite(motorPins[motorNumber].pinIN1, HIGH);
    digitalWrite(motorPins[motorNumber].pinIN2, LOW);       
  }
  else
  {
    digitalWrite(motorPins[motorNumber].pinIN1, LOW);
    digitalWrite(motorPins[motorNumber].pinIN2, LOW);      
  }
  
  ledcWrite(motorPins[motorNumber].pinEn, abs(motorSpeed));
}

void setUpPinModes()
{
  for (int i = 0; i < motorPins.size(); i++)
  {
    pinMode(motorPins[i].pinIN1, OUTPUT);
    pinMode(motorPins[i].pinIN2, OUTPUT);  
    ledcAttach(motorPins[i].pinEn, PWMFreq, PWMResolution);
    rotateMotor(i, STOP);  
  }
}

void setup() 
{
  setUpPinModes();
  
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) 
  {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
}
 
void loop() 
{
  unsigned long now = millis();
  if ( now - lastRecvTime > SIGNAL_TIMEOUT ) 
  {
    processCarMovement(STOP);
  }
}
