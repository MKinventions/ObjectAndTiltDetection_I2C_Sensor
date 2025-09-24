#include <Arduino.h>
#include <avr/wdt.h>
#include <Wire.h>
#include <EEPROM.h>
#include <ultrasonic.h>
#include <voltageSensor.h>
#include <accelerometer.h>

const int trigPin1 = 7, echoPin1 = 8;
const int trigPin2 = 6, echoPin2 = 5;
const int trigPin3 = 4, echoPin3 = 3;
const int trigPin4 = 11, echoPin4 = 10;

const int xaxisPin = A0;
const int yaxisPin = A1;
const int zaxisPin = A2;

const int irPin1 = 9;
const int irPin2 = 12;

const int voltagePin = A3;

UltraSensor sensor1(trigPin1, echoPin1);
UltraSensor sensor2(trigPin2, echoPin2);
UltraSensor sensor3(trigPin3, echoPin3);
UltraSensor sensor4(trigPin4, echoPin4);

#define ULTRA_CONFIG_ADDR 0
#define ULTRA_ENABLE_ADDR 1
#define IR_ENABLE_ADDR 2
#define AXIS_ENABLE_ADDR 3
#define VOLTAGE_ENABLE_ADDR 4


// -------------------- I2C --------------------
#define I2C_ADDR  0x10
#define DEVICE_ID 0x42  // Example unique device ID

uint8_t regAddr = 0x00;

// -------------------- Registers --------------------
#define REG_WHO_AM_I     0x11
#define REG_ULTRA_CONFIG 0x20
#define REG_ULTRA_ENABLE 0x21
#define REG_ULTRA_CMD    0x22
#define REG_ULTRA_STATUS 0x23
#define REG_ULTRA1_DIST  0x24
#define REG_ULTRA2_DIST  0x25
#define REG_ULTRA3_DIST  0x26
#define REG_ULTRA4_DIST  0x27

#define REG_IR_ENABLE    0x28
#define REG_IR1          0X29
#define REG_IR2          0X30

#define REG_AXIS_ENABLE  0x31
#define REG_X_AXIS       0x32
#define REG_Y_AXIS       0x33
#define REG_Z_AXIS       0x34

#define REG_VOLTAGE_ENABLE 0x38
#define REG_VOLTAGE_HIGH   0x39
#define REG_VOLTAGE_LOW    0x40


// -------------------- Globals --------------------
byte ultra_enable = 0x0F;  // all 4 enabled by default
byte ultra_config = 0x00;  // 5 samples, filter OFF by default
byte ir_enable = 0x00;
byte axis_enable = 0x00;
byte voltage_enable = 0x00;

int ultra1_enable = 0;
int ultra2_enable = 0;
int ultra3_enable = 0;
int ultra4_enable = 0;
uint8_t ultra_filter_mode = 0;
uint8_t ultra_samples_mode = 0;

uint8_t ultra1_distance = 0;
uint8_t ultra2_distance = 0;
uint8_t ultra3_distance = 0;
uint8_t ultra4_distance = 0;

int ir1_enable = 0;
int ir2_enable = 0;
int allaxis_enable = 0;
int voltage_enabled = 0;

int8_t xVal = 0, yVal = 0, zVal = 0;
float inputVoltage = 0.0;
uint8_t leftIrSensor = 0;
uint8_t rightIrSensor = 0;
uint16_t voltage_mV = 0;
uint8_t voltage_highByte = 0;
uint8_t voltage_lowByte  = 0;

int xaxis_offset = 0;
int yaxis_offset = 0;
int zaxis_offset = 0;


// -------------------- I2C Events --------------------
void receiveEvent(int howMany) {
  if (howMany < 1) return;
  regAddr = Wire.read();
  if (howMany > 1) {
    uint8_t val = Wire.read();
    switch (regAddr) {
      case REG_ULTRA_CONFIG:
        ultra_config = val;
        EEPROM.update(ULTRA_CONFIG_ADDR, ultra_config);
        break;
      case REG_ULTRA_ENABLE:
        ultra_enable = val;
        EEPROM.update(ULTRA_ENABLE_ADDR, ultra_enable);
        break;
      case REG_IR_ENABLE:
        ir_enable = val;
        EEPROM.update(IR_ENABLE_ADDR, ir_enable);
        break;
      case REG_AXIS_ENABLE:
        axis_enable = val;
        EEPROM.update(AXIS_ENABLE_ADDR, axis_enable);
        break;        
      case REG_VOLTAGE_ENABLE:
        voltage_enable = val;
        EEPROM.update(VOLTAGE_ENABLE_ADDR, voltage_enable);
        break;   
      }
  }
}

void requestEvent() {
  uint8_t value = 0;
  switch (regAddr) {
    case REG_WHO_AM_I:
      value = DEVICE_ID;
      break;
    case REG_ULTRA_STATUS:
      value = (ultra_filter_mode << 6) | (ultra_samples_mode << 4) | (ultra4_enable << 3) | (ultra3_enable << 2) | (ultra2_enable << 1) | (ultra1_enable << 0);  //[7:6], [5:4], [3:0]
      break;
    case REG_ULTRA1_DIST:
      value = ultra1_distance;
      break;
    case REG_ULTRA2_DIST:
      value = ultra2_distance;
      break;
    case REG_ULTRA3_DIST:
      value = ultra3_distance;
      break;
    case REG_ULTRA4_DIST:
      value = ultra4_distance;
      break;
    case REG_IR1:
      value = leftIrSensor;
      break;  
    case REG_IR2:
      value = rightIrSensor;
      break;  
    case REG_VOLTAGE_HIGH:
      value = voltage_highByte;
      break;  
    case REG_VOLTAGE_LOW:
      value = voltage_lowByte;
      break;
    case REG_X_AXIS:
      value = xVal;
      break;
    case REG_Y_AXIS:
      value = yVal;
      break;
    case REG_Z_AXIS:
      value = zVal;
      break;
  }
  Wire.write(value);
}

void debugPrint() {
  // Serial.print("CONFIG :");
  // Serial.print(ultra_config, HEX);Serial.println(", [" + byteToBinaryString(ultra_config) + "]");

  Serial.print("INFO - Enable: ");
  Serial.print(ultra4_enable);
  Serial.print(ultra3_enable);
  Serial.print(ultra2_enable);
  Serial.print(ultra1_enable);
  Serial.print(", Filter: ");
  Serial.print(ultra_filter_mode == 2 ? "[Median]" : ultra_filter_mode == 1 ? "[Average]"
                                                                            : "[Off]");
  Serial.print(", Sample: ");
  Serial.println(ultra_samples_mode == 2 ? "[20_Samples]" : ultra_samples_mode == 1 ? "[10_Samples]"
                                                                                    : "[5_Samples]");


  Serial.print("U1: ");
  Serial.print(ultra1_distance);
  Serial.print(", U2: ");
  Serial.print(ultra2_distance);
  Serial.print(", U3: ");
  Serial.print(ultra3_distance);
  Serial.print(", U4: ");
  Serial.print(ultra4_distance);

  Serial.print(" - X: ");
  Serial.print(xVal);
  Serial.print(" | Y: ");
  Serial.print(yVal);
  Serial.print(" | Z: ");
  Serial.print(zVal);


  Serial.print(" - Left IR  : "); Serial.print(leftIrSensor);
  Serial.print(" | Right IR : "); Serial.print(rightIrSensor);
  Serial.print(" | Input Voltage: "); Serial.print(inputVoltage, 2); Serial.println(" V");// 2 decimal places
}

// Converts 8-bit integer to binary string "xxxxxxxx"
String byteToBinaryString(uint8_t val) {
  String result = "";
  for (int i = 7; i >= 0; i--) {
    result += ((val >> i) & 1) ? '1' : '0';
  }
  return result;
}





void setup() {
    Serial.begin(9600);
  Serial.println();
  Serial.println("Restarted!");

    // Enable WDT with 2-second timeout
  wdt_enable(WDTO_2S);

  Wire.begin(I2C_ADDR);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);



  ultra_enable = EEPROM.read(ULTRA_ENABLE_ADDR);
  ultra_config = EEPROM.read(ULTRA_CONFIG_ADDR);
  ir_enable = EEPROM.read(IR_ENABLE_ADDR);
  axis_enable = EEPROM.read(AXIS_ENABLE_ADDR);
  voltage_enable = EEPROM.read(VOLTAGE_ENABLE_ADDR);
  Serial.print("READ ULTRASONIC_ENABLE : 0x"); Serial.print(ultra_enable, HEX);   Serial.println(",  [" + byteToBinaryString(ultra_enable) + "]");
  Serial.print("READ ULTRASONIC_CONFIG : 0x"); Serial.print(ultra_config, HEX);   Serial.println(",  [" + byteToBinaryString(ultra_config) + "]");
  Serial.print("READ IR_ENABLE         : 0x"); Serial.print(ir_enable, HEX);      Serial.println(",  [" + byteToBinaryString(ir_enable) + "]");
  Serial.print("READ AXIS_ENABLE       : 0x"); Serial.print(axis_enable, HEX);    Serial.println(",  [" + byteToBinaryString(axis_enable) + "]");
  Serial.print("READ VOLTAGE_ENABLE    : 0x"); Serial.print(voltage_enable, HEX); Serial.println(",  [" + byteToBinaryString(voltage_enable) + "]");


  sensor1.begin();
  sensor2.begin();
  sensor3.begin();
  sensor4.begin();

  pinMode(voltagePin, INPUT);
  pinMode(irPin1, INPUT_PULLUP);
  pinMode(irPin2, INPUT_PULLUP);
  pinMode(xaxisPin, INPUT);
  pinMode(yaxisPin, INPUT);
  pinMode(zaxisPin, INPUT);
  xaxis_offset = analogRead(xaxisPin);
  yaxis_offset = analogRead(yaxisPin);
  zaxis_offset = analogRead(zaxisPin);
  Serial.print("Offset - X: "); Serial.print(xaxis_offset);
  Serial.print(" | Y: "); Serial.print(yaxis_offset);
  Serial.print(" | Z: "); Serial.println(zaxis_offset);

}

void loop() {
  // Reset watchdog at the start of loop
  wdt_reset();
  
  static unsigned long lastUpdate = 0;
if (millis() - lastUpdate > 500) {


  ultra1_enable = (ultra_enable >> 0) & 0x01;  //0b00000001
  ultra2_enable = (ultra_enable >> 1) & 0x01;
  ultra3_enable = (ultra_enable >> 2) & 0x01;
  ultra4_enable = (ultra_enable >> 3) & 0x01;

  ultra_samples_mode = (ultra_config >> 0) & 0x3;  // 0x3 = 0b00000011
  ultra_filter_mode = (ultra_config >> 2) & 0x3;   // 0x3 = 0b00000011 Serial.println("ultra_filter_mode : [" + byteToBinaryString(ultra_filter_mode) + "]");

  uint8_t samples_mode = (ultra_samples_mode == 2) ? 20 : (ultra_samples_mode == 1) ? 10
                                                                                    : 5;  //samples 20, 10, 5
                                                                                      
  
  ir1_enable = (ir_enable >> 0) & 0x01;
  ir2_enable = (ir_enable >> 1) & 0x01;
  allaxis_enable = (axis_enable >> 0) & 0x01;
  voltage_enabled = (voltage_enable >> 0) & 0x01;



  sensor1.setSamples(samples_mode);
  sensor1.setFilter(ultra_filter_mode); // 0=off, 1=average, 2=median
  
  sensor2.setSamples(samples_mode);
  sensor2.setFilter(ultra_filter_mode); // 0=off, 1=average, 2=median
  
  sensor3.setSamples(samples_mode);
  sensor3.setFilter(ultra_filter_mode); // 0=off, 1=average, 2=median
  
  sensor4.setSamples(samples_mode);
  sensor4.setFilter(ultra_filter_mode); // 0=off, 1=average, 2=median


static unsigned long lastDebug = 0;
if (millis() - lastDebug > 2000) {
  debugPrint();
  lastDebug = millis();
}


  
  if (ultra1_enable == 1) {
    ultra1_distance = sensor1.readDistance();
  } else {
    ultra1_distance = 0;
  }

  if (ultra2_enable == 1) {
    ultra2_distance = sensor2.readDistance();
  } else {
    ultra2_distance = 0;
  }

  if (ultra3_enable == 1) {
    ultra3_distance = sensor3.readDistance();
  } else {
    ultra3_distance = 0;
  }

  if (ultra4_enable == 1) {
    ultra4_distance = sensor4.readDistance();
  } else {
    ultra4_distance = 0;
  }

  

if (voltage_enabled == 1)
{  
    inputVoltage = voltageRead(voltagePin);
  voltage_mV = (uint16_t)(inputVoltage * 100); // 496
  // Split into 2 bytes
  voltage_highByte = (voltage_mV >> 8) & 0xFF;
  voltage_lowByte  = voltage_mV & 0xFF;
}
else
{
  voltage_highByte = 0;
  voltage_lowByte  = 0;
}


if (ir1_enable == 1) {
  leftIrSensor = !digitalRead(irPin1);
}else{
  leftIrSensor = 0;
}
if (ir2_enable == 1) {
  rightIrSensor = !digitalRead(irPin2);
}else{
  rightIrSensor = 0;
}
  

  if (allaxis_enable == 1) {
  xVal = getAxis(xaxisPin, xaxis_offset);
  yVal = getAxis(yaxisPin, yaxis_offset);
  zVal = getAxis(zaxisPin, zaxis_offset);
  }else{
  xVal = 0; 
  yVal = 0; 
  zVal = 0;
  }


  lastUpdate = millis();

}

}
