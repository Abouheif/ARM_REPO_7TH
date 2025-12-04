/*
ESP32 Chip model = ESP32-D0WD-V3 Rev 301
This chip has 2 cores
Chip ID: 12801312
Code By: Abdullah Abouheif - 221004346
*/

#include <Arduino.h>
#include <stdio.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Encoder.h>

//Initialize the LCD with its I2C address (e.g., 0x27 or 0x3F)
LiquidCrystal_I2C lcd(0x27, 16, 2);

//PIN INITIALIZATIONS
//Encoder pins
#define ENCA 33
#define ENCB 25
#define ENCX 26
#define ENCY 27
#define PPR 760     //pulses per revolution (MEASURED NOMINALLY)

//CONTROL PARAMETERS
float Kp = 0.5;
const int PWM_MAX = 255; 


// Global Position counters
volatile long enc1_Pos = 0;
volatile int lastEncA = 0;
volatile int lastEncB = 0;


volatile long enc2_Pos = 0;
volatile int lastEncX = 0;
volatile int lastEncY = 0;


//Potentiometers Initializations (Motor-Position/Speed-1/2)
//ESP32 - 38 pins (GIOP36, 39, 34, 35)
#define xMP1 36
#define xMS1 34 
#define xMP2 39
#define xMS2 35

//Motor Speed Control to connect to H-Bridge 
#define PWMA 13
#define PWMB 14

//H-Bridge INs 
#define IN1 4
#define IN2 0
#define IN3 2
#define IN4 15

/* Interrupt Service Routines */
void IRAM_ATTR readEncoder1() {
  bool A = digitalRead(ENCA);
  bool B = digitalRead(ENCB);
  if (A != lastEncA) { // Channel A changed
    if (A == B) enc1_Pos++;
    else enc1_Pos--;
  }

  lastEncA = A;
  lastEncB = B;
}

void IRAM_ATTR readEncoder2() {
  bool X = digitalRead(ENCX);
  bool Y = digitalRead(ENCY);

  if (X != lastEncX) { // Channel X changed
    if (X == Y) enc2_Pos++;
    else enc2_Pos--;
  }

  lastEncX = X;
  lastEncY = Y;
}
void xDriveMotor1(int x, int dir){
  //ENA pins intakes mapped PWM output from ESP32
  ledcWrite(PWMA, x);

  //Motor 1 drive
  if(dir == 1){
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  }
  else if(dir == -1){
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
}
void xDriveMotor2(int y, int dir){
  //ENA pins intakes mapped PWM output from ESP32
  ledcWrite(PWMB, y);

  //Motor 2 drive
  if(dir == 1){
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else if(dir == -1){
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  else{
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
}



void setup(){
  //Start Serial Communication (baud rate is 115200 using ESP32)
  Serial.begin(115200);

  //Output to H-Bridge for Speed Control

/*
                                  NEW ESP32 FUNCTIONS
  bool ledcAttachChannel(uint8_t pin, uint32_t freq, uint8_t resolution, int8_t channel);
  PIN, freq = 1KHz, resolution = 8 bits, channel 0-1
  Output pwm resolution correlates with frequency idfk how but let f = 1KHz with res = 8
*/
  ledcAttachChannel(PWMA, 1000, 8, 0);
  ledcAttachChannel(PWMB, 1000, 8, 1);

  //Initialize the LCD I2C and activate back-light
  lcd.init();
  lcd.backlight();

  //Initialize the pins' modes
  //Inputs from potentiometers
  pinMode(xMP1, INPUT); //map position with respect to pulses per revolution (MATH)
  pinMode(xMP2, INPUT);
  pinMode(xMS1, INPUT); //map speed with respect to 3.3V input to pots (0 --> 4095)
  pinMode(xMS2, INPUT);


  //Encoders' Configurations
  //Encoder 1
  pinMode(ENCA, INPUT_PULLUP);
  pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB), readEncoder1, CHANGE);
  //Encoder 2
  pinMode(ENCX, INPUT_PULLUP);
  pinMode(ENCY, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCX), readEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCY), readEncoder2, CHANGE);

  //Output to H-Bridge for motor direction
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

}

void loop() {
  //Potentiometer readings
  int SM1 = map(analogRead(xMS1), 0, 4095, 0, 255);
  int SM2 = map(analogRead(xMS2), 0, 4095, 0, 255);
  
  long targetM1 = map(analogRead(xMP1), 0, 4095, 0, PPR);
  long targetM2 = map(analogRead(xMP2), 0, 4095, 0, PPR);

  // Read positions atomically (to avoid inconsistent reads)
  noInterrupts();
  long pos1 = enc1_Pos;
  long pos2 = enc2_Pos;
  interrupts();

  //compute the error
  long error1 = targetM1 - pos1;
  long error2 = targetM2 - pos2;

  //proportional control
  int pwm1 = constrain(abs(error1) * Kp, 0, PWM_MAX);
  int pwm2 = constrain(abs(error2) * Kp, 0, PWM_MAX);

  int dir1 = (error1 > 0) ? 1 : (error1 < 0 ? -1 : 0);
  int dir2 = (error2 > 0) ? 1 : (error2 < 0 ? -1 : 0);

  // === Step 5: Drive motors ===
  xDriveMotor1(pwm1, dir1);
  xDriveMotor2(pwm2, dir2);
  
  Serial.print("Encoder1: ");
  Serial.print(pos1);

  Serial.print(" | Encoder2: ");
  Serial.print(pos2);

  Serial.print(" | Target1: "); 
  Serial.print(targetM1);


  Serial.print(" | Target2: "); 
  Serial.print(targetM2);


  Serial.print("         SM1:");
  Serial.print(SM1);
  Serial.print(" || SM2: ");
  Serial.println(SM2);

  
  //print on LCD screen
  lcd.setCursor(0, 0);
  lcd.print("E1:");
  lcd.print(pos1);
  lcd.print(" S1:");
  lcd.print(SM1);
  lcd.print("   ");

  lcd.setCursor(0, 1);
  lcd.print("E2:");
  lcd.print(pos2);
  lcd.print(" S2:");
  lcd.print(SM2);
  lcd.print("   ");

}
