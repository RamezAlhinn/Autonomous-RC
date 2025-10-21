#include <Servo.h>
#include <string.h>
//#include <stdlib.h


#define PIN_RELAIS  int(4)
//#define USE_USBCON
#define PIN_STEERING_SERVO byte(6)
#define PIN_TRACTION_SERVO byte(5)
// 5 == acceleration, 6 == steering, A2 RC Switch 
#define PIN_RC_SWITCH A2
#define POTI_TRACTION A4
#define POTI_STEERING A5
#define USE_USBCON

Servo steering_servo;
Servo traction_servo;

int steering;
int traction;
char req[10];

uint16_t _voltage_steering;
float _offset_steering = 0;


unsigned long wd_last;
bool wd_flag = false;
const unsigned long wd_time = 5000;

void setup() {
  pinMode(PIN_RELAIS, OUTPUT);
  digitalWrite(PIN_RELAIS, HIGH);

  // Define input pins for potentiometers
  pinMode(POTI_TRACTION,INPUT);
  pinMode(POTI_STEERING,INPUT);
  
  pinMode(LED_BUILTIN, OUTPUT);
  //digitalWrite(LED_BUILTIN, HIGH);   // turn the LED on (HIGH is the voltage level)
  Serial.begin(9600);
  steering_servo.attach(PIN_STEERING_SERVO);
  traction_servo.attach(PIN_TRACTION_SERVO);

  steering_servo.writeMicroseconds(1500); // send "stop" signal to ESC.
  traction_servo.writeMicroseconds(1500); // send "stop" signal to ESC.

  wd_last = millis();

  delay(7000); // delay to allow the ESC to recognize the stopped signal
}

void loop() {
  
  //Serial.println("Enter PWM signal value 1100 to 1900, 1500 to stop");
  
  while (Serial.available() == 0) {
    if (millis() - wd_last > wd_time) {
        // Perform initial calibration of steering
      _voltage_steering = analogRead(POTI_STEERING)*4.882; // potis state
      _offset_steering = map(_voltage_steering,0,5000,-500,500);
      steering_servo.writeMicroseconds(1500 + _offset_steering); // send "stop" signal to ESC.
      traction_servo.writeMicroseconds(1500); // send "stop" signal to ESC.
      //Serial.println("Stopping");
    }
  }

  int vals = Serial.readBytesUntil('\r',req, 7);
  //Serial.flush();
  //Serial.println(vals);

  //Serial.println("Read");
  //Serial.println(req);

  char* pch = strtok(req," ");
  // Extract Command type

  //Serial.println(pch);
  steering = 1500; // send "stop" signal to ESC.
  traction = 1500; // send "stop" signal to ESC.
  if (*pch == 's')
  {
    wd_last = millis();
    pch = strtok(NULL," ");
    steering = atoi(pch);
    //Serial.print("steering: ");
    Serial.println(steering);
    //digitalWrite(LED_BUILTIN, LOW);    // turn the LED off by making the voltage LOW 
    steering_servo.writeMicroseconds(steering + _offset_steering);
  }
  else if (*pch == 't'){
    wd_last = millis();
    pch = strtok(NULL," ");
    traction = atoi(pch);
    //Serial.print("acceleration: ");
    Serial.println(traction);
    traction_servo.writeMicroseconds(traction);
  }
  
}