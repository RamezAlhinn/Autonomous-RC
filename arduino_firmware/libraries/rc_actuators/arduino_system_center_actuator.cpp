/**
Copyright (c) 
Audi Autonomous Driving Cup. All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.
3.  All advertising materials mentioning features or use of this software must display the following acknowledgement: This product includes software developed by the Audi AG and its contributors for Audi Autonomous Driving Cup.
4.  Neither the name of Audi nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY AUDI AG AND CONTRIBUTORS AS IS AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL AUDI AG OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.


**********************************************************************
* $Author:: spiesra  $  $Date:: 2018-05-15 09:29:11#$ $Rev:: 75422   $
**********************************************************************/

#include <Arduino.h>
#include "arduino_system_center_actuator.h"

control_msg msg;

ArduinoSystemCenterActuator::ArduinoSystemCenterActuator() : ArduinoSystem()
{

}

ArduinoSystemCenterActuator::~ArduinoSystemCenterActuator() {}

bool ArduinoSystemCenterActuator::setup()
{
    pinMode(PIN_RELAIS, OUTPUT);
    pinMode(PIN_REMOTE_RECEIVER_ENABLED, INPUT);

    pinMode(PIN_TURNSIGNAL_LEFT, OUTPUT);
    pinMode(PIN_TURNSIGNAL_RIGHT, OUTPUT);
    pinMode(PIN_BRAKE_LIGHT, OUTPUT);
    pinMode(PIN_REVERSE_LIGHT, OUTPUT);
    pinMode(PIN_DIM_LIGHT, OUTPUT);

    digitalWrite(PIN_TURNSIGNAL_LEFT, LOW);
    digitalWrite(PIN_TURNSIGNAL_RIGHT, LOW);
    digitalWrite(PIN_BRAKE_LIGHT, LOW);
    digitalWrite(PIN_REVERSE_LIGHT, LOW);
    digitalWrite(PIN_DIM_LIGHT, LOW);

    pinMode(PIN_ANA_POTI_STEERING, INPUT);
    pinMode(PIN_ANA_POTI_SPEED, INPUT);

    if (digitalRead(PIN_REMOTE_RECEIVER_ENABLED))
    {
        _rc_enabled = true;
        _is_previous_mode_rc = false;
    }

    // Serial Write here & Initialize Connection
    Serial.begin(9600);
    delay(20);


    digitalWrite(PIN_RELAIS, HIGH);

    if (!_rc_enabled)
    {
        if (!_servo_steering.attached())
        {
            _servo_steering.attach(PIN_STEER_SERV);
        }
        if (!_servo_speed.attached())
        {
            _servo_speed.attach(PIN_SPEED_CONTR);
        }
        _servo_steering.write(90);
        _servo_speed.writeMicroseconds(1500);
    }

    // Remove ROS Connection 
    //Serial.println("Central Actuator online")

    return true;
}

void ArduinoSystemCenterActuator::update()
{
    // Establish Connection with Host - indicating that we want to receive data
    Serial.write(START_BYTE);
    // Check POTI Calibration
    _update_potis();
    // Check RC Mode
    bool temp = digitalRead(PIN_REMOTE_RECEIVER_ENABLED);
    if (_rc_enabled != temp)
    {
        _is_previous_mode_rc = _rc_enabled;
        _rc_enabled = temp;

        if (!_rc_enabled && _is_previous_mode_rc)
        {
            // Autonomous mode is activated
            if (!_servo_steering.attached())
            {
                _servo_steering.attach(PIN_STEER_SERV);
            }
            if (!_servo_speed.attached())
            {
                _servo_speed.attach(PIN_SPEED_CONTR);
            }
            _servo_steering.write(90);
            _servo_speed.writeMicroseconds(1500);
        }

        if (_rc_enabled && !_is_previous_mode_rc)
        {
            if (_servo_steering.attached())
            {
                _servo_steering.detach();
            }
            if (_servo_speed.attached())
            {
                _servo_speed.detach();
            }
        }
    }
    // Remove ROS Connection - But here default message is published
    // Publish RC every X Seconds
    unsigned long currentMillis = millis();
    
    _receive_data(msg);
    _steer(msg);
    _accelerate(msg);
    
    // Confirm Update
    Serial.write(START_BYTE);




}

void ArduinoSystemCenterActuator::_receive_data(control_msg &msg){

    if (Serial.available() < 3){
        // error
        return;
    }
    for (byte n =0 ; n < 3; n++){
        msg.raw[n] = Serial.read();
    }
}



uint8_t ArduinoSystemCenterActuator::get_id()
{
    return _arduino_id;
}

void ArduinoSystemCenterActuator::_update_potis()
{
    uint16_t voltage_steering = analogRead(PIN_ANA_POTI_STEERING) * 4.882; // potis state

    _offset_steering = map(voltage_steering, 0, 5000, -10, 10);
}
// Has ROS Connection - Implement differently
void ArduinoSystemCenterActuator::_steer(control_msg& msg)
{
    if (_rc_enabled)
    {
        return;
    }
    uint8_t data = msg.steering.ui8Angle;
    if (data > 180)
        data = 180;                    // Limit max steering angle to 180
    data = map(data, 0, 180, 60, 120); // remap, so oversteering is not possible
    _servo_steering.write(data + _offset_steering);
}
// Has ROS Connection
void ArduinoSystemCenterActuator::_accelerate(control_msg& msg)
{
    if (_rc_enabled)
    {
        return;
    }
    uint8_t speed = msg.acceleration.ui8Angle;
    bool forward = msg.direction;

    if (speed == 0)
    {
        _servo_speed.write(90);
    }
    else if (forward)
    {
        uint8_t data = map(speed, 1, 100, 95, 130);
        _servo_speed.write(data);
    }
    else if (!forward)
    {
        uint8_t data = map(speed, 1, 100, 85, 60);
        _servo_speed.write(data);
    }
}