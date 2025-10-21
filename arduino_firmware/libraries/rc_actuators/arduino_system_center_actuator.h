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

#ifndef ARDUINO_SYSTEM_CENTER_ACTUATOR_HPP
#define ARDUINO_SYSTEM_CENTER_ACTUATOR_HPP

#define USE_USBCON

#include "arduino_system.h"
#include <Servo.h>
#include <Arduino.h>

extern const uint16_t arduinoVersion;

#define RC_PUBLISH_INTERVAL 3000

//////////////////////////////////////////////////////////////////////////////
/// \brief The arduino system for the actuators. Its id is ARDUINO_CENTER_ACTUATORS
///
/// This arduino system processes all actuator ids. It controls the servos,
/// the light, the pipes and potis.
///lt_fd *fd = NULL; // needs to be initialized with so
//////////////////////////////////////////////////////////////////////////////

// Define CenterActuator Message

union control_msg{
    tServoData steering; // 1 byte
    tServoData acceleration; // 1 byte
    bool direction;
    byte raw[3];
};


class ArduinoSystemCenterActuator : public ArduinoSystem
{
public:
    ArduinoSystemCenterActuator();
    ~ArduinoSystemCenterActuator();

	bool setup();
	void update();
	uint8_t get_id();

    void _accelerate(control_msg &msg);
    void _steer(control_msg &msg);


//protected:


private:
    Servo _servo_steering;
    Servo _servo_speed;


    bool _emergency_stop = false;
    bool _rc_enabled = false;
    bool _is_previous_mode_rc = true;

    unsigned long _rc_last_publish_millis = 0;

    void _update_potis();
    void _receive_data(control_msg& msg);
    float _offset_speed;
    float _offset_steering;
};

#endif
