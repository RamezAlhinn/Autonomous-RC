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

#ifndef ARDUINO_SYSTEM_REAR_IMU_WHEEL
#define ARDUINO_SYSTEM_REAR_IMU_WHEEL

#define USE_USBCON

#include "arduino_system.h"
#include <Arduino.h>
#include <math.h>

// #include <Sparkfun_MPU-9250/src/Sparkfun_MPU9250.h>

extern const uint16_t arduinoVersion;
//////////////////////////////////////////////////////////////////////////////
/// \brief A helper struct to hold all data concerning wheelencoding.
///
//////////////////////////////////////////////////////////////////////////////
struct WheelEncoder
{
    int left_dir = 0;
    int right_dir = 0;

    unsigned long left_tach = 0;
    unsigned long right_tach = 0;
};

struct WheelData{
    int left_dir;
    int right_dir;

    unsigned long left_tach;
    unsigned long right_tach;
    float speed_left_ms; // direct speed calculation
    float speed_right_ms;
};

union wheel_msg{
    WheelData data;
    byte raw[20];
};

// struct wheel_sensor_data_t {
//     uint32_t wheel_tach_left; 
//     uint32_t wheel_tach_right; 
//     uint8_t wheel_direction_left;
//     uint8_t wheel_direction_right;
//     float speed_left_ms;
//     float speed_right_ms;
//     float speed_avg_ms;
//     struct IMU_Data;
// };

//////////////////////////////////////////////////////////////////////////////
/// \brief The arduino system for imu and wheel. Its id is ARDUINO_REAR_IMU_WHEELENC.
///
/// This system gathers all imu and wheel data and sends them to the host.
///
//////////////////////////////////////////////////////////////////////////////
class ArduinoSystemRearImuWheel : public ArduinoSystem
{
public:
    ArduinoSystemRearImuWheel();
    ~ArduinoSystemRearImuWheel();

	bool setup();
	void update();
	uint8_t get_id();
protected:

private:
    // MPU9250 myIMU;
    unsigned long timestamp_wheel = 0;
    const float wheel_circumference = 0.1015*M_PI;
    const float ticks_per_rotation = 30.0;
    char req;
    void _send_data(wheel_msg& msg);
};

#endif
