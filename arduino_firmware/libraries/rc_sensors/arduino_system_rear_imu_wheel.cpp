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

#include "arduino_system_rear_imu_wheel.h"
//#include "quaternionFilters.h"

WheelEncoder wheel;
WheelEncoder previous_wheel_phase;

void interupt_wheel_left();
void interupt_wheel_right();

//float test_counter = 0;

ArduinoSystemRearImuWheel::ArduinoSystemRearImuWheel() : ArduinoSystem()
    //_wheel_enc_info("rear_imu_wheel/wheel_sensor_info", &_wheel_info_msg)
{
    _arduino_id = ARDUINO_REAR_IMU_WHEELENC;
}

ArduinoSystemRearImuWheel::~ArduinoSystemRearImuWheel(){}

bool ArduinoSystemRearImuWheel::setup()
{
    // Wheel setup
    //attachInterrupt(PIN_INT_WHEEL_LEFT_TACH, &interupt_wheel_left, RISING);
    attachInterrupt(digitalPinToInterrupt(0), &interupt_wheel_left, RISING);
    //attachInterrupt(PIN_INT_WHEEL_RIGHT_TACH, &interupt_wheel_right, RISING);
    attachInterrupt(digitalPinToInterrupt(1), &interupt_wheel_right, RISING);

    pinMode(PIN_WHEEL_LEFT_DIR, INPUT);
    pinMode(PIN_WHEEL_RIGHT_DIR, INPUT);

    // No functionality in current setup
    //pinMode(PIN_WHEEL_LEFT_TACH, INPUT);
    //pinMode(PIN_WHEEL_RIGHT_TACH, INPUT);

    // if nothing is connected, random output appears ... https://www.arduino.cc/en/Tutorial/DigitalPins
    // so testing is difficult

    // // IMU setup
    // pinMode(PIN_GYRO_VSS_ENABLE, OUTPUT);
    // digitalWrite(PIN_GYRO_VSS_ENABLE, LOW);
    // delay(500);
    // digitalWrite(PIN_GYRO_VSS_ENABLE, HIGH);
    // delay(500);
    // Wire.begin();

    // uint8_t c = myIMU.readByte(MPU9250_ADDRESS, WHO_AM_I_MPU9250);

    // if(c == 0x71)
    // {
    //     myIMU.MPU9250SelfTest(myIMU.SelfTest);
    //     myIMU.calibrateMPU9250(myIMU.gyroBias, myIMU.accelBias);
    //     myIMU.initMPU9250();

    //     // Read the WHO_AM_I register of the magnetometer, this is a good test of
    //     // communication
    //     //uint8_t d = myIMU.readByte(AK8963_ADDRESS, WHO_AM_I_AK8963); // commented out because of no use
    //     myIMU.initAK8963(myIMU.magCalibration);
    // }else{
    //     return false;
    // }
    

    //_node_handle.initNode();
    //_node_handle.advertise(_wheel_enc_info);

    //while(!_node_handle.connected()) {
    //    _node_handle.spinOnce();
    //}
    //_node_handle.loginfo("wheel speed sensors started!");

    // Serial Write here & Initialize Connection
    Serial.begin(9600);
    delay(20);

    return true;
}

void ArduinoSystemRearImuWheel::update()
{
    //node_handle.spinOnce();
    // if (myIMU.readByte(MPU9250_ADDRESS, INT_STATUS) & 0x01)
    // {
    //     myIMU.readAccelData(myIMU.accelCount);  // Read the x/y/z adc values
    //     myIMU.getAres();

    //     // Now we'll calculate the accleration value into actual g's
    //     interupt_wheel_left// This depends on scale being set
    //     myIMU.ax = (float)myIMU.accelCount[0]*myIMU.aRes; // - accelBias[0];
    //     myIMU.ay = (float)myIMU.accelCount[1]*myIMU.aRes; // - accelBias[1];
    //     myIMU.az = (float)myIMU.accelCount[2]*myIMU.aRes; // - accelBias[2];

    //     myIMU.readGyroData(myIMU.gyroCount);  // Read the x/y/z adc values
    //     myIMU.getGres();

    //     // Calculate the gyro value into actual degrees per second
    //     // This depends on scale being set
    //     myIMU.gx = (float)myIMU.gyroCount[0]*myIMU.gRes;
    //     myIMU.gy = (float)myIMU.gyroCount[1]*myIMU.gRes;
    //     myIMU.gz = (float)myIMU.gyroCount[2]*myIMU.gRes;
    //     x-axis correction in milliGauss, should be
    //     // automatically calculated
    //     myIMU.magbias[0] = +470.;
    //     // User environmental x-axis correction in milliGauss TODO axis??
    //     myIMU.magbias[1] = +120.;
    //     // User environmental x-axis correction in milliGauss
    //     myIMU.magbias[2] = +125.;

    //     // Calculate the magnetometer values in milliGauss
    //     // Include factory calibration per data sheet and user environmental
    //     // corrections
    //     // Get actual magnetometer value, this depends on scale being set
    //     myIMU.mx = (float)myIMU.magCount[0]*myIMU.mRes*myIMU.magCalibration[0] -
    //                myIMU.magbias[0];
    //     myIMU.my = (float)myIMU.magCount[1]*myIMU.mRes*myIMU.magCalibration[1] -
    //                myIMU.magbias[1];
    //     myIMU.mz = (float)myIMU.magCount[2]*myIMU.mRes*myIMU.magCalibration[2] -
    //                myIMU.magbias[2];
    // }

    // myIMU.updateTime();
    // myIMU.delt_t = millis() - myIMU.count;

    // if (myIMU.delt_t > 1000 / ImuSamplingRate)
    // {
    //       //_com.send_IMU_data(myIMU.ax, myIMU.ay, myIMU.az, myIMU.gx, myIMU.gy, myIMU.gz, myIMU.mx, myIMU.my, myIMU.mz, myIMU.roll, myIMU.pitch, myIMU.yaw);
    //       myIMU.count = millis();
    //       myIMU.sumCount = 0;
    //       myIMU.sum = 0;
    // }

    wheel_msg msg;


    if (millis() - timestamp_wheel >= (40000 / WheelEncSamplingRate)){
        //_wheel_info_msg.wheel_tach_left = wheel.left_tach;
        //_wheel_info_msg.wheel_tach_right = wheel.right_tach;
        //_wheel_info_msg.wheel_direction_left = wheel.left_dir;
        //_wheel_info_msg.wheel_direction_right = wheel.right_dir;
        msg.data.left_tach = wheel.left_tach;
        //msg.data.left_tach = test_counter;
        //test_counter++;
        msg.data.right_tach = wheel.right_tach;
        //msg.data.right_tach = 0;
        msg.data.left_dir = wheel.left_dir;
        //msg.data.left_dir = test_counter%2;
        msg.data.right_dir = wheel.right_dir;
        //msg.data.right_dir = 0;
        float seconds_passed = (millis() - timestamp_wheel) / 1000;
        timestamp_wheel = millis();
        
        //_wheel_info_msg.speed_left_ms = ( static_cast<float> ((wheel.left_tach - previous_wheel_phase.left_tach)/ticks_per_rotation)*wheel_circumference)/seconds_passed;// *3.6; //rotations*wheel_circumference/seconds_passed
        //_wheel_info_msg.speed_right_ms =( static_cast<float> ((wheel.right_tach - previous_wheel_phase.right_tach)/ticks_per_rotation)*wheel_circumference)/seconds_passed; //*3.6;
        //_wheel_info_msg.speed_avg_ms = (( static_cast<float> ((wheel.left_tach + wheel.right_tach - previous_wheel_phase.right_tach - previous_wheel_phase.left_tach)/2.0)/ticks_per_rotation)*wheel_circumference)/seconds_passed;// *3.6;
        msg.data.speed_left_ms = ( static_cast<float> ((wheel.left_tach - previous_wheel_phase.left_tach)/ticks_per_rotation)*wheel_circumference)/seconds_passed;// *3.6; //rotations*wheel_circumference/seconds_passed
        msg.data.speed_right_ms = ( static_cast<float> ((wheel.right_tach - previous_wheel_phase.right_tach)/ticks_per_rotation)*wheel_circumference)/seconds_passed; //*3.6;
        //msg.data.speed_left_ms = test_counter;
        //test_counter = test_counter +  0.1;
        //msg.data.speed_right_ms = 0;
        // IMU_Data temp_IMU_data = {myIMU.ax, myIMU.ay, myIMU.az, myIMU.gx, myIMU.gy, myIMU.gz, myIMU.mx, myIMU.my, myIMU.mz, myIMU.roll, myIMU.pitch, myIMU.yaw};

        // _wheel_info_msg.imu_data = temp_IMU_data; 

        //_wheel_enc_info.publish(&_wheel_info_msg);
        previous_wheel_phase.left_tach = wheel.left_tach;
        previous_wheel_phase.right_tach = wheel.right_tach;

        _send_data(msg);
        //Serial.println("Working");
    }

}


void ArduinoSystemRearImuWheel::_send_data(wheel_msg& msg)
{
    int vals = Serial.readBytesUntil('\r',&req, 2);
    if (req == 'e')
    {
        //Serial.print("steering: ");
        Serial.print(msg.data.left_tach);
        Serial.print(" ");
        Serial.println(msg.data.right_tach);
        //digitalWrite(LED_BUILTIN, LOW);    // turn the LED off by making the voltage LOW 
    }
    else if (req == 'r')
    {
        msg.data.left_tach = 0.0;
        msg.data.right_tach = 0.0;
        wheel.left_tach = 0.0;
        wheel.right_tach = 0.0;
        //Serial.print("reset: ");
        Serial.print(msg.data.left_tach);
        Serial.print(" ");
        Serial.println(msg.data.right_tach);
        //digitalWrite(LED_BUILTIN, LOW);    // turn the LED off by making the voltage LOW 
    }
}


uint8_t ArduinoSystemRearImuWheel::get_id()
{
    return _arduino_id;
}

void interupt_wheel_left() {
    //wheel.left_dir = !(digitalRead(PIN_WHEEL_LEFT_DIR));
    // Left dir is not outputting anything
    wheel.left_dir = 0;
    wheel.left_tach++; // count nr of ticks, overflow at > 40 000 km
    digitalWrite(PIN_ANA_LED2, wheel.left_tach & 0x1);
}

void interupt_wheel_right() {
    wheel.right_dir = (digitalRead(PIN_WHEEL_RIGHT_DIR));
    wheel.right_dir = 0;
    wheel.right_tach++; // count nr of ticks, overflow at > 40 000 km
    digitalWrite(PIN_ANA_LED1, wheel.right_tach & 0x1);
}

