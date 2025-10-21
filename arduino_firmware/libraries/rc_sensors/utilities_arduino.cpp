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

#include "utilities_arduino.h"
#include <Arduino.h>

uint16_t ByteStuffing::fletcher16(uint8_t const *data, uint8_t bytes)
{

    uint16_t sum1 = 0xff, sum2 = 0xff;

    while (bytes) {
        uint8_t tlen = bytes > 20 ? 20 : bytes;
        bytes -= tlen;
        do {
            sum2 += sum1 += *data++;
        } while (--tlen);
        sum1 = (sum1 & 0xff) + (sum1 >> 8);
        sum2 = (sum2 & 0xff) + (sum2 >> 8);
    }
    /* Second reduction step to reduce sums to 8 bits */
    sum1 = (sum1 & 0xff) + (sum1 >> 8);
    sum2 = (sum2 & 0xff) + (sum2 >> 8);
    return sum2 << 8 | sum1;
}

vector<uint8_t> ByteStuffing::stuff_frame(vector<uint8_t>& source)
{
    vector<uint8_t> destination;
    destination.push_back(START_BYTE);
    for (size_t i = 0; i < source.size(); i++){
        if (source[i] == START_BYTE || source[i] == END_BYTE || source[i] == ESCAPE_BYTE){
            destination.push_back(ESCAPE_BYTE);
            destination.push_back(source[i]);
        }else{
            destination.push_back(source[i]);
        }
    }
    destination.push_back(END_BYTE);

    return destination;
}

vector<uint8_t> ByteStuffing::destuff_frame(vector<uint8_t>& source)
{
    vector<uint8_t> destination;

    for(size_t i = 0; i < source.size(); i++){
        if(source[i] == END_BYTE) break;
        if (source[i] == START_BYTE || source[i] == ESCAPE_BYTE){
            destination.push_back(source[++i]);
        }else{
            destination.push_back(source[i]);
        }
    }
    return destination;
}

bool is_between(int min, int value, int max)
{
    return min < value && value < max;
}

void blink(int pin, unsigned long milliseconds)
{
	static unsigned long last = 0;
	static bool toggle = false;
	if(millis() - last > milliseconds)
	{
		if(toggle)
		{
			digitalWrite(pin, LOW);
			toggle = !toggle;
		}
		else
		{
			digitalWrite(pin, HIGH);
			toggle = !toggle;
		}

		last = millis();
	}
}
