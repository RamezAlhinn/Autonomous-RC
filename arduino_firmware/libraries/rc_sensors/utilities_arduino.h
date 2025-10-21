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

///////////////////////////////////////////////////////////////////////////////
/// \file
///
/// \brief This header provides helper funtionality.
///
/// This header gathers all helper functions for arduino communication
/// like bytestuffing and crc calculation. This is wrapped in the BysteStuffing class
///
///////////////////////////////////////////////////////////////////////////////

#ifndef UTILITIES_ARDUINO_HPP
#define UTILITIES_ARDUINO_HPP

#include <stdlib.h>
#include "arduino_protocol.h"

///////////////////////////////////////////////////////////////////////////////
/// \brief A minimal std::vector interface implementation with fixed size. This
/// size is defined as MAX_VECTOR_BUFFER_SIZE in arduino_protocol.h
///
///////////////////////////////////////////////////////////////////////////////
template<typename T>
class vector
{
public:
    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Default constructor. At initialization its size is 0.
    /// This is a fixed size vector as it is used on the arduino.
    /// See arduino_protocol.h for MAX size
    ///
    //////////////////////////////////////////////////////////////////////////////////
    vector();

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Default destructor
    ///
    ///////////////////////////////////////////////////////////////////////////////
    ~vector();

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Pushes an element of the given type into the vector.
    /// Mostly uint8_t types are used as this needed for byte processing.
    /// If the vector is full, no element is pushed.
    ///
    /// \param T The elment which will be pushed back.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    void push_back(const T& element);

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Clears all data from the vector. So its size method returns 0.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    void clear();

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Returns the number of elements which are currently stored in the vector.
    /// If the vector is full MAX_VECTOR_BUFFER_SIZE is returned as documented in
    /// arduino_protocol.h
    ///
    ///////////////////////////////////////////////////////////////////////////////
    size_t size();

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Returns the root pointer of the vector. So it can be indexed like
    /// a C - array.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    T* data();

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Index operator overload to achieve indexing like a C - array.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    T& operator[](size_t index);

private:
	T _buffer[MAX_VECTOR_BUFFER_SIZE];
	size_t _size;
	size_t _tail;
};

template<typename T>
vector<T>::vector() : _size(MAX_VECTOR_BUFFER_SIZE), _tail(0){}

template<typename T>
vector<T>::~vector() {}

template<typename T>
void vector<T>::push_back(const T& element)
{
    if (_tail  == _size) return;
    _buffer[_tail++] = element;
}

template<typename T>
void vector<T>::clear()
{
    _tail = 0;
}

template<typename T>
size_t vector<T>::size()
{
    return _tail;
}

template<typename T>
T* vector<T>::data()
{
    return _buffer;
}

template<typename T>
T& vector<T>::operator[](size_t index)
{
    return _buffer[index];
}

///////////////////////////////////////////////////////////////////////////////
/// \brief A class to wrap some stuffing functions.
///
/// All methods are static, so they can be called without creating an object.
///
///////////////////////////////////////////////////////////////////////////////
class ByteStuffing
{
public:
    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Stuffs a frame with the specified Bytes as in arduino_protocol.h
    /// described.
    ///
    /// \param The source frame which shall be stuffed.
    ///
    /// \return Returns the stuffed frame.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    static vector<uint8_t> stuff_frame(vector<uint8_t>& frame);

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Stuffs a frame with the specified Bytes as in arduino_protocol.h
    /// described.
    ///
    /// \param frame The source frame which shall be destuffed.
    ///
    /// \return Returns the destuffed frame.
    ///
    ///////////////////////////////////////////////////////////////////////////////
    static vector<uint8_t> destuff_frame(vector<uint8_t>& frame);

    ///////////////////////////////////////////////////////////////////////////////
    /// \brief Stuffs a frame with the specified Bytes as in arduino_protocol.h
    /// described.
    ///
    /// \param data The uint8_t data pointer.
    /// \param The number of bytes.
    ///
    /// \return Returns a CRC16.
    ///////////////////////////////////////////////////////////////////////////////
    static uint16_t fletcher16(uint8_t const *data, uint8_t bytes);
};


///////////////////////////////////////////////////////////////////////////////
/// \brief A helper function to check whether a value is in a given range.
///
/// \param min The minimal value.
/// \param value The value to check.
/// \param max The maximal value.
///
/// \return Returns a bool whether the value is in the given range.
///////////////////////////////////////////////////////////////////////////////
bool is_between(int min, int value, int max);



///////////////////////////////////////////////////////////////////////////////
/// \brief A helper function to blink leds in a loop.
///
/// \param pin The pin which should be blinking (choose from the led pins)
/// \param milliseconds The cycle time. 100 means 100ms high then 100ms low.
///////////////////////////////////////////////////////////////////////////////
void blink(int pin, unsigned long milliseconds);

#endif
