
/*
 * Modified by Adli Qanadilo
 *code was editted to match pin connections and was used to initially test lidar sensor and understand how it works. 
 *code from this file was used to initialize lidar sensor and read data in the nav and static mapping files
 *
 * RoboPeak RPLIDAR Arduino Example
 * This example shows the easy and common way to fetch data from an RPLIDAR
 * You may freely add your application code based on this template
 *
 * USAGE:
 * ---------------------------------
 * 1. Download this sketch code to your Arduino board
 * 2. Connect the RPLIDAR's serial port (RX/TX/GND) to your Arduino board (Pin 0 and Pin1)
 * 3. Connect the RPLIDAR's motor ctrl pin to the Arduino board pin 3 
 */
 
/* 
 * Copyright (c) 2014, RoboPeak 
 * All rights reserved.
 * RoboPeak.com
 *
 * Redistribution and use in source and binary forms, with or without modification, 
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, 
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, 
 *    this list of conditions and the following disclaimer in the documentation 
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY 
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES 
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT 
 * SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, 
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT 
 * OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) 
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR 
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, 
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
 
// This sketch code is based on the RPLIDAR driver library provided by RoboPeak
#include <RPLidar.h>


// You need to create an driver instance 
RPLidar lidar;

#define RPLIDAR_MOTOR 6 // The PWM pin for control the speed of RPLIDAR's motor.
                        // This pin should connected with the RPLIDAR's MOTOCTRL signal 
                   
bool inRange(float ang, float start, float end){

  if (start <= end) return (ang >= start && ang <= end );
  return ( ang >= start || ang<= end);

}   

#define highspeed 75
#define stopspeed 0
#define lowspeed 1

enum movementState {
  FORWARD,
  BACKWARD,
  STOPPED,
  TURNLEFT,
  TURNRIGHT
};

movementState state = STOPPED;


void setup() {
  // bind the RPLIDAR driver to the arduino hardware serial

  Serial.begin(115200);      // USB debug to Serial Monitor
  while(!Serial) { delay(10); }

  Serial1.begin(115200);     // LiDAR UART (A1M8 uses 115200)
  lidar.begin(Serial1);

  pinMode(RPLIDAR_MOTOR, OUTPUT);
  analogWrite(RPLIDAR_MOTOR, 0);

  Serial.println("Booted. Starting RPLIDAR...");

  // Set pin modes
  pinMode(2, OUTPUT); // left motor IN1
  pinMode(3, OUTPUT); // left motor IN2
  pinMode(4, OUTPUT); // right motor IN1
  pinMode(5, OUTPUT); // right motor IN2
  pinMode(7, OUTPUT); // left motor enable
  pinMode(8, OUTPUT); // right motor enable

  // Enable both motors
  digitalWrite(7, HIGH);
  digitalWrite(8, HIGH);

}

void loop() {
  if (IS_OK(lidar.waitPoint())) {
    float distance = lidar.getCurrentPoint().distance;
    float angle    = lidar.getCurrentPoint().angle;
    byte  quality  = lidar.getCurrentPoint().quality;

     //0 && inRange(angle, 270.0f, 90.0f)

    if (distance < 500 && (angle > 358.0f || angle < 2.0f))
    {
      //state = STOPPED;

    }
    else if (distance > 700 && (angle > 358.0f || angle < 2.0f))
    {
      //state = FORWARD
    }
      Serial.print("angle=");
      Serial.print(angle, 2);
      Serial.print(" dist_mm=");
      Serial.print(distance, 0);
      Serial.print(" quality=");
      Serial.println(quality);
    }
   else {
    Serial.println("waitPoint failed -> trying reconnect/startScan");

    analogWrite(RPLIDAR_MOTOR, 0);

    rplidar_response_device_info_t info;
    if (IS_OK(lidar.getDeviceInfo(info, 100))) {
      Serial.println("RPLIDAR detected. startScan + motor on");
      lidar.startScan();
      analogWrite(RPLIDAR_MOTOR, 255);
      delay(1000);
    } else {
      Serial.println("No device info yet...");
      delay(200);
    }
  }


  switch (state) {
      case FORWARD:
        analogWrite(2, lowspeed); // flipped these
        analogWrite(3, highspeed);
        analogWrite(4, highspeed);
        analogWrite(5, lowspeed);

        break;
      case BACKWARD:
        analogWrite(2, highspeed);
        analogWrite(3, lowspeed);
        analogWrite(4, lowspeed);
        analogWrite(5, highspeed);
        break;
      case STOPPED:
        analogWrite(2, stopspeed);
        analogWrite(3, stopspeed);
        analogWrite(4, stopspeed);
        analogWrite(5, stopspeed);
        break;
      case TURNLEFT:
        analogWrite(2, lowspeed);
        analogWrite(3, highspeed);
        analogWrite(4, lowspeed);
        analogWrite(5, highspeed);
        break;
      case TURNRIGHT:
        analogWrite(2, highspeed);
        analogWrite(3, lowspeed);
        analogWrite(4, highspeed);
        analogWrite(5, lowspeed);
        break;
      default:
        state = STOPPED;
        break;
    }

}

