/*
  main.cpp - Main projectfile to run OPAL FW on PJRC Teensy 4.x board

  Part of OpenGalvo - OPAL Firmware

  Copyright (c) 2020-2021 Daniel Olsson

  OPAL Firmware is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  OPAL Firmware is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with OPAL Firmware.  If not, see <http://www.gnu.org/licenses/>.
*/

#include "main.h"


// UART configuration
#define UART_BAUD_RATE    115200
#define UART_TIMEOUT      1000   // ms

static CircularBuffer<GCode, BUFFERSIZE> commandBuffer;
static CircularBuffer<String, BUFFERSIZE> FWDBuffer;

MotionMGR* motion;

XY2_100* galvo;

SerialCMDReader *serialReciever;

#ifdef LASER_IS_SYNRAD
//Synrad48Ctrl syn;
#endif
LaserController *laser;

void setupUART() {
  // Initialize hardware serial on pins 0 (RX) and 1 (TX)
  Serial2.begin(UART_BAUD_RATE);
  Serial2.setTimeout(UART_TIMEOUT);
  
  // Also keep USB serial for debugging (optional)
  Serial.begin(115200);
  Serial.println("OPAL UART firmware starting...");
}


void setup() {

    Serial.begin(115200);   // USB Serial for debugging
  Serial2.begin(115200);  // Hardware serial (pins 0,1) for FTDI
  
  // Wait for serial ports to initialize
  delay(1000);
  
  Serial.println("=== Teensy Serial2 Test Started ===");
  Serial.println("Teensy will send data every 2 seconds on Serial2");
  Serial.println("Connect FTDI and open terminal to see output");
  Serial2.println("=== Teensy Serial2 Output - Test Started ===");

  serialReciever = new SerialCMDReader(&commandBuffer);
  serialReciever->begin();

  // Init pins
  pinMode(LASER_SSR_OUT_PIN, OUTPUT);
  digitalWrite(LASER_SSR_OUT_PIN,0);

  pinMode(GALVO_SSR_OUT_PIN, OUTPUT);
  digitalWrite(GALVO_SSR_OUT_PIN,0);



  #ifdef LASER_IS_SYNRAD
  laser = new Synrad48Ctrl();
  #else
  //implement PWMLaser
  #endif
  laser->begin(LASER_PWM_OUT_PIN, LASER_SSR_OUT_PIN);
  //init Galvo Protocol
  galvo = new XY2_100();
  galvo->begin(); //TODO:ADD define "Galvo has SSR" for galvo PSU

  motion = new MotionMGR(&commandBuffer);
  motion->begin(galvo, laser);
  printWelcome();


  Serial2.print("G28\n");
}
char* nextFWDMSG[150];
void loop() {  
  // if(Serial2.available())
  // {
  //   ReadSerial2();
  // }
  
    if(!FWDBuffer.isEmpty())
    {
      String data = FWDBuffer.pop();
      Serial2.print(data);
      Serial2.print("\n");
    }
  
  serialReciever->handleSerial();
  motion->tic();

}

void setGalvoPosition(double x, double y)
{
  int tmp_x, tmp_y;
  if(AXIS_INVERSE_X)
    tmp_x = map(x, 0.0,X_MAX_POS_MM, 65535,0)+0.5;
  else
    tmp_x = map(x, 0.0,X_MAX_POS_MM, 0,65535)+0.5;

  if(AXIS_INVERSE_Y)
    tmp_y = map(y, 0.0,Y_MAX_POS_MM, 65535,0)+0.5;
  else
    tmp_y = map(y, 0.0,Y_MAX_POS_MM, 0,65535)+0.5;

  galvo->setPos(tmp_x, tmp_y);
}

void setLaserPower(double PWM)
{
  double tmp_PWMMin = LASER_MIN_PWM_PERCENT;
  double tmp_Max = LASER_MAX;
  int tmp_LaserRes = LASER_RESOLUTION;
  double pinVal = map(PWM,0.0,tmp_Max,tmp_PWMMin,(exp2(tmp_LaserRes))+0.0);
  laser->update((int)pinVal);
}

void setNextFWDMSG(char MSG[150])
{
  String str = String(MSG);
  FWDBuffer.unshift(str);
}

bool ReadSerial2()
{
  bool retval = false;
  if (Serial2.available()) {
    retval = true;
    static char worda[COMMAND_SIZE], *pSdata=worda;
    byte ch;

    ch = Serial2.read();
    //mcnt++;
    // -1 for null terminator space
    if ((pSdata - worda)>=COMMAND_SIZE-1) {
        pSdata--;
        Serial2.print("Serial2: BUFFER OVERRUN\n");
    }

    *pSdata++ = (char)ch;
    if (ch=='\n' || ((pSdata - worda)>=COMMAND_SIZE-3))// Command received and ready.
    {
      
      pSdata = worda;
      Serial2.print("\nECHO Serial2: ");Serial2.println(worda);
      xinit_process_string(worda);
    }
  }
  return retval;
}

/*
Used by Serial2 to clear input string array.
*/
void xinit_process_string(char instruction[])  {
  //init our command
  for (byte i=0; i<COMMAND_SIZE; i++)
    instruction[i] = 0;
  //mcnt = 0;
}