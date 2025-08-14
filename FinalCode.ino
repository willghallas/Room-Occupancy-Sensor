#include <Wire.h>
#include <VL53L1X.h>
#include "WirelessCommunication.h"
#include "sharedVariable.h"
#include "Preferences.h"

#define window 3
#define range 170

VL53L1X sensor;

//Averaging Filter Vars

//Enter Zone (1)
int indEnter = 0; //averaging vars
int sumEnter = 0;
int readingsEnter[window] = {};

//Exit Zone (1)
int indExit = 0; //averaging vars
int sumExit = 0;
int readingsExit[window] = {};

int sensingRegion = 0;
volatile uint8_t peopleCount = 0;
volatile shared_uint32 x;

//Raw In-Range Detection Flags

bool detectedExit = false;
bool detectedEnter = false;

//Wheelchair Detecton Vars

bool wheelChairStepUp = false;  
bool wheelChairHead = false;
bool dualWheelChairDetected = false;
int lapCount = 0;

//Opposite Entry Vars

bool bothDetected;
bool oppositeEntry = false;

//Zone Tracking Flags

bool enterFlag;
bool enterFirst;
bool exitFlag;
bool exitFirst;

bool leaving;
bool entering;

void setup()
{
  Serial.begin(115200);
  while (!Serial) {}
  init_wifi_task();
  INIT_SHARED_VARIABLE(x, peopleCount);//init shared variable used to tranfer info to WiFi core

  Wire.begin();
  Wire.setClock(400000); // use 400 kHz I2C
  
  sensor.setTimeout(500);
  if (!sensor.init())
  {
    Serial.println("Failed to detect and initialize sensor!");
    while (1);
  }

  //Sensor Initialization 
  sensor.setDistanceMode(VL53L1X::Long);
  sensor.setMeasurementTimingBudget(20000);
  sensor.setROISize(12, 2); 

  sensor.startContinuous(20);

  //Initialize Zones with Data

  //Exit Zone (0)
  sensor.setROICenter(195); 
  for (int i = 0; i < window; i++) {
    readingsExit[i] = sensor.read() / 10;
    sumExit += readingsExit[i];
  }

  //Enter Zone (1)
  sensor.setROICenter(58);
  for (int i = 0; i < window; i++) {
    readingsEnter[i] = sensor.read() / 10;
    sumEnter += readingsEnter[i];
  }
}

//Used to update the shared variable
void update_button_count()
{
  //Minimized time spend holding semaphore
  LOCK_SHARED_VARIABLE(x);
  x.value = peopleCount;
  UNLOCK_SHARED_VARIABLE(x);   
}

void loop()
{
  //Alternate ROI with every zone switch
  if (sensingRegion == 0) { 
    sensor.setROICenter(195);
  } 
  else {
    sensor.setROICenter(58);
  }
  
  int distance = sensor.read() / 10; //sensor output in cm

  int filtered;  //store filtered sensor output in cm


  //Moving Average Filtering

  //Exit Zone (0)
  if(sensingRegion == 0) {
    sumExit = sumExit - readingsExit[indExit]; 
    readingsExit[indExit] = distance;
    sumExit = sumExit + distance;
    indExit = (indExit + 1) % window;
    filtered = sumExit / window;
  }
  //Enter Zone (1)
  else {
    sumEnter = sumEnter - readingsEnter[indEnter]; 
    readingsEnter[indEnter] = distance;
    sumEnter = sumEnter + distance;
    indEnter = (indEnter + 1) % window;
    filtered = sumEnter / window;
  }

  //Wheelchair Detection


  //Wheelchair Lap 
  if (filtered <= 170  && filtered >= 140) { 
    wheelChairStepUp = true;
    ++lapCount;
  }

  //Wheelchair Head
  if (filtered <= 130 && filtered >= 60 && wheelChairStepUp && lapCount >= 5) { 
    wheelChairHead = true;
    lapCount = 0;
  }

  //Wheelchair Pusher Head
  if (filtered <= 50 && filtered >= 5 && wheelChairHead) { 
    dualWheelChairDetected = true;
  }

  //Raise Flags if Sensor Data Falls in Range

  //Exit Zone Detection (0):
  if ((filtered < range) && !detectedExit && !sensingRegion) { 
    detectedExit = true;
  }
  else if ((filtered > (range + 5)) && detectedExit && !sensingRegion) {
    detectedExit = false;
  }

  //Enter Zone Detection (1):
  if ((filtered < range) && !detectedEnter && sensingRegion) { 
    detectedEnter = true;
  }
  else if ((filtered > (range + 5)) && detectedEnter && sensingRegion) {
    detectedEnter = false;
  }


  //Directional Sensing


  //Detected Entry Zone First
  if (detectedEnter && !detectedExit && !exitFirst && !enterFirst) { 
    enterFirst = true;
  }
  //Detected Exit Zone First
  else if (!detectedEnter && detectedExit && !enterFirst && !exitFirst) { 
    exitFirst = true;
  }

  
  //Zone Detection Flag Updating


  //Enter Zone 
  if (detectedEnter && !detectedExit) { 
    enterFlag = true;
  }
  //Exit Zone 
  else if (!detectedEnter && detectedExit) {  
    exitFlag = true;
  }
  //Neither Zone
  else if (!detectedEnter && !detectedExit) {  
    exitFlag = false;
    enterFlag = false;
    exitFirst = false;
    enterFirst = false;
    bothDetected = false;

    //WheelChair Flag Reset
    wheelChairStepUp = false;
    wheelChairHead = false;
  }
  //Both Zones
  else if (detectedEnter && detectedExit) {  
    enterFlag = true;
    exitFlag = true;
    bothDetected = true;
  }

  //Final Flag Raising for Half Entry Detection

  //Opposite Entry Detection
  if (!bothDetected && enterFlag && exitFlag) {
    oppositeEntry = true;
  }
  else if (enterFirst && !detectedEnter && detectedExit) {//raise entering flag if object started in enter zone and moves into leave zone
    entering = true;
  }
  else if (exitFirst && detectedEnter && !detectedExit) {//raise leaving flag if object started in exit zone and moves into enter zone
    leaving = true;
  }
  else if (enterFirst && detectedEnter && detectedExit && entering) {//lower entering flag if object returns to sensing area
    entering = false;
  }
  else if (exitFirst && detectedEnter && detectedExit && leaving) {//lower leaving flag if object returns to sensing area
    leaving = false;
  }
  
  //Increment or Decrement People Count

  //Opposite Entry
  if (oppositeEntry && !detectedExit && !detectedEnter) {
    oppositeEntry = false;
  }

  //Entry
  else if (entering && !detectedExit && !detectedEnter) { //only count as enter when no object is detected in the zone
    ++peopleCount;
    if (dualWheelChairDetected) {
      ++peopleCount;
      Serial.println("DUAL WHEELCHAIR ENTRY");
      dualWheelChairDetected = false;
    }
    Serial.println("Current Occupancy:");
    Serial.println(peopleCount);
    entering = false;
  }
  //Exit
  else if (leaving && !detectedExit && !detectedEnter) { //only count as exit when no object is detected in the zone
    if (peopleCount != 0) {
      peopleCount--;
      if (dualWheelChairDetected && peopleCount != 0) {
        --peopleCount;
        dualWheelChairDetected = false;
      }
    }
    Serial.println("Current Occupancy:");
    Serial.println(peopleCount);
    leaving = false;
  }
  //Wheelchair Detection Flag Lowering
  else if (!detectedEnter && !detectedExit ) {
    if (dualWheelChairDetected) {
      dualWheelChairDetected = false;
    }
    lapCount = 0;
  }

  //update the shared variable to be pushed to server
  update_button_count();
  if (sensor.timeoutOccurred()) { Serial.print(" TIMEOUT"); }

  //Change Sensing Zone
  if (sensingRegion == 0) { 
    sensingRegion = 1;
  }
  else {
    sensingRegion = 0;
  }
}
