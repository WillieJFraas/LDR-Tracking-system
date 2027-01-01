#include <Servo.h>

//============================================================
// SERVO SETUP
//============================================================

Servo leftWingServo;
Servo rightWingServo;
Servo rudderServo;

const int leftWingPin  = 9;
const int rightWingPin = 10;
const int rudderPin    = 11;


// Neutral servo positions
const int leftWingCenter  = 90;
const int rightWingCenter = 90;
const int rudderCenter    = 90;


// Maximum allowed servo deflection from centre
const int wingMaxDeflection   = 45;
const int rudderMaxDeflection = 45;


// Allows individual servo directions to be reversed without changing the rest of the code****Change +1 to -1 if a servo moves backward************

const int leftWingDirection  = 1;
const int rightWingDirection = -1;
const int rudderDirection    = 1;


//============================================================
// MULTIPLEXER****************
//============================================================

// Multiplexer selector pins

const int muxS0 = 2;
const int muxS1 = 3;
const int muxS2 = 4;

// All 8 LDRs are read through one analog input

const int muxSignal = A0;


//============================================================
// LDR DEFINITIONS
//============================================================

const int TOP          = 0;
const int TOP_RIGHT    = 1;
const int RIGHT        = 2;
const int BOTTOM_RIGHT = 3;
const int BOTTOM       = 4;
const int BOTTOM_LEFT  = 5;
const int LEFT         = 6;
const int TOP_LEFT     = 7;


// Raw ADC readings

int ldrRaw[8];


// Ambient-light baseline for each LDR

int baseline[8];


// 0.0 = no target light above ambient & 1.0 = full calibrated illumination

float intensity[8];


//============================================================
// INDIVIDUAL LDR CALIBRATION
//============================================================

// Maximum increase above baseline for each LDR. Theses should be measured independently for each sensor in the lab. *************

float fullLightDifference[8] = {

  900.0,   // TOP
  900.0,   // TOP RIGHT
  900.0,   // RIGHT
  900.0,   // BOTTOM RIGHT
  900.0,   // BOTTOM
  900.0,   // BOTTOM LEFT
  900.0,   // LEFT
  900.0    // TOP LEFT
};


// Minimum intensity that counts as a detected target-light signal. 5%

const float detectionThreshold = 0.05;


// Ignore very small X/Y guidance values. 5%

const float deadZone = 0.05;


// Brighter light produces a HIGHER analog reading set to be always true (oposite of what was done in dino lab).

const bool lightIncreasesReading = true;


//============================================================
// TRACKING VARIABLES
//============================================================

float xInformation = 0.0;
float yInformation = 0.0;

float xPercent = 0.0;
float yPercent = 0.0;


// Servo command values
//
// Only one of left/right should be non-zero.
//
// Only one of up/down should be non-zero.

float leftCommand  = 0.0;
float rightCommand = 0.0;

float upCommand   = 0.0;
float downCommand = 0.0;


int activeLDRs = 0;


// Used to distinguish: "light is now inside the centre gap" from "light was never detected at all"

bool targetPreviouslyDetected = false;

bool targetCentered = false;

//============================================================
// SETUP---------------------------------------------------------------------------------------
//============================================================

void setup() {

  Serial.begin(9600);


  // Multiplexer pins

  pinMode(muxS0, OUTPUT);
  pinMode(muxS1, OUTPUT);
  pinMode(muxS2, OUTPUT);


  // Attached servos

  leftWingServo.attach(leftWingPin);
  rightWingServo.attach(rightWingPin);
  rudderServo.attach(rudderPin);


  // Start all control surfaces at neutral

  centerControls();

  // This records the normal ambient light seen by each LDR before tracking begins.

  calibrateAmbientLight();


  Serial.println("Tracking system ready");
}


//============================================================
// MAIN LOOP-----------------------------------------------------------------------------------
//============================================================

void loop() {

  // Read all eight LDRs

  readLDRs();

  // Print Raw LDRs

  printRawLDRs();

  // Remove ambient light and convert each reading into a normalized value from 0.0 to 1.0

  calculateIntensities();

  // Determine how many LDRs currently see the target

  countActiveLDRs();

  // Convert the LDR intensities into X and Y guidance

  calculateGuidance();

  // Convert X/Y guidance into directional servo commands

  calculateServoCommands();

  // Apply commands to the three control surfaces

  controlRudder(leftCommand, rightCommand);

  controlLeftWing(upCommand, downCommand);

  controlRightWing(upCommand, downCommand);


  printTrackingData();


  delay(2000);
}


//============================================================
// READ ONE CHANNEL OF THE MULTIPLEXER
//============================================================

int readMux(int channel) {

  digitalWrite(muxS0, bitRead(channel, 0));
  digitalWrite(muxS1, bitRead(channel, 1));
  digitalWrite(muxS2, bitRead(channel, 2));

  delayMicroseconds(20);

  return analogRead(muxSignal);
}


//============================================================
// READ ALL 8 LDRS
//============================================================

// Takes the snapshot of all 8 LDR

void readLDRs() {

  for(int i = 0; i < 8; i++) {

    ldrRaw[i] = readMux(i);
  }
  
}

//============================================================
// Raw LDR Print
//============================================================

void printRawLDRs() {

    Serial.print("Raw LDRs: ");

    for(int i = 0; i < 8; i++) {

        Serial.print(ldrRaw[i]);
        Serial.print(" ");
    }

    Serial.println();
}

//============================================================
// AMBIENT-LIGHT BASELINE CALIBRATION
//============================================================

void calibrateAmbientLight() {

  Serial.println();
  Serial.println("Keep tracking light OFF");
  Serial.println("Measuring ambient-light baseline...");

  delay(2000);


  // Measure each LDR independently

  for(int sensor = 0; sensor < 8; sensor++) {

    long total = 0;


    // Average 100 readings to get a stable baseline

    for(int sample = 0; sample < 100; sample++) {

      total += readMux(sensor);

      delay(5);
    }


    baseline[sensor] = total / 100;
  }


  Serial.println("Ambient calibration complete");


  // Print baseline values

  Serial.print("Baselines: ");

  for(int i = 0; i < 8; i++) {

    Serial.print(baseline[i]);

    Serial.print(" ");
  }

  Serial.println();
  Serial.println();
}


//============================================================
// CONVERT RAW LDR VALUES INTO NORMALIZED INTENSITIES
//============================================================

void calculateIntensities() {

  for(int i = 0; i < 8; i++) {

    float difference;


    //--------------------------------------------------------
    // Remove the ambient-light baseline
    //--------------------------------------------------------

    if(lightIncreasesReading) {

      difference = ldrRaw[i] - baseline[i];
    }

    else {

      difference = baseline[i] - ldrRaw[i];
    }


    //--------------------------------------------------------
    // Any reading below the ambient baseline is treated as zero target-light intensity.
    //--------------------------------------------------------

    if(difference < 0) {

      difference = 0;
    }


    //--------------------------------------------------------
    // Normalize each LDR independently. This converts the target-light contribution into approximately 0.0 - 1.0.
    //--------------------------------------------------------

    intensity[i] = difference / fullLightDifference[i];

    //--------------------------------------------------------
    // Keep the normalized value inside the expected range.
    //--------------------------------------------------------

    if(intensity[i] > 1.0) {

      intensity[i] = 1.0;
    }


    if(intensity[i] < 0.0) {

      intensity[i] = 0.0;
    }
  }
}


//============================================================
// COUNT ACTIVE LDRS
//============================================================

void countActiveLDRs() {

  activeLDRs = 0;


  for(int i = 0; i < 8; i++) {

    if(intensity[i] >= detectionThreshold) {

      activeLDRs++;
    }
  }


  //----------------------------------------------------------
  // Once the target has been seen at least once, remember that tracking has begun.
  //----------------------------------------------------------

  if(activeLDRs > 0) {

    targetPreviouslyDetected = true;
  }
}


//============================================================
// CALCULATE X AND Y GUIDANCE INFORMATION
//============================================================

void calculateGuidance() {

  //----------------------------------------------------------
  // X GUIDANCE
  //
  // RIGHT sensors give positive X information.
  //
  // LEFT sensors give negative X information.
  //
  // Corner sensors contribute to BOTH axes.
  //----------------------------------------------------------

  xInformation =

      intensity[TOP_RIGHT] + intensity[RIGHT] + intensity[BOTTOM_RIGHT] - intensity[TOP_LEFT] - intensity[LEFT] - intensity[BOTTOM_LEFT];

  //----------------------------------------------------------
  // Y GUIDANCE TOP sensors give positive Y information. BOTTOM sensors give negative Y information.
  //----------------------------------------------------------

  yInformation =

      intensity[TOP_LEFT] + intensity[TOP] + intensity[TOP_RIGHT] - intensity[BOTTOM_LEFT] - intensity[BOTTOM] - intensity[BOTTOM_RIGHT];

  //----------------------------------------------------------
  // Under our intended geometry, approximately two full directional components can contribute along one axis. 
  // Dividing by 2 converts the directional information into approximately -1.0 to +1.0.
  //----------------------------------------------------------

  xInformation = xInformation / 2.0;

  yInformation = yInformation / 2.0;


  //----------------------------------------------------------
  // Prevent values outside the allowed command range.
  //----------------------------------------------------------

  xInformation = constrain(xInformation, -1.0, 1.0);

  yInformation = constrain(yInformation, -1.0, 1.0);


  //----------------------------------------------------------
  // SOFTWARE DEAD ZONE:Tiny differences between LDRs should not cause unnecessary servo movement.
  //----------------------------------------------------------

  if(abs(xInformation) < deadZone) {

    xInformation = 0.0;
  }


  if(abs(yInformation) < deadZone) {

    yInformation = 0.0;
  }


  //----------------------------------------------------------
  // PHYSICAL CENTRE-GAP LOGIC:If the light was previously detected but now none of the LDRs see it, assume the light has entered the empty centre gap.
  //----------------------------------------------------------

  if(activeLDRs == 0 && targetPreviouslyDetected) {

    targetCentered = true;

    xInformation = 0.0;

    yInformation = 0.0;
  }

  else {

    targetCentered = false;
  }


  //----------------------------------------------------------
  // LIMIT:The design allows no more than three LDRs to be illuminated at one time.(lets us know if we need to fix light source)
  //----------------------------------------------------------

  if(activeLDRs > 3) {

    Serial.println("WARNING: More than 3 LDRs illuminated");
  }
}


//============================================================
// CONVERT X/Y GUIDANCE INTO SERVO COMMANDS
//============================================================

void calculateServoCommands() {

  // Reset commands every loop

  leftCommand  = 0.0;
  rightCommand = 0.0;

  upCommand   = 0.0;
  downCommand = 0.0;


  //----------------------------------------------------------
  // HORIZONTAL GUIDANCE
  //----------------------------------------------------------

  if(xInformation > 0) {

    rightCommand = xInformation;
  }

  else if(xInformation < 0) {

    leftCommand = -xInformation;
  }


  //----------------------------------------------------------
  // VERTICAL GUIDANCE
  //----------------------------------------------------------

  if(yInformation > 0) {

    upCommand = yInformation;
  }

  else if(yInformation < 0) {

    downCommand = -yInformation;
  }


  //----------------------------------------------------------
  // If the target is centred in the physical gap, command all control surfaces back to neutral.
  //----------------------------------------------------------

  if(targetCentered) {

    leftCommand  = 0.0;
    rightCommand = 0.0;

    upCommand   = 0.0;
    downCommand = 0.0;
  }


  //----------------------------------------------------------
  // Percentages used only for displaying feedback
  //----------------------------------------------------------

  xPercent = abs(xInformation) * 100.0;

  yPercent = abs(yInformation) * 100.0;
}


//============================================================
// RUDDER CONTROL
//============================================================

void controlRudder(float leftInput, float rightInput) {


  float command = rightInput - leftInput;


  int rudderAngle = rudderCenter + rudderDirection * command * rudderMaxDeflection;

  rudderAngle = constrain(rudderAngle, rudderCenter - rudderMaxDeflection, rudderCenter + rudderMaxDeflection);

  rudderServo.write(rudderAngle);
}


//============================================================
// LEFT WING CONTROL
//============================================================

void controlLeftWing(float upInput, float downInput) {

  float command = upInput - downInput;


  int wingAngle = leftWingCenter + leftWingDirection * command * wingMaxDeflection;

  wingAngle = constrain(wingAngle, leftWingCenter - wingMaxDeflection, leftWingCenter + wingMaxDeflection);

  leftWingServo.write(wingAngle);
}


//============================================================
// RIGHT WING CONTROL
//============================================================

void controlRightWing(float upInput, float downInput) {

  float command = upInput - downInput;


  int wingAngle = rightWingCenter + rightWingDirection * command * wingMaxDeflection;

  wingAngle = constrain(wingAngle, rightWingCenter - wingMaxDeflection, rightWingCenter + wingMaxDeflection);


  rightWingServo.write(wingAngle);
}


//============================================================
// CENTER ALL CONTROL SURFACES
//============================================================

void centerControls() {

  leftWingServo.write(leftWingCenter);

  rightWingServo.write(rightWingCenter);

  rudderServo.write(rudderCenter);
}


//============================================================
// SERIAL MONITOR OUTPUT
//============================================================

void printTrackingData() {

  //----------------------------------------------------------
  // Print LDR intensities
  //----------------------------------------------------------

  Serial.print("LDRs: ");


  for(int i = 0; i < 8; i++) {

    Serial.print(intensity[i], 2);

    Serial.print(" ");
  }


  //----------------------------------------------------------
  // Print number of detected sensors
  //----------------------------------------------------------

  Serial.print("| Active: ");

  Serial.print(activeLDRs);


  //----------------------------------------------------------
  // Print horizontal guidance
  //----------------------------------------------------------

  Serial.print(" | X: ");

  Serial.print(xInformation, 2);

  Serial.print(" (");

  Serial.print(xPercent, 0);

  Serial.print("%)");


  //----------------------------------------------------------
  // Print vertical guidance
  //----------------------------------------------------------

  Serial.print(" | Y: ");

  Serial.print(yInformation, 2);

  Serial.print(" (");

  Serial.print(yPercent, 0);

  Serial.print("%)");


  //----------------------------------------------------------
  // Print centre-gap state
  //----------------------------------------------------------

  Serial.print(" | Centered: ");

  Serial.println(targetCentered);
}
