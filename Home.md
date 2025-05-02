# Laboratory Report for Lab 6 of BAE305 Spring 2024 

# Lab 9 – The PID Feedback Controller

*By: Lauren Kargas and Natalie Cupples


# Introduction/Summary 

The goal of Lab 6- Moving with a Purpose is to learn how to understand and slightly change code given to you to reach a result. There are two parts to this Lab, one part focusing on using the Ultrasonic Sensor, then part 2 is advancing using your motors with the Ultrasonic Sensor. Part 1 was creating the circuit with the Ultrasonic Sensor, and using the code the Arduino IDE website provided. Then, we measured how accurate the readings are from the sensor to our real life readings with a ruler. Part 2 was creating a different circuit with the motors and code provided on Arduino IDE website, with this code given we had to adjust it to run our motors differently. The second part of Part 2 was connecting the motors and the Ultrasonic Sensor, making the motor turn off when it reached a specific distance. We learned the basics of coding and being able to start with declarations, then the setup, then the loop you want. Understanding this order and establishing our declarations as a string or integer was a big part of this lab. The outcome(s) are presented in the code we provide in this report in the Results section, showing how we learned to change inputs and outputs to control our motors by entering speed, as well as using the ultrasonic sensor to control the motor functions of starting and stopping.  

# Materials/Testing Equipment 

* A Computer running Arduino IDE and Chrome Browser

* SparkFun Inventor’s kit 

   • RedBoard 

   • Ultrasonic sensor 

   • Two motors 

   • Motor Driver 

   • Battery Pack 


![image](https://github.com/user-attachments/assets/b30a420f-abac-472e-b3e3-1d0926fb9ebc)

> Figure 1; Arduino IDE software on computer

![image](https://github.com/user-attachments/assets/63e056bf-2ae1-460f-bbff-4db061ddb43e)

> Figure 2; SparkFun Inventor’s kit 

# Assembly/Test Procedures

## Part 1- PID Use

1. In the Arduino IDE toolbox, install the PID_V2 library by Brett Beauregard.
2. Open and modify the robot sketch that was written in Lab 6.
- At the beginning of the code, add the line #include <PID_v2.h> to connect the newly added library
- Use type double to declare the set point, measurement, output, Kp, Ki, and Kd. Give the set point a value between 10 and 20 and the Kp a value between 1 and 5. The rest should be 0.
- Include the line myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT); to create the PID instance. 
- Include the lines myPID.SetTunings(Kp, Ki, Kd); and myPID.SetMode(AUTOMATIC); to initialize the PID.
- Include the line myPID.Compute(); in the loop function to run the PID after calculating the distance.
- Write the setpoint, measurement, and output values to the serial port to verify the operation.

* See our final code in Figure 3 in Results*

## Part 2- Keep Your Distance

1. Add a function to the code that tells the robot to move forward or backward depend ending on a measured distance.
- Use the function (map(variable, minValue, maxValue, newminValue, newmaxValue)) and assign the motor speed a value between -255 and 255.
- Tune the Kp, Ki, and Kd values until the robot is performing correctly. 

* See our final code in Figure 4 in Results*

## Part 3- Wall Follower

1. Modify the code so the robot maintains the same distance from the wall by moving forwards or backwards. This modification will change the PID controller and utilize the ultrasonic sensor. 
- Add a function that allows the left and right wheels move at different speeds. 
- Modify the map function using basic arithmetic to change the right and left speeds depending on the output of the PID. 
- Tune the PID controller like in step 2.1

* See our final code in Figure 5 in Results*

# Results 
### Part 1- PID Use

_Figure 3: Final code for Part 1 of the lab_

`*/
#include <SoftwareSerial.h>
#include <PID_v2.h>

int counter = 0;

SoftwareSerial mySerial(2, 3); // HC-05 Tx connected to Arduino #2 & HC-05 Rx to Arduino #3

const byte numChars = 16;       
char receivedChars[numChars];  // an array to store the received data
char tempChars[numChars];

char botDir[numChars] = {0};         // char type variable for the direction of the robot
int botSpeed = 0;           //stores the speed of the whole robot
boolean newData = false;

//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor

//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor

const int trigPin = 6;        //trigger pin for distance snesor
const int echoPin = 7;        //echo pin for distance sensor

String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
String motorSpeedStr;

int motorSpeed;               //speed integer for the motors
float duration, distance;     //duration and distance for the distance sensor

double MEAS = 0;
double OUT = 0;
double setpoint = 15;
double Kp = 2;
double Ki = 2;
double Kd = 1;

PID myPID(&MEAS, &OUT, &setpoint, Kp, Ki, Kd, DIRECT);


/********************************************************************************/
void setup()
{
  mySerial.begin(9600);       //Default Baud Rate for software serial communications

  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  
  //set the distance sensor trigger pin as output and the echo pin as input
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  myPID.SetTunings(Kp, Ki, Kd);
  myPID.SetMode(AUTOMATIC);

  Serial.begin(9600);           //begin serial communication with the computer
  //prompt the user to enter a command
  Serial.println("Enter a direction followed by speed.");
  Serial.println("f = forward, b = backward, r = turn right, l = turn left, s = stop");
  Serial.println("Example command: f 50 or s 0");
}

/********************************************************************************/
void loop()
{
  
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  delay(2);
  duration = pulseIn(echoPin, HIGH);
  distance = (duration*340/10000)/2; // Units are cm
  MEAS = distance;

  myPID.Compute();
    Serial.print(setpoint);
    Serial.print(",");
    Serial.print(MEAS);
    Serial.print(",");
    Serial.println(OUT);

  moveWithPID(OUT);

  counter = counter + 1;
  if (counter%200 == 0) 
  {
    mySerial.print("Distance: ");
    mySerial.println(distance);
    Serial.print("Distance: ");
    Serial.println(distance);
    delayMicroseconds(100);
  }

  if (Serial.available() > 0)                         //if the user has sent a command to the RedBoard
  {
    botDirection = Serial.readStringUntil(' ');       //read the characters in the command until you reach the first space
    motorSpeedStr = Serial.readStringUntil('\n');           //read the characters in the command until you reach the second space
    motorSpeed = motorSpeedStr.toInt();
    Serial.print(botDirection);
    Serial.print(" ");
    Serial.println(motorSpeedStr);
  }

  recvWithEndMarker();
  if (newData == true)
  {
    strcpy(tempChars, receivedChars);
    parseData();
    botDirection = botDir;
    motorSpeed = botSpeed;
    newData = false;
    Serial.println(botDirection);
    Serial.println(motorSpeed);
  }
}

/********************************************************************************/
void rightMotor(int motorSpeed)                       //function for driving the right motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(AIN1, HIGH);                         //set pin 1 to high
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(AIN1, LOW);                          //set pin 1 to low
    digitalWrite(AIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMA, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}

/********************************************************************************/
void leftMotor(int motorSpeed)                        //function for driving the left motor
{
  if (motorSpeed > 0)                                 //if the motor should drive forward (positive speed)
  {
    digitalWrite(BIN1, HIGH);                         //set pin 1 to high
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  else if (motorSpeed < 0)                            //if the motor should drive backward (negative speed)
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, HIGH);                         //set pin 2 to high
  }
  else                                                //if the motor should stop
  {
    digitalWrite(BIN1, LOW);                          //set pin 1 to low
    digitalWrite(BIN2, LOW);                          //set pin 2 to low
  }
  analogWrite(PWMB, abs(motorSpeed));                 //now that the motor direction is set, drive it at the entered speed
}

/********************************************************************************/
void recvWithEndMarker() {
/*Taken from https://forum.arduino.cc/t/serial-input-basics-updated/38200. Posted by Robin2*/
  
  static byte ndx = 0;
    char endMarker = '\n';
    char rc;
    while (mySerial.available() > 0 && newData == false){
      rc = mySerial.read();
      if (rc != endMarker) {
        receivedChars[ndx] = rc;
        ndx++;
        if (ndx >= numChars){
          ndx = numChars - 1;
        }
      }
      else {
        receivedChars[ndx] = '\0'; // terminate the string
        ndx = 0;
        newData = true;
      }
    }
}
/*****************************************************************************************/
void parseData() {      // split the data into its parts
/*Taken from https://forum.arduino.cc/t/serial-input-basics-updated/38200. Posted by Robin2*/
  
    char * strtokIndx; // this is used by strtok() as an index
    strtokIndx = strtok(tempChars," ");      // get the first part - the string
    strcpy(botDir, strtokIndx); // copy it to messageFromPC
 
    strtokIndx = strtok(NULL, " "); // this continues where the previous call left off
    //strcpy(botSpeed, strtokIndx); // Use this line for sending speed as text
    botSpeed = atoi(strtokIndx);     // Use this line for sending sepeed as an integer

}`

Part 2- Keep Your Distance

_Figure 4: The additions to the original code that setup Part 2 of this lab_

`void moveWithPID(double pidOutput)
{
  int motorSpeed = map(pidOutput, 0, 255, -255, 255);

    rightMotor(motorSpeed);
    leftMotor(motorSpeed);
  }`


Part 3- Wall Follower

_Figure 5: The additions to the original code that setup Part 3 of this lab_

`void moveWithPID(double pidOutput)
{
  int rightmotorSpeed = map(pidOutput, 0, 255, -100, 100);
  int leftmotorSpeed = map(pidOutput, 0, 255, -100, 100);

  if (setpoint > MEAS) {
    rightMotor(rightmotorSpeed);
    leftMotor(leftmotorSpeed - 10);
  }
  else if (setpoint < MEAS) {
    rightMotor(-rightmotorSpeed);
    leftMotor(-leftmotorSpeed + 10);
  }
  else {
    rightMotor(0);
    leftMotor(0);
  }
}`


* The sensor read 29.17 cm at 30 cm away.
* The sensor read 28.78 cm at 29 cm away.
* The sensor read 3.98 cm at 4 cm away.

### Part 2- Controlling Motor Speed
* The right and left motors moved in opposite directions, which was first noticed when testing f 60.

These results show that the Ultrasonic Sensor was not exactly right on its measurements, but got more accurate as we got closer to the Sensor. This is common when working with devices, because nothing is ever perfectly going to measure something, and different measuring devices. Also, the code that we had to change was a learning curve, but aided in our learning of how to declare and reference an integer versus a string. The motors were able to meet all of the requirements of the lab, but the motors spun opposite ways.

# Discussion 

### Part 1 Discussion Questions:

What is the resolution of this sensing system? 

We found that the resolution of the sensing system is 1/100 of a cm. This means that the sensor can read values up to two decimal places (e.g. 5.68 cm).

Try to move your obstacle by a millimeter and determine qualitatively how precise it is. 

After playing around with different materials and various distances, we determined that the ultrasonic sensor is very precise. When we placed an object at 30 cm, it read 29.17 cm, giving an error value of only 2.8%. We got similar results when placing the object at 29 cm (0.7% error) and 4 cm (0.5% error). 

### Part 2 Discussion Questions:

What is the minimum speed number for the motors to move forward?

The minimum speed for the motors to move forward is around 30 on the PWM scale. 

# Conclusion 

In summary, all parts of the lab were completed and recorded. In Part 1, we learned how to connect an ultrasonic sensor to a RedBoard and write a code to operate it. We ultimately determined that the resolution of the sensor is 1/100 cm and that the system is very precise. For Part 2 of the lab, we connected two different motors to the RedBoard (while keeping the ultrasonic sensor on), and wrote a code that can change the speed of both elements. We determined that that the minimum speed the motors could rotate is about 30 and the maximum is 255. In addition to the electrical components, ultrasonic sensor, and motor controlling we learned and troubleshooted the code to be able to rearrange and change many inputs components in the loop. Overall, we learned how to control various components from the SparkFun Inventors' Kit and how to edit and manipulate code to operate them. 

