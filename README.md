Line Follower Robot — ISIMM Competition

An autonomous line-following robot built for competition (ISIMM). It uses a 6-sensor IR array with a PID control loop for line tracking, combined with a flag-based state machine that sequences the robot through the different obstacles/segments of a specific competition track (turns, crossings, an inverted-color zone, and a final stop).

Features


6-channel IR sensor array with automatic threshold calibration (white surface, then black line)
PID line-tracking control (Kp, Kd) with configurable weight sets (penderations) for different turning behaviors
Multiple weighting profiles — normal, right-biased, soft-right, and left-biased — selectable at runtime via tabChoice to adapt cornering aggressiveness per track segment
Flag-based state machine (detectFlag) — advances through 8+ states as the robot detects specific track features (full black lines, junctions, three-sensor black patterns), each state triggering a scripted maneuver (stop, pivot, speed change, brief pause)
Inverted-sensor reading mode (readSensorsInverse) for a color-swapped section of the track
Motor speed compensation (motorCoeff) to correct for one motor running faster than the other
Push-button start with onboard LED status indicator during calibration and state transitions


Hardware

ComponentDescriptionMicrocontrollerArduino-compatible board (analog pins A0–A5, PWM pins 2, 3, 5, 10, 11, 13)Line sensors6x IR/reflectance sensors (analog, INPUT_PULLUP)Motor driver2x DC motors, H-bridge style (separate forward/backward PWM pin per motor)Push buttonTriggers the start of the runOnboard/status LEDIndicates calibration and state-transition events

Pinout

SignalPinRight Motor Forward10Right Motor Backward11Left Motor Forward3Left Motor Backward5LED13Button2Sensors (left → right)A0, A1, A2, A3, A4, A5


Note: LED_PIN and RightMotor1 are both defined as pin 13 in some builds — double-check your wiring matches the pin map above if you modify the code.



How It Works


Calibration — On boot, the robot reads all 6 sensors over white ground, then black ground (100 samples each, ~2s per phase), and computes a per-sensor threshold as the midpoint between the two averages.
Start — The robot waits for the button to be pressed, then performs a short initial nudge forward.
Main loop — Each cycle:

Reads all 6 sensors and converts them to binary (black/white) using the calibrated thresholds
Runs detectFlag() to check whether the current sensor pattern matches a trigger condition for the current state (flag)
If triggered, executes that state's scripted maneuver (stop, pivot, brief speed burst, LED blink) and advances to the next state
Runs the PID controller (RunPID) using the sensor-weight profile appropriate for the current state, driving the motors accordingly



State progression (flag 1 → 8) — Each state corresponds to a specific feature of the known track (e.g., a full black crossing line, a junction pattern, three consecutive black sensors) and applies a different weight table (tabChoice) and/or base speed to handle that segment correctly.
Inverted zone (state 8) — Uses readSensorsInverse() to correctly interpret a section of track where black/white sensor logic is reversed.
Finish — The state machine ends in an idle state (flag == 9) where the robot takes no further action.


Configuration

Key tunable parameters near the top of the file:

cppfloat motorCoeff = 1.09; // compensates for a faster motor
int speed = 150;

float Kp = 20;
float Kd = 0;

int penderations[6]         = {-3, -2, -1, 1, 2, 3};   // default weights
int penderationsRight[6]    = {-3, -2, -1, 3, 6, 9};   // right-biased turns
int penderationsRightmin[6] = {0, -2, -1, 1, 2, 3};    // soft right bias
int penderationsLeft[6]     = {-15, -10, -5, 1, 2, 3}; // left-biased turns

The detectFlag() state machine (trigger conditions, delays, and scripted motor commands per state) is the main place to retune when adapting the robot to a different track layout.

Usage


Flash code_line_follower_ISIMM.ino to the board via the Arduino IDE.
Open the Serial Monitor at 9600 baud to view calibration threshold output.
Place the robot on a white section of the track when calibration starts (LED on); it will then prompt for the black line after a pause.
Press the start button to begin the run.
The robot will follow the line and progress automatically through each competition segment, stopping at the final state.


Notes


Some variable/comment names are in French/Darija (e.g. penderations = weights, yokhrenj m samsa, yalka doura ysar), reflecting the original development context — these describe specific track features and turn maneuvers from the competition course.
The state machine's timing thresholds (millis() comparisons) and sensor-pattern triggers are tuned for a specific competition track and will need retuning for a different course.
Debug/legacy code is present (e.g. a commented-out case 7 block) and can be cleaned up if no longer needed.<img width="682" height="654" alt="download" src="https://github.com/user-attachments/assets/5f1708ba-97d7-429a-a238-8acfd3531c95" />
