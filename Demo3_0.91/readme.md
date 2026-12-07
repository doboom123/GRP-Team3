The Demo3.Ino File contains all of our Arduino code. It contains a 4-state state machine we use to control our robot. 
The states are SEEK, ZEROING, DRIVING, TURNING;
Seeking uses incremental turning to search for an Aruco Marker until the Pi tells us we've found one. 
Zeroing zeros all of our position variables and reads from the camera to determine the next state.
Driving and Turning states set desired wheel positions based on our initial read during zeroing state.

The FinalDemoCV file contains all the code that runs on the PI. 
This file interfaces the Pi with the camera, measures distance from the camera and angle from center of the marker. 
The pi sends this information as 10 bytes over I2C to the Arduino. 
The first byte confirms communication on the Arduino side, the second tells us if we have seen an arrow and it's color.
The next four are the distance from the marker, and the next four are the angle from the marker.

