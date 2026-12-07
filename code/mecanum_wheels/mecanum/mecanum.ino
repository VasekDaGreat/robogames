#include "SimpleMecanum.h"
// Include the header files

/*
            \                    /
   wheel1    \                  /    wheel4
   Left       \                /     Right


              /                \
   wheel2    /                  \    wheel3
   Right    /                    \   Left
 */

SimpleMecanum drive;

void setup(){
  drive.begin();
  drive.stop();
}


void loop(){

  // drive.move(SimpleMecanum::FrontLeft,0.1);
  // delay(2000);
  // drive.stop();
  // drive.move(SimpleMecanum::FrontRight,0.1);
  // delay(2000);
  // drive.stop();
  // drive.move(SimpleMecanum::RearLeft,0.1);
  // delay(2000);
  // drive.stop();
  // drive.move(SimpleMecanum::RearRight,0.1);
  // delay(2000);
  // drive.stop();


  drive.move(0.2,0,0);
  delay(2000);
  drive.move(-0.2,0,0);
  delay(2000);
  drive.move(0,0.2,0);
  delay(2000);
  drive.move(0,-0.2,0);
  delay(2000);
  drive.move(0,0,0.2);
  delay(2000);
  drive.move(0,0,-0.2);
  delay(2000);
  drive.stop();
  delay(2000);
}