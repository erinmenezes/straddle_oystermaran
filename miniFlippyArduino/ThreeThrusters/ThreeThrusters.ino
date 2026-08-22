#include <Servo.h>

byte servoPin1 = 4;
Servo servo1;

byte servoPin2 = 5;
Servo servo2;

byte servoPin3 = 6;
Servo servo3;

int stop_pwm = 1500;
int max_pwm = 1700;
int min_pwm = 1300;

int pwm1 = 1500; 
int pwm2 = 1500; 
int pwm3 = 1500; 
int pwm_input = 1500;

char input[6];
int key;
int thr = 0;
bool new_value = false;
int old_pwm1 = 1500;
int old_pwm2 = 1500;
int old_pwm3 = 1500;

void setup() {

  servo1.attach(servoPin1);
  servo1.writeMicroseconds(stop_pwm);

  servo2.attach(servoPin2);
  servo2.writeMicroseconds(stop_pwm);

  servo3.attach(servoPin3);
  servo3.writeMicroseconds(stop_pwm);

  Serial.begin(9600); //initialize serial communication
  Serial.println("Starting Up ESCs...");
  delay(7000);
 
}

void loop() {

  key = Serial.read();
  
  int j = 0;
  while (key != 10 && key != -1) {
    input[j] = char(key);
    key = Serial.read();
    j++;
    new_value = true;
  }
 
  if (new_value) {
    pwm_input = 0;
    for (int i = 0; i < 4; i++) {
      pwm_input = pwm_input * 10 + (input[i] - '0');
    }
    checkPWM();
    thr = int(input[5]) - 48;
   
    Serial.print("PWM: ");
    Serial.println(pwm_input);
    Serial.print("THRUSTER: ");
    Serial.println(thr);

    new_value = false;

    if (thr == 1) {
      changeSpeeds(old_pwm1, pwm1, pwm_input, 1);
      old_pwm1 = pwm1;
      pwm1 = pwm_input;
    }

    else if (thr == 2) {
      changeSpeeds(old_pwm2, pwm2, pwm_input, 2);
      old_pwm2 = pwm2;
      pwm2 = pwm_input;
    }

    else if (thr == 3) {
      changeSpeeds(old_pwm3, pwm3, pwm_input, 3);
      old_pwm3 = pwm3;
      pwm3 = pwm_input;
    }

    else if (thr == 4) { //FLIP, 6th character in input = 4
      Serial.println("Flipping");
      changeSpeeds(old_pwm1, pwm1, 3000 - pwm1, 1);
      changeSpeeds(old_pwm2, pwm2, 3000 - pwm2, 2);
      changeSpeeds(old_pwm3, pwm3, 3000 - pwm3, 3);
      pwm1 = 3000 - pwm1;
      pwm2 = 3000 - pwm2;
      pwm3 = 3000 - pwm3;
    }

    else if (thr == 5) {
      Serial.println("Stopping Thrusters, they are still powered");
      changeSpeeds(old_pwm1, pwm1, stop_pwm, 1);
      changeSpeeds(old_pwm2, pwm2, stop_pwm, 2);
      changeSpeeds(old_pwm3, pwm3, stop_pwm, 3);
      pwm1 = stop_pwm;
      pwm2 = stop_pwm;
      pwm3 = stop_pwm;
    }
    
  }
  servo1.writeMicroseconds(pwm1);
  servo2.writeMicroseconds(pwm2);
  servo3.writeMicroseconds(pwm3);

  Serial.print(pwm1);
  Serial.print("  ");
  Serial.print(pwm2);
  Serial.print("  ");
  Serial.println(pwm3);
 
  thr = 0;
  key = 0;
  input[0] = '\0';
  delay(50);
}


//1425 1575 1440 --> sway

void changeSpeeds(int old_pwm, int pwm_current, int input_pwm, int thruster) {
  old_pwm = pwm_current;
  pwm_current = input_pwm;
  if (old_pwm < pwm_current) {
    for (int j = old_pwm; j < pwm_current; j = j + 10) {
      Serial.print("Speeding up Thruster ");
      Serial.print(thruster);
      Serial.print(" from ");
      Serial.print(j);
      Serial.print(" to ");
      Serial.println(pwm_current);
      if (thruster == 1) {
        servo1.writeMicroseconds(j);
      }
      else if (thruster == 2) {
        servo2.writeMicroseconds(j);
      }
      else if (thruster == 3) {
        servo3.writeMicroseconds(j);
      }
      delay(50);
    }
  }
  else if (old_pwm > pwm_current) {
    for (int j = old_pwm; j > pwm_current; j = j - 10) {
      Serial.print("Slowing down Thruster ");
      Serial.print(thruster);
      Serial.print(" from ");
      Serial.print(j);
      Serial.print(" to ");
      Serial.println(pwm_current);
      if (thruster == 1) {
        servo1.writeMicroseconds(j);
      }
      else if (thruster == 2) {
        servo2.writeMicroseconds(j);
      }
      else if (thruster == 3) {
        servo3.writeMicroseconds(j);
      }
      delay(50);
    }
  }
  else {
    if (thruster == 1) {
      servo1.writeMicroseconds(pwm_current);
    }
    else if (thruster == 2) {
      servo2.writeMicroseconds(pwm_current);
    }
    else if (thruster == 3) {
      servo3.writeMicroseconds(pwm_current);
    }
  }
}


void checkPWM() {
  if (pwm_input > max_pwm) {
    pwm_input = stop_pwm;
    Serial.println("PWM at max");
  }
  else if (pwm_input < min_pwm) {
    pwm_input = stop_pwm;
    Serial.println("PWM at min");
  }
}
