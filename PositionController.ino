#include <util/atomic.h> 
#include <AFMotor.h>
// --- Encoder pins ---
#define ENCODER_A 21
#define ENCODER_B 20

// --- Encoder & gearbox parameters ---


// --- Encoder tracking variables ---
volatile long encoderCount = 0;
volatile int lastEncoded = 0;
volatile int posi = 0;

// --- Speed measurement variables ---
long lastCount = 0;
unsigned long lastTime = 0;

//PID Variables
int target = 3000;
long error = 0;
long preError = 0;
float eIntegral = 0;

AF_DCMotor motor(3);

void setup() {
  Serial.begin(115200);

  // Encoder pins
  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);
  pinMode(51, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A), updateEncoder, RISING);
  //motor.setSpeed(125);  // Set speed (0–255)
  motor.run(RELEASE);   // Motor off initially
}


void loop() {
  /*if(digitalRead(51) == 0)
  {
   motor.run(FORWARD);  
  }
  else
    motor.run(RELEASE);*/

  long actual = 0;   
  unsigned long now = micros(); 
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    actual = posi;
  }

  float kp = 7;
  float kd = 0.075;
  float ki = 0.055;
  
  float dT = (now - lastTime)/(1e6);
  lastTime = now;

  //error 
  target = 600*sin(now/1e6);
  error = target - actual;
  
  //Calculate integral
  eIntegral += error*dT;  
  eIntegral = constrain(eIntegral, -1000, 1000); 

  //Calculate derivative
  float dedt = (error - preError)/dT; 

  float u = kp*error + ki*eIntegral + kd*dedt;
  
  preError = error;
SetMotor(u);
     
  // Print for Serial Plotter
  Serial.print("Target:");
  Serial.print(target);
  Serial.print("\tActual:");
  Serial.println(actual);
}

void SetMotor(float u)
{
int uAbs = fabs(u);
  if(uAbs > 255)
     u = 255;
  if(u < 0)
    motor.run(BACKWARD);
  else if(u > 0)
    motor.run(FORWARD);
  else
    motor.run(RELEASE);
  motor.setSpeed(u);
}

// --- Interrupt routine for encoder ---
void updateEncoder() {
  int b = digitalRead(ENCODER_B); // Channel B

if(b > 0){
    posi++;
  }
  else{
    posi--;
  }
}
