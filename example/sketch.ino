// IBT-2 / BTS7960 custom chip test
// Drives one motor through a cycle and prints the current-sense readings.

const int RPWM = 5;    // forward PWM
const int LPWM = 6;    // reverse PWM
const int R_EN = 7;
const int L_EN = 8;
const int R_IS = A0;   // current sense, forward
const int L_IS = A1;   // current sense, reverse

void enable(bool on) {
  digitalWrite(R_EN, on);
  digitalWrite(L_EN, on);
}

// speed -255..255: positive = forward, negative = reverse
void drive(int speed) {
  enable(true);
  if (speed >= 0) {
    analogWrite(LPWM, 0);
    analogWrite(RPWM, speed);
  } else {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, -speed);
  }
}

void brake() {            // both low-side switches on
  enable(true);
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void coast() {            // both half-bridges off
  enable(false);
}

void report(const char *what) {
  delay(500);
  Serial.print(what);
  Serial.print("  R_IS ");
  Serial.print(analogRead(R_IS) * 5.0 / 1023, 2);
  Serial.print(" V  L_IS ");
  Serial.print(analogRead(L_IS) * 5.0 / 1023, 2);
  Serial.println(" V");
  delay(1500);
}

void setup() {
  Serial.begin(115200);
  const int outputs[] = { RPWM, LPWM, R_EN, L_EN };
  for (int p : outputs) pinMode(p, OUTPUT);
  Serial.println("IBT-2 test");
}

void loop() {
  drive(255);  report("forward 100%");
  drive(128);  report("forward  50%");
  brake();     report("brake        ");
  drive(-192); report("reverse  75%");
  coast();     report("coast        ");
  drive(-64);  report("reverse  25%");
}
