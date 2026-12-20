const int IN1 = 18;
const int IN2 = 19;
const int ENA = 23;

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(ENA, HIGH); // habilita em nivel maximo fixo, sem PWM
}

void loop() {
  // nao faz nada, o motor deve ficar girando continuamente
}