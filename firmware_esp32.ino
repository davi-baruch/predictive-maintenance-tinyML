#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

const int IN1 = 18;
const int IN2 = 19;
const int ENA = 23;
const int PINO_BOTAO = 5;

const int VELOCIDADE_NORMAL = 200;
const int VELOCIDADE_REDUZIDA = 100;

int cenarioAtual = 0;

bool estadoAnteriorBotao = HIGH;
unsigned long ultimoDebounce = 0;
const unsigned long ATRASO_DEBOUNCE = 200;

void aplicarVelocidade(int alvo) {
  ledcWrite(ENA, 255); // kick-start
  delay(150);
  ledcWrite(ENA, alvo);
}

void aplicarCenario(int indice) {
  cenarioAtual = indice;
  switch (cenarioAtual) {
    case 0: aplicarVelocidade(VELOCIDADE_NORMAL); break;
    case 1: aplicarVelocidade(VELOCIDADE_NORMAL); break;
    case 2: aplicarVelocidade(VELOCIDADE_REDUZIDA); break;
    case 3: aplicarVelocidade(VELOCIDADE_NORMAL); break;
  }
}

void verificarBotao() {
  bool estadoAtual = digitalRead(PINO_BOTAO);
  if (estadoAtual == LOW && estadoAnteriorBotao == HIGH && (millis() - ultimoDebounce > ATRASO_DEBOUNCE)) {
    aplicarCenario((cenarioAtual + 1) % 4);
    ultimoDebounce = millis();
  }
  estadoAnteriorBotao = estadoAtual;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  delay(500);

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("Aviso: testConnection() falhou (MPU6500, WHO_AM_I=0x70). Prosseguindo.");
  }

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PINO_BOTAO, INPUT_PULLUP);
  ledcAttach(ENA, 5000, 8);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  aplicarVelocidade(VELOCIDADE_NORMAL);
}

void loop() {
  verificarBotao();

  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);
  float ax_g = ax / 16384.0;
  float ay_g = ay / 16384.0;
  float az_g = az / 16384.0;

  Serial.print(ax_g, 4); Serial.print(",");
  Serial.print(ay_g, 4); Serial.print(",");
  Serial.println(az_g, 4);

  delay(10); // ~100 amostras por segundo
}