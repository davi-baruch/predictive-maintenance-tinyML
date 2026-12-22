#include <Wire.h>
#include <MPU6050.h>
#include <predictive-maintenance-tinyML_inferencing.h>

MPU6050 mpu;

// Pinagem
const int PINO_LED = 4;
const int IN1 = 18;
const int IN2 = 19;
const int ENA = 23;
const int PINO_BOTAO = 5;

// Velocidades usadas no treino
const int VELOCIDADE_NORMAL = 200;
const int VELOCIDADE_REDUZIDA = 100;

// Cenario fisico (o botao muda a velocidade do motor)
int cenarioAtual = 0; // 0=normal 1=desbalanceamento 2=lentidao 3=travado
bool estadoAnteriorBotao = HIGH;
unsigned long ultimoDebounce = 0;
const unsigned long ATRASO_DEBOUNCE = 200;

// Janela de dados: 91 amostras x 3 eixos (accX, accY, accZ)
static float features[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
const uint32_t INTERVALO_US = (uint32_t)(EI_CLASSIFIER_INTERVAL_MS * 1000.0f);

// Votacao por maioria das ultimas janelas
const int N_VOTOS = 5;
int historico[N_VOTOS];
int nHistorico = 0;
int posHistorico = 0;

const char* rotulos[EI_CLASSIFIER_LABEL_COUNT];

// 0 = LED apagado (normal), 1 = LED pisca (desbalanceamento), 2 = LED aceso (lentidao ou travado)
int modoLed = 0;

void aplicarVelocidade(int alvo) {
  ledcWrite(ENA, 255); // kick-start para vencer a inercia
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
  Serial.print(">> Cenario fisico alterado para: ");
  Serial.println(cenarioAtual);
}

// Retorna true se o cenario mudou (o delay do kick-start estraga o tempo da janela)
bool verificarBotao() {
  bool estadoAtual = digitalRead(PINO_BOTAO);
  bool mudou = false;
  if (estadoAtual == LOW && estadoAnteriorBotao == HIGH && (millis() - ultimoDebounce > ATRASO_DEBOUNCE)) {
    aplicarCenario((cenarioAtual + 1) % 4);
    ultimoDebounce = millis();
    mudou = true;
  }
  estadoAnteriorBotao = estadoAtual;
  return mudou;
}

void atualizarLed(size_t amostra) {
  if (modoLed == 0) {
    digitalWrite(PINO_LED, LOW);
  } else if (modoLed == 1) {
    digitalWrite(PINO_LED, (amostra / 12) % 2); // pisca rapido durante a janela
  } else {
    digitalWrite(PINO_LED, HIGH);
  }
}

// Preenche 'features' com 1 segundo de dados, no mesmo formato do treino:
// valores em g (raw / 16384), ordem accX, accY, accZ, ~91 Hz.
bool coletarJanela() {
  bool valida = true;
  uint32_t proximo = micros();

  for (size_t i = 0; i < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {
    while ((int32_t)(micros() - proximo) < 0) { } // espera o instante da proxima amostra
    proximo += INTERVALO_US;

    int16_t ax, ay, az;
    mpu.getAcceleration(&ax, &ay, &az);
    features[i * 3 + 0] = ax / 16384.0f;
    features[i * 3 + 1] = ay / 16384.0f;
    features[i * 3 + 2] = az / 16384.0f;

    atualizarLed(i);

    if (verificarBotao()) {
      valida = false;
      proximo = micros(); // evita "correr atras" do tempo perdido no kick-start
    }
  }
  return valida;
}

int votarMaioria() {
  int votos[EI_CLASSIFIER_LABEL_COUNT] = {0};
  for (int k = 0; k < nHistorico; k++) {
    votos[historico[k]]++;
  }
  int melhor = 0;
  for (int c = 1; c < EI_CLASSIFIER_LABEL_COUNT; c++) {
    if (votos[c] > votos[melhor]) melhor = c;
  }
  return melhor;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  delay(500);

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("Aviso: testConnection() falhou (possivel MPU6500). Prosseguindo.");
  }

  pinMode(PINO_LED, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PINO_BOTAO, INPUT_PULLUP);
  ledcAttach(ENA, 5000, 8);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  aplicarVelocidade(VELOCIDADE_NORMAL);

  Serial.println("=== Inferencia - Manutencao Preditiva ===");
  Serial.printf("Janela: %d amostras x %d eixos, intervalo %.3f ms\n",
                EI_CLASSIFIER_RAW_SAMPLE_COUNT,
                EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME,
                EI_CLASSIFIER_INTERVAL_MS);
  Serial.println("Botao no GPIO5 troca a velocidade do motor (normal/reduzida).");
}

void loop() {
  bool valida = coletarJanela();

  if (!valida) {
    nHistorico = 0;
    posHistorico = 0;
    Serial.println(">> Janela descartada (troca de cenario)");
    return;
  }

  signal_t signal;
  int err = numpy::signal_from_buffer(features, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal);
  if (err != 0) {
    Serial.printf("Erro em signal_from_buffer: %d\n", err);
    return;
  }

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);
  if (res != EI_IMPULSE_OK) {
    Serial.printf("Erro em run_classifier: %d\n", (int)res);
    return;
  }

  // Classe mais provavel desta janela
  int melhor = 0;
  for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
    rotulos[ix] = result.classification[ix].label;
    if (result.classification[ix].value > result.classification[melhor].value) {
      melhor = (int)ix;
    }
  }

  // Atualiza o historico e decide por maioria
  historico[posHistorico] = melhor;
  posHistorico = (posHistorico + 1) % N_VOTOS;
  if (nHistorico < N_VOTOS) nHistorico++;
  int decisao = votarMaioria();

  if (strcmp(rotulos[decisao], "normal") == 0) {
    modoLed = 0;
  } else if (strcmp(rotulos[decisao], "desbalanceamento") == 0) {
    modoLed = 1;
  } else {
    modoLed = 2;
  }

  // Probabilidades de cada classe nesta janela
  for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
    Serial.printf("%s: %.2f  ", result.classification[ix].label, result.classification[ix].value);
  }
  Serial.println();
  Serial.printf("Janela: %s | Decisao (maioria de %d): %s\n", rotulos[melhor], nHistorico, rotulos[decisao]);
}
