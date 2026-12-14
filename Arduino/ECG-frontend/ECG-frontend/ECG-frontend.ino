#include <SPI.h>

// Broches
constexpr uint8_t PIN_CS   = 10; // CONVST/CS de l'ADS8665
constexpr uint8_t PIN_LED1 = 9;  // Voyant "trames OK"
constexpr uint8_t PIN_LED2 = 8;
constexpr uint8_t PIN_LED3 = 7;
constexpr uint8_t PIN_SW1  = 6;  // Plage + (amplitude plus grande)
constexpr uint8_t PIN_SW2  = 5;  // Plage - (amplitude plus petite)
constexpr uint8_t PIN_SW3  = 4;

// Registre et commande ADS8665 (écriture de l'octet LSB de RANGE_SEL_REG = 0x14)
constexpr uint8_t ADS_REG_RANGE_SEL = 0x14;
constexpr uint8_t ADS_CMD_WRITE_LSB = 0xD4; // 11010_10_0b

// Plages bipolaires uniquement (VREF interne = 4.096 V)
struct BipolarRange {
  uint8_t code;
  float   maxVolts;
};

constexpr BipolarRange BIPOLAR_RANGES[] = {
  { 0x04,  2.560f  }, // ±0.625 * VREF -> ±2.56 V
  { 0x03,  5.120f  }, // ±1.25  * VREF -> ±5.12 V
  { 0x02,  6.144f  }, // ±1.5   * VREF -> ±6.144 V
  { 0x01, 10.240f  }, // ±2.5   * VREF -> ±10.24 V
  { 0x00, 12.288f  }  // ±3.0   * VREF -> ±12.288 V (défaut au reset)
};
constexpr uint8_t NUM_RANGES = sizeof(BIPOLAR_RANGES) / sizeof(BIPOLAR_RANGES[0]);

SPISettings adsSpiSettings(4000000, MSBFIRST, SPI_MODE0);

int8_t currentRangeIdx = 4; // Démarre à ±12.288 V (code 0x00)
uint32_t pendingTxFrame = 0x00000000UL; // Commande 32 bits à envoyer au prochain front montant de CS
bool hasPendingCommand = false;

// Prépare une trame 32 bits d'écriture sur RANGE_SEL_REG (exécutée sur le front montant de CS)
uint32_t buildWriteRangeFrame(uint8_t rangeCode) {
  return ((uint32_t)ADS_CMD_WRITE_LSB << 24) |
         ((uint32_t)ADS_REG_RANGE_SEL << 16) |
         ((uint32_t)rangeCode);
}

// Exécute une trame SPI 32 bits : lit le résultat de la conversion précédente (D[31:20])
// et transmet txFrame (exécutée sur le front montant de CONVST/CS)
uint16_t transferFrameAndStartConv(uint32_t txFrame) {
  uint8_t rx0, rx1;

  SPI.beginTransaction(adsSpiSettings);
  digitalWrite(PIN_CS, LOW); // Début de trame, charge l'OSR et met RVS à 0

  rx0 = SPI.transfer((txFrame >> 24) & 0xFF); // D[31:24] : 8 bits de poids fort du résultat 12 bits
  rx1 = SPI.transfer((txFrame >> 16) & 0xFF); // D[23:16] : bits [7:4] = 4 bits de poids faible
  SPI.transfer((txFrame >> 8)  & 0xFF);       // D[15:8]
  SPI.transfer(txFrame & 0xFF);               // D[7:0]

  // Front montant de CONVST/CS : valide la commande SDI et démarre une nouvelle conversion
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();

  // Attente du temps de conversion maximal de l'ADS8665 (t_conv_max = 1000 ns)
  delayMicroseconds(2);

  return ((uint16_t)rx0 << 4) | (rx1 >> 4);
}

// Lit l'état d'un bouton actif à l'état bas (3.3V au repos, GND appuyé) avec anti-rebond simple
bool buttonPressedEdge(uint8_t pin, bool &lastState, unsigned long &lastDebounceMs) {
  constexpr unsigned long DEBOUNCE_MS = 80;
  bool reading = digitalRead(pin);
  unsigned long now = millis();

  if (reading != lastState && (now - lastDebounceMs) > DEBOUNCE_MS) {
    lastDebounceMs = now;
    lastState = reading;
    if (reading == LOW) {
      return true;
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_LED3, OUTPUT);
  digitalWrite(PIN_LED1, LOW);
  digitalWrite(PIN_LED2, LOW);
  digitalWrite(PIN_LED3, LOW);

  pinMode(PIN_SW1, INPUT);
  pinMode(PIN_SW2, INPUT);
  pinMode(PIN_SW3, INPUT);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin();

  // Temps d'établissement de la référence interne après mise sous tension (t_PWRUP = 20 ms)
  delay(25);

  // Amorçage : lance une première conversion pour que la trame suivante contienne un résultat valide
  transferFrameAndStartConv(0x00000000UL);
}

void loop() {
  static bool lastSw1 = HIGH;
  static bool lastSw2 = HIGH;
  static unsigned long debounceSw1 = 0;
  static unsigned long debounceSw2 = 0;
  static unsigned long lastPlotMs = 0;

  // 1. Gestion des boutons de changement de plage bipolaire
  bool rangeChanged = false;
  if (buttonPressedEdge(PIN_SW1, lastSw1, debounceSw1)) {
    if (currentRangeIdx < (int8_t)(NUM_RANGES - 1)) {
      currentRangeIdx++;
      rangeChanged = true;
    }
  }
  if (buttonPressedEdge(PIN_SW2, lastSw2, debounceSw2)) {
    if (currentRangeIdx > 0) {
      currentRangeIdx--;
      rangeChanged = true;
    }
  }

  if (rangeChanged) {
    pendingTxFrame = buildWriteRangeFrame(BIPOLAR_RANGES[currentRangeIdx].code);
    hasPendingCommand = true;
  }

  // 2. Lecture de la trame SPI et lancement de la conversion suivante
  uint32_t txToSend = hasPendingCommand ? pendingTxFrame : 0x00000000UL;
  uint16_t raw12 = transferFrameAndStartConv(txToSend);

  if (hasPendingCommand) {
    hasPendingCommand = false;
    pendingTxFrame = 0x00000000UL;
  }

  // 3. Vérification basique de validité de trame -> Led1
  // Code 12 bits dans [0..4095] et hors saturation franche aux deux extrêmes
  bool frameLooksValid = (raw12 > 0x0000) && (raw12 < 0x0FFF);
  digitalWrite(PIN_LED1, frameLooksValid ? HIGH : LOW);

  // 4. Conversion en volts (format binaire droit 12 bits : 0x800 = 0 V pour une plage bipolaire)
  float fullScaleMax = BIPOLAR_RANGES[currentRangeIdx].maxVolts;
  float voltage = (((float)raw12 - 2048.0f) / 2048.0f) * fullScaleMax;

  // 5. Envoi périodique vers le Serial Plotter (ex. toutes les 10 ms -> ~100 Hz)
  unsigned long now = millis();
  if (now - lastPlotMs >= 10) {
    lastPlotMs = now;
    Serial.println(voltage, 4);
  }
}
