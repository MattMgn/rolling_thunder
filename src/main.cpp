#include <Arduino.h>

/* ===== CONFIGURATION DES PINS ===== */
// BTS7960
#define RPWM_PIN       5
#define LPWM_PIN       6
#define REN_PIN        7
#define LEN_PIN        8

// FINS DE COURSE
#define LIMIT_MIN_PIN  9    // Bloque le sens ARRIERE
#define LIMIT_MAX_PIN  10   // Bloque le sens AVANT
// fil gris pas utilisé
// fil noir sur Ground
// fil bleu sur PIN

// RX480E-4WQB                                                                             
#define RX_CH1_PIN     14   // Commande AVANT
#define RX_CH2_PIN     13   // Commande ARRIERE
#define RX_CH3_PIN     12   // STOP (bouton)
#define RX_CH4_PIN     11   // STOP (bouton)
#define RX_VT_PIN      15   // Valid Transmission

// PONT DIVISEUR
#define VOLTAGE_PIN    4

// ENCODEUR
#define ENC_A_PIN      2
#define ENC_B_PIN      3

/* ===== PARAMETRES MOTEUR & LOGIQUE ===== */
//#define SAFETY_LIMITS_ENABLED  // Commenter pour désactiver les fins de course
#define PWM_FREQ       20000 // 20kHz
#define PWM_RES        10    // 10 bits (0-1023)

// Vitesses (sur 1023)
const int SPEED_STEPS[] = {0, 200, 225, 250, 300}; 
//const int SPEED_STEPS[] = {0, 400, 700, 1023}; 
int currentSpeedIndex = 0; // -3 à +3

// Rampe d'accélération
#define RAMP_DELAY     10    // ms
#define RAMP_STEP      20    // pas PWM

int targetPwm = 0;
int currentPwm = 0;

/* ===== VARIABLES GLOBALES ===== */
volatile long encoderCount = 0;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 200; 

bool lastCh1State = LOW;
bool lastCh2State = LOW;
bool lastCh3State = LOW;
bool lastCh4State = LOW;

/* ===== INTERRUPTION ENCODEUR ===== */
void IRAM_ATTR readEncoder() {
  int b = digitalRead(ENC_B_PIN);
  if (digitalRead(ENC_A_PIN) == b) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}


// float lireAmperes() {
//   int rawValue = analogRead(IS_PIN); // 0 à 4095
//   float voltage = (rawValue / 4095.0) * 3.3; // Convertir en Volts
  
//   // Formule inverse : I_moteur = (Voltage / R_Sense) * 8500
//   // Avec R_Sense = 1000 ohm :
//   float current = (voltage / 1000.0) * 8500.0;
  
//   return current;
// }

void setup() {
  Serial0.begin(115200);
  Serial0.println("Initialisation du système...");

  // --- Configuration BTS7960 ---
  pinMode(REN_PIN, OUTPUT);
  pinMode(LEN_PIN, OUTPUT);
  
  // Activation du driver
  digitalWrite(REN_PIN, HIGH);
  digitalWrite(LEN_PIN, HIGH);

  // --- Configuration PWM (NOUVELLE SYNTAXE ESP32 v3.0) ---
  // On attache directement la config au PIN, le système gère le canal tout seul
  ledcAttach(RPWM_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(LPWM_PIN, PWM_FREQ, PWM_RES);

  // --- Configuration Entrées ---
  pinMode(LIMIT_MIN_PIN, INPUT_PULLUP);
  pinMode(LIMIT_MAX_PIN, INPUT_PULLUP);
  
  pinMode(RX_CH1_PIN, INPUT);
  pinMode(RX_CH2_PIN, INPUT);
  pinMode(RX_CH3_PIN, INPUT);
  pinMode(RX_CH4_PIN, INPUT);
  pinMode(RX_VT_PIN,  INPUT);
  
  pinMode(ENC_A_PIN, INPUT_PULLUP);
  pinMode(ENC_B_PIN, INPUT_PULLUP);
  
  // --- Interruptions ---
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), readEncoder, RISING);

  Serial0.println("Prêt.");
}

void handleRadioControl() {
  bool currentCh1 = digitalRead(RX_CH1_PIN);
  bool currentCh2 = digitalRead(RX_CH2_PIN);
  bool currentCh3 = digitalRead(RX_CH3_PIN);
  bool currentCh4 = digitalRead(RX_CH4_PIN);
  unsigned long now = millis();

  // Détection tout changement CH3 ou CH4 (STOP) - réagit à chaque appui quel que soit le signal
  if ((currentCh3 != lastCh3State) || (currentCh4 != lastCh4State)) {
    currentSpeedIndex = 0;
    Serial0.println("STOP : bouton CH3/CH4 !");
  }

  // Détection tout changement CH1 (Vers l'AVANT)
  if (currentCh1 != lastCh1State && (now - lastDebounceTime > debounceDelay)) {
    if (currentSpeedIndex < 3) {
      currentSpeedIndex++;
      Serial0.printf("Commande AVANT : Vitesse %d\n", currentSpeedIndex);
    }
    lastDebounceTime = now;
  }

  // Détection tout changement CH2 (Vers l'ARRIERE)
  if (currentCh2 != lastCh2State && (now - lastDebounceTime > debounceDelay)) {
    if (currentSpeedIndex > -3) {
      currentSpeedIndex--;
      Serial0.printf("Commande ARRIERE : Vitesse %d\n", currentSpeedIndex);
    }
    lastDebounceTime = now;
  }

  lastCh1State = currentCh1;
  lastCh2State = currentCh2;
  lastCh3State = currentCh3;
  lastCh4State = currentCh4;
}

void checkSafetyAndLimits() {
  bool limitMaxHit = (digitalRead(LIMIT_MAX_PIN) == LOW); 
  bool limitMinHit = (digitalRead(LIMIT_MIN_PIN) == LOW);

  int rawPwmTarget = 0;
  int absIndex = abs(currentSpeedIndex);
  
  if (absIndex > 0 && absIndex <= 3) {
    rawPwmTarget = SPEED_STEPS[absIndex];
  }

  if (currentSpeedIndex > 0) { // AVANT
    #ifdef SAFETY_LIMITS_ENABLED
    if (limitMaxHit) {
      Serial0.println("STOP : Fin de course AVANT !");
      targetPwm = 0;
      currentSpeedIndex = 0; 
    } else {
      targetPwm = rawPwmTarget; 
    }
    #else
    targetPwm = rawPwmTarget;
    #endif
  } 
  else if (currentSpeedIndex < 0) { // ARRIERE
    #ifdef SAFETY_LIMITS_ENABLED
    if (limitMinHit) {
      Serial0.println("STOP : Fin de course ARRIERE !");
      targetPwm = 0;
      currentSpeedIndex = 0; 
    } else {
      targetPwm = -rawPwmTarget; 
    }
    #else
    targetPwm = -rawPwmTarget;
    #endif
  }
  else {
    targetPwm = 0;
  }
}

void processMotorRamp() {
  static unsigned long lastRampTime = 0;
  
  if (millis() - lastRampTime >= RAMP_DELAY) {
    lastRampTime = millis();

    // Rapprochement doux
    if (currentPwm < targetPwm) {
      currentPwm += RAMP_STEP;
      if (currentPwm > targetPwm) currentPwm = targetPwm;
    } 
    else if (currentPwm > targetPwm) {
      currentPwm -= RAMP_STEP;
      if (currentPwm < targetPwm) currentPwm = targetPwm;
    }

    // Application physique au BTS7960 (NOUVELLE SYNTAXE v3.0)
    // On écrit directement sur le PIN
    if (currentPwm > 0) {
      // Marche Avant
      ledcWrite(RPWM_PIN, currentPwm); 
      ledcWrite(LPWM_PIN, 0);          
    } 
    else if (currentPwm < 0) {
      // Marche Arrière
      ledcWrite(RPWM_PIN, 0);          
      ledcWrite(LPWM_PIN, abs(currentPwm)); 
    } 
    else {
      // Arrêt
      ledcWrite(RPWM_PIN, 0);
      ledcWrite(LPWM_PIN, 0);
    }
  }
}

void measureVoltage() {
  static unsigned long lastVoltTime = 0;
  if (millis() - lastVoltTime > 1000) { 
    lastVoltTime = millis();
    int rawADC = analogRead(VOLTAGE_PIN);
    // float voltage = (rawADC / 4095.0) * 3.3 * FACTEUR; 
  }
}

void loop() {
  handleRadioControl();
  checkSafetyAndLimits();
  processMotorRamp();
  measureVoltage(); 
  delay(10); 
}
