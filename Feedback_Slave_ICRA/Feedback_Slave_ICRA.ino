//IMPORTANT
//Incorporate Current sense ADC: Change sensorCount = 1 instead of 9, change ADCList[9] to ADCList[1] = [34] (current sense ADC on GPIO 34), uncomment out the two lines that refer to ADCList
//CURRENTLY ON

#include "BluetoothSerial.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <math.h>   // <-- added for sqrtf/fmaxf
#include <esp_now.h>
const char* ssid = "";
const char* password = ""; //ota details
bool otaMode = false;

volatile int globalfreq = 20;   // Hz, starting point
const int freq_offset = 10;      // used by cmds 5..8 (globalfreq - 1)
volatile float phi_1 = 0;
volatile float phi_2 = 0;
volatile float dr_1 = 0.5;
volatile float dr_2 = 0.5;

uint32_t actuatorFreq = 16;
uint32_t powerFreq = 200000;
uint32_t powerPhase[4] = {18, 18, 18, 20};
uint8_t timerResolution = 10;                   // Bit count of the timer resolution register.
uint8_t timerResolutionPower = 8;
uint32_t maxDuty = pow(2, timerResolution) - 1; // The maximum PWM timer counter of a specific timer resolution.
uint32_t maxDutyPower = pow(2, timerResolutionPower) - 1;

const uint8_t actCount = 4;
const uint8_t paramCount = 5;                   // For each actuator, the parameters are powerFreq, powerPhase, actFreq, actPhase, actDuty.
float param4[actCount][paramCount];             // Store the parameters for weach actuator.
float saved_param4[actCount][paramCount];

const uint16_t samplingFreq = 1000;              // Sensor sampling frequency = 1000 Hz
const uint16_t sensorCount = 1;
const uint16_t dataStorage = 500;
uint32_t adc_Data[sensorCount][dataStorage];

uint64_t timeUpdatePWM_init = 8000000000;       // Eight Thousand Seconds.
uint64_t timeUpdatePWM = timeUpdatePWM_init, timeLastTrigger, timeNow, time1, time2, actuationOnTime = 3, actuationOffTime = 5;
bool sample = false, readyForNextADC = true, run = false;
int dataCountStrain = 0, dataCountCurrent = 0;
//int interrupted = 0;
//int interruptWatcher[9] = {4, 4, 13, 13, 21, 21, 10, 10, 4};
//int interruptWatcher[1] = {4};
int ADCList[1] = {34};
//int ADCCounter = 0;

int global_param = 0;

//******Serial to serial parameter definition******
//#define USE_PIN // Uncomment this to use PIN during pairing. The pin is specified on the line below
uint8_t LOGGER_MAC[] = {0x24, 0x6F, 0x28, 0xFF, 0xEE, 0xDD}; // <-- CHANGE THIS BROSKI!

const char *pin = "1234"; // Change this to more secure PIN.

String device_name = "ESP32-Slave";

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif

#if !defined(CONFIG_BT_SPP_ENABLED)
#error Serial Bluetooth not available or not enabled. It is only available for the ESP32 chip.
#endif

BluetoothSerial SerialBT;
//******End of serial to serial parameter definition******


// === CSA AGGREGATOR (PIN 34, mV-based) ======================================
volatile bool     csa_active   = false;
volatile uint64_t csa_sum_mV   = 0;     // sum of samples [mV]
volatile uint64_t csa_sum2_mV  = 0;     // sum of squares [mV^2]
volatile uint32_t csa_count    = 0;     // number of samples
volatile int      csa_min_mV   = 5000;  // sane sentinel
volatile int      csa_max_mV   = -1;

uint32_t csa_interval_us = (samplingFreq ? (1000000UL / samplingFreq) : 1000UL);
uint64_t csa_next_sample_us = 0;
typedef struct {
  uint32_t timestamp_us;
  uint16_t actuator_id;
  uint16_t pwm_freq;
} __attribute__((packed)) TelemetryPacket;

TelemetryPacket txPacket;
esp_timer_handle_t telemetryTimer;
uint16_t last_actuator_id = 0;

// ISR-safe telemetry send
void IRAM_ATTR sendTelemetryISR(void* arg) {
  txPacket.timestamp_us = esp_timer_get_time();
  txPacket.actuator_id  = last_actuator_id;
  txPacket.pwm_freq     = globalfreq;

  esp_now_send(LOGGER_MAC, (uint8_t*)&txPacket, sizeof(txPacket));
}
void CSA_Clear() {
  csa_sum_mV  = 0;
  csa_sum2_mV = 0;
  csa_count   = 0;
  csa_min_mV  = 5000;
  csa_max_mV  = -1;
}

void CSA_Begin() {
  CSA_Clear();
  csa_active = true;
  csa_next_sample_us = esp_timer_get_time();  // start now
}

void CSA_Service() {
  if (!csa_active) return;
  uint64_t now = esp_timer_get_time();
  // catch up if loop was busy
  while (now >= csa_next_sample_us) {
    int mv = analogReadMilliVolts(ADCList[0]);  // GPIO 34 in millivolts
    csa_sum_mV  += (uint32_t)mv;
    csa_sum2_mV += (uint64_t)mv * (uint64_t)mv;
    csa_count   += 1;
    if (mv < csa_min_mV) csa_min_mV = mv;
    if (mv > csa_max_mV) csa_max_mV = mv;

    csa_next_sample_us += csa_interval_us;
    // Avoid runaway if we got very behind
    if ((now - csa_next_sample_us) > 5ULL * 1000000ULL) {
      csa_next_sample_us = now + csa_interval_us;
      break;
    }
  }
}

void CSA_EndAndReport() {
  if (!csa_active) {
    SerialBT.println("CSA_MEAN_mV=0.0, RMS_mV=0.0, AC_RMS_mV=0.0, COUNT=0, MIN_mV=NA, MAX_mV=NA");
    return;
  }
  csa_active = false;

  if (csa_count == 0) {
    SerialBT.println("CSA_MEAN_mV=0.0, RMS_mV=0.0, AC_RMS_mV=0.0, COUNT=0, MIN_mV=NA, MAX_mV=NA");
    return;
  }

  float mean_mV = (float)csa_sum_mV  / (float)csa_count;
  float rms_mV  = sqrtf((float)csa_sum2_mV / (float)csa_count);
  float ac_rms_mV = sqrtf(fmaxf(0.0f, rms_mV*rms_mV - mean_mV*mean_mV));

  SerialBT.printf("CSA_MEAN_mV=%.1f, RMS_mV=%.1f, AC_RMS_mV=%.1f, COUNT=%lu, MIN_mV=%d, MAX_mV=%d\n",
                  mean_mV, rms_mV, ac_rms_mV,
                  (unsigned long)csa_count, csa_min_mV, csa_max_mV);
}
// ============================================================================


/*void IRAM_ATTR isr1() {
  sample = true;
  interrupted++;
}*/

void setup() {
  Serial.begin(115200);
  while(!Serial);
  delay(500);                                   // Wait for the serial port to turn on.
  
WiFi.mode(WIFI_STA);
  if (esp_now_init() == ESP_OK) {
    Serial.println("ESP-NOW initialized");
  } else {
    Serial.println("ESP-NOW init FAILED");
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, LOGGER_MAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
SerialBT.begin(device_name);                  // Bluetooth device name
  // === ESP-NOW ADDED: start 1kHz timer interrupt ===
  const esp_timer_create_args_t timer_args = {
    .callback = &sendTelemetryISR,
    .arg = nullptr,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "telemetry_timer"
  };
  esp_timer_create(&timer_args, &telemetryTimer);
  esp_timer_start_periodic(telemetryTimer, 1000);  // 1000us = 1kHz update

  pinMode(34, INPUT);
  // On some core versions, explicitly attach the ADC pin:
  #ifdef adcAttachPin
    adcAttachPin(34);
  #endif
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  analogSetPinAttenuation(34, ADC_11db);

  // Actuator 1
  ledcSetup(11, actuatorFreq, timerResolution);   // (channel number, frequency, timer resolution in bits) actuator freq is low frequency (enable)
  ledcAttachPin(27, 11);                          // (GPIO pin number, channel number)
  ledcWriteSeaViper(11, maxDuty*0, 0);                    // (channel number, duty ratio, phase)

  ledcSetup(4, powerFreq, timerResolutionPower); //act1_p1 in (phase1)
  ledcAttachPin(26, 4);
  ledcWriteSeaViper(4, maxDutyPower*0.5, 0);

  ledcSetup(5, powerFreq, timerResolutionPower); //act1_p2 in (phase2)
  ledcAttachPin(25, 5);
  ledcWriteSeaViper(5, maxDutyPower*0.5, maxDutyPower*0.5+15);

  // Actuator 2
  ledcSetup(12, actuatorFreq, timerResolution);
  ledcAttachPin(18, 12);
  ledcWriteSeaViper(12, maxDuty*0, 0);

  ledcSetup(6, powerFreq, timerResolutionPower);
  ledcAttachPin(23, 6);
  ledcWriteSeaViper(6, maxDutyPower*0.5, 0);

  ledcSetup(7, powerFreq, timerResolutionPower);
  ledcAttachPin(19, 7);
  ledcWriteSeaViper(7, maxDutyPower*0.5, maxDutyPower*0.5+15);

  // Actuator 3
  ledcSetup(13, actuatorFreq, timerResolution);
  ledcAttachPin(14, 13);
  ledcWriteSeaViper(13, maxDuty*0, 0);

  ledcSetup(0, powerFreq, timerResolutionPower);
  ledcAttachPin(13, 0);
  ledcWriteSeaViper(0, maxDutyPower*0.5, 0);

  ledcSetup(1, powerFreq, timerResolutionPower);
  ledcAttachPin(12, 1);
  ledcWriteSeaViper(1, maxDutyPower*0.5, maxDutyPower*0.5+15);

  // Actuator 4
  ledcSetup(14, actuatorFreq, timerResolution);
  ledcAttachPin(16, 14);
  ledcWriteSeaViper(14, maxDuty*0, 0);

  ledcSetup(2, powerFreq, timerResolutionPower);
  ledcAttachPin(4, 2);
  ledcWriteSeaViper(2, maxDutyPower*0.5, 0);

  ledcSetup(3, powerFreq, timerResolutionPower);
  ledcAttachPin(15, 3);
  ledcWriteSeaViper(3, maxDutyPower*0.5, maxDutyPower*0.5+15);

  resetParams();                                // Reset everything, including the PWMs, for better safety.
  resetBuffers();
  updatePWM();
}


//checks for Bluetooth serial data. If present, assigns command (11, 30, etc.) to param, and remaining information to temp_param.
void loop() {

  if (otaMode) {
      // Ignore all robot commands during OTA, just service OTA
      ArduinoOTA.handle();
      return;
  } else {
    // === CSA service runs continuously (cheap) ===
    CSA_Service();

    if (SerialBT.available()) {
    int param = SerialBT.read();
    delay(10);
    global_param = param;
    
    if (param == 0) {
      // STOP: end actuation, end CSA and report average
      stopPWM();
      run = false;
      CSA_EndAndReport();
      resetParams();
      resetBuffers();
      updatePWM();
    }
    // NEW: param 11 -> increment globalfreq and report
    else if (param == 11) {
      globalfreq += 2;
      SerialBT.printf("FREQ=%d\n", globalfreq);
    }
    // NEW: param 12 -> decrement globalfreq and report
    else if (param == 12) {
      globalfreq -= 2;
      if (globalfreq < 0) globalfreq = 0;  // simple floor to keep it sane
      SerialBT.printf("FREQ=%d\n", globalfreq);
    }
    else if (param == 13) {
      phi_1 += .01;
      if (phi_1 < 0) phi_1 = 0;
      if (phi_1 > .98) phi_1 = .98;   
      SerialBT.printf("phi_1 =%.3f\n", phi_1);
    }
    // NEW: param 12 -> decrement globalfreq and report
    else if (param == 14) {
      phi_1 -= .02;
      if (phi_1 < 0) phi_1 = 0;  // simple floor to keep it sane
      if (phi_1 > .98) phi_1 = .98;       
      SerialBT.printf("phi_1 =%.3f\n", phi_1);
    }    
    else if (param == 15) {
      phi_2 += .02;
      if (phi_2 < 0) phi_2 = 0;
      if (phi_2 > .98) phi_2 = .98;   
      SerialBT.printf("phi_2 =%.3f\n", phi_2);
    }
    // NEW: param 12 -> decrement globalfreq and report
    else if (param == 16) {
      phi_2 -= .02;
      if (phi_2 < 0) phi_2 = 0;  // simple floor to keep it sane
      if (phi_2 > .98) phi_2 = .98;       
      SerialBT.printf("phi_2 =%.3f\n", phi_2);
    }    
    else if (param == 17) {
      dr_1 += .02;
      if (dr_1 < 0) dr_1 = 0;  // simple floor to keep it sane
      if (dr_1 > .98) dr_1 = .98;      
      SerialBT.printf("dr_1=%.3f\n", dr_1);
    }
    // NEW: param 12 -> decrement globalfreq and report
    else if (param == 18) {
      dr_1 -= .02;
      if (dr_1 < 0) dr_1 = 0;  // simple floor to keep it sane
      if (dr_1 > .98) dr_1 = .98;      
      SerialBT.printf("dr_1=%.3f\n", dr_1);
    }
    else if (param == 19) {
      dr_2 += .02;
      if (dr_2 < 0) dr_2 = 0;  // simple floor to keep it sane
      if (dr_2 > .98) dr_2 = .98;      
      SerialBT.printf("dr_2=%.3f\n", dr_2);
    }
    // NEW: param 12 -> decrement globalfreq and report
    else if (param == 20) {
      dr_2 -= .02;
      if (dr_2 < 0) dr_2 = 0;  // simple floor to keep it sane
      if (dr_2 > .98) dr_2 = .98;      
      SerialBT.printf("dr_2=%.3f\n", dr_2);
    }
    // Actuation commands are now ONLY 1..10
    else if ((param >= 1 && param <= 10) || (param >= 21 && param <= 22)) {
      // ===== your existing cases, but use the GLOBAL 'globalfreq' & 'freq_offset' =====
      if (param == 1) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {phi_1, 0, 0, phi_2};
        float dutyVals[4]  = {dr_1, 0, 0, dr_2};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j]; 
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 2) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {phi_1, 0, phi_2, 0};
        float dutyVals[4]  = {dr_1, 0, dr_2, 0}; 
        for (int j = 0; j < actCount; j++) {        
          saved_param4[j][0] = halfBridgeFreq;     
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 3) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, phi_1, phi_2, 0};
        float dutyVals[4]  = {0, dr_1, dr_2, 0};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 4) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, phi_1, 0, phi_2};
        float dutyVals[4]  = {0, dr_1, 0, dr_2};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 5) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, 0.1, 0, 0};
        float dutyVals[4]  = {0, 0.5, 0, 0.5};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 6) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, 0, 0, 0.1};
        float dutyVals[4]  = {0, 0.5, 0, 0.5};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 7) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, 0.2, 0, 0};
        float dutyVals[4]  = {0, 0.5, 0, 0.5};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 8) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = globalfreq;
        float phaseVals[4] = {0, 0, 0, 0.2};
        float dutyVals[4]  = {0, 0.5, 0, 0.5};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 9) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = 10;
        float phaseVals[4] = {0.1, 0, 0, 0};
        float dutyVals[4]  = {.5, 0, .5, 0};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
      else if (param == 10) {
        int halfBridgeFreq = 200000;
        int actuatorFreq = 6;  // keep your special value for 10
        float phaseVals[4] = {0, 0, 0, 0};
        float dutyVals[4]  = {0, .5, 0, .5};
        for (int j = 0; j < actCount; j++) {
          saved_param4[j][0] = halfBridgeFreq;
          saved_param4[j][1] = powerPhase[j];
          saved_param4[j][2] = actuatorFreq;
          saved_param4[j][3] = phaseVals[j];
          saved_param4[j][4] = dutyVals[j];
        }
        CSA_Begin();
        single_actuation();
        last_actuator_id = param;
      }
    }
    else if (param == 250) {
      enterOTAMode();
    }
    else {
      SerialBT.println("ERROR");
    }

    }
    else if(run == false) {
      // idle
    }

    timeNow = esp_timer_get_time();
  }
}

void stopPWM(){
    ledcChangeFrequency(11, 0, timerResolution);
    ledcWriteSeaViper(11, 0, maxDuty*param4[0][3]);

    ledcChangeFrequency(12, 0, timerResolution);
    ledcWriteSeaViper(12, 0, maxDuty*param4[1][3]);

    ledcChangeFrequency(13, 0, timerResolution);
    ledcWriteSeaViper(13, 0, maxDuty*param4[2][3]);

    ledcChangeFrequency(14, 0, timerResolution);
    ledcWriteSeaViper(14, 0, maxDuty*param4[3][3]);
}

void updatePWM(){
    ledcChangeFrequency(11, param4[0][2], timerResolution);
    ledcWriteSeaViper(11, maxDuty*param4[0][4], maxDuty*param4[0][3]);

    ledcChangeFrequency(4, param4[0][0], timerResolutionPower);
    ledcWriteSeaViper(4, maxDutyPower*0.5, 0);

    ledcChangeFrequency(5, param4[0][0], timerResolutionPower);
    ledcWriteSeaViper(5, maxDutyPower*0.5, maxDutyPower*0.5 + param4[0][1]);

    ledcChangeFrequency(12, param4[1][2], timerResolution);
    ledcWriteSeaViper(12, maxDuty*param4[1][4], maxDuty*param4[1][3]);

    ledcChangeFrequency(6, param4[1][0], timerResolutionPower);
    ledcWriteSeaViper(6, maxDutyPower*0.5, 0);

    ledcChangeFrequency(7, param4[1][0], timerResolutionPower);
    ledcWriteSeaViper(7, maxDutyPower*0.5, maxDutyPower*0.5 + param4[1][1]);

    ledcChangeFrequency(13, param4[2][2], timerResolution);
    ledcWriteSeaViper(13, maxDuty*param4[2][4], maxDuty*param4[2][3]);

    ledcChangeFrequency(0, param4[2][0], timerResolutionPower);
    ledcWriteSeaViper(0, maxDutyPower*0.5, 0);

    ledcChangeFrequency(1, param4[2][0], timerResolutionPower);
    ledcWriteSeaViper(1, maxDutyPower*0.5, maxDutyPower*0.5 + param4[2][1]);

    ledcChangeFrequency(14, param4[3][2], timerResolution);
    ledcWriteSeaViper(14, maxDuty*param4[3][4], maxDuty*param4[3][3]);

    ledcChangeFrequency(2, param4[3][0], timerResolutionPower);
    ledcWriteSeaViper(2, maxDutyPower*0.5, 0);

    ledcChangeFrequency(3, param4[3][0], timerResolutionPower);
    ledcWriteSeaViper(3, maxDutyPower*0.5, maxDutyPower*0.5 + param4[3][1]);
}

void resetBuffers(){
  for(int i = 0; i < sensorCount; i++){
    for(int j = 0; j < dataStorage; j++){
      adc_Data[i][j] = 0;
    }
  }
}

void resetParams(){
  for(int j = 0; j < actCount; j++){
    for(int k = 0; k < paramCount; k++){
      param4[j][k] = 0.0;
    }
  }
}

void single_actuation(){
  run = true;

  for(int i = 0; i < actCount; i++){
    for(int j = 0; j < paramCount; j++){
      param4[i][j] = saved_param4[i][j];
    }
  }
  if(param4[1][3] > 0.98){
    global_param = 0;
    resetParams();
    run = false;
  }

  //ADCCounter = 0;
  updatePWM();
  timeUpdatePWM = esp_timer_get_time();     // Record the time after updating PWM. This is the time the robot starts to move.
}


//Over the air reprogramming
void enterOTAMode() {
  Serial.println("Entering OTA mode...");
  run = false;
  stopPWM();

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  int retries = 20;
  while (WiFi.status() != WL_CONNECTED && retries-- > 0) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi failed. OTA mode aborted.");
    return;
  }

  Serial.println("\nConnected!");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  ArduinoOTA
    .onStart([]() {
      Serial.println("Start updating...");
    })
    .onEnd([]() {
      Serial.println("\nUpdate complete. Rebooting...");
      delay(1000);
      ESP.restart();
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("Progress: %u%%\r", (progress * 100) / total);
    })
    .onError([](ota_error_t error) {
      Serial.printf("OTA Error[%u]\n", error);
    });

  ArduinoOTA.begin();
  otaMode = true;
}
