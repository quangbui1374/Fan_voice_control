#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#include <quang_test_inferencing.h>
#include "driver/i2s.h"

// ====== I2S MIC (INMP441) ======
#define I2S_WS  25
#define I2S_SCK 33
#define I2S_SD  32

// ====== L298N (1 kênh) ======
// ENA: PWM speed, IN1/IN2: direction
#define ENA_PIN  4       // PWM pin
#define IN1_PIN  16
#define IN2_PIN  17 

// PWM (LEDC)
#define FAN_PWM_CH      0
#define FAN_PWM_FREQ    25000
#define FAN_PWM_RES     8        // duty 0..255

// ====== LCD I2C ======
#define LCD_ADDR 0x27            // nếu không hiện -> 0x3F
#define LCD_COLS 16
#define LCD_ROWS 2
#define I2C_SDA  23
#define I2C_SCL  22
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

// ====== THRESHOLD & FILTER ======
static const float THRESH = 0.65f;
static const uint32_t CMD_COOLDOWN_MS = 700;

static uint8_t currentDuty = 0;
static String lastCmd = "";
static uint32_t lastCmdMs = 0;

// Buffer đọc I2S
static int32_t i2s_buf[1024];

static void lcdSetStatus(const char* status) {
  lcd.setCursor(0, 0);
  lcd.print("Trang thai quat");
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(status);
}

static void motorStop() {
  // Có 2 cách, bạn chọn 1:
  // Cách A: PWM=0 là đủ
  ledcWrite(FAN_PWM_CH, 0);

  // Cách B: nhả cả 2 IN về LOW (coast)
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);

  currentDuty = 0;
  lcdSetStatus("Off");
  Serial.println(">>> FAN OFF");
}

static void motorForwardPWM(uint8_t duty, const char* statusText) {
  // 1 chiều cho quạt
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);

  currentDuty = duty;
  ledcWrite(FAN_PWM_CH, duty);

  lcdSetStatus(statusText);
  Serial.printf(">>> FAN duty = %u/255 | %s\n", duty, statusText);
}

static String decodeCommandFromLabel(const String& lbl) {
  if (lbl.indexOf("tat") != -1)     return "tat";
  if (lbl.indexOf("so_hai") != -1)  return "so_hai";
  if (lbl.indexOf("so_ba") != -1)   return "so_ba";
  if (lbl.indexOf("bat") != -1)     return "bat";
  return "";
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // LCD init
  Wire.begin(I2C_SDA, I2C_SCL);
  lcd.init();
  lcd.backlight();
  lcdSetStatus("Off");

  // L298N pins
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);

  // PWM init (ENA)
  ledcSetup(FAN_PWM_CH, FAN_PWM_FREQ, FAN_PWM_RES);
  ledcAttachPin(ENA_PIN, FAN_PWM_CH);
  ledcWrite(FAN_PWM_CH, 0);

  // I2S config cho INMP441
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,  // nếu nhiễu 1.00 -> thử ONLY_LEFT
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 8,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };

  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pin_config);

  Serial.println("=== MIC OK - NÓI: bat / so_hai / so_ba / tat ===");
}

void loop() {
  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;

  signal.get_data = [](size_t offset, size_t length, float *out) -> int {
    (void)offset;

    size_t done = 0;
    while (done < length) {
      size_t chunk = min((size_t)1024, length - done);
      size_t bytes_read = 0;

      i2s_read(I2S_NUM_0, (void*)i2s_buf, chunk * sizeof(int32_t), &bytes_read, portMAX_DELAY);

      size_t samples = bytes_read / sizeof(int32_t);
      for (size_t i = 0; i < samples; i++) {
        out[done + i] = (float)(i2s_buf[i] >> 16);
      }
      done += samples;
    }
    return 0;
  };

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR rc = run_classifier(&signal, &result, false);
  if (rc != EI_IMPULSE_OK) {
    Serial.printf("run_classifier error: %d\n", rc);
    delay(50);
    return;
  }

  float max_val = 0.0f;
  int max_idx = 0;
  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (result.classification[i].value > max_val) {
      max_val = result.classification[i].value;
      max_idx = (int)i;
    }
  }

  String lbl = String(result.classification[max_idx].label);
  Serial.printf("→ %s: %.2f | duty=%u\n", lbl.c_str(), max_val, currentDuty);

  if (max_val >= THRESH) {
    String cmd = decodeCommandFromLabel(lbl);
    if (cmd.length()) {
      uint32_t now = millis();
      if (cmd != lastCmd && (now - lastCmdMs) > CMD_COOLDOWN_MS) {
        lastCmd = cmd;
        lastCmdMs = now;

        if (cmd == "tat") {
          motorStop();
        } else if (cmd == "bat") {
          motorForwardPWM(150, "On");
        } else if (cmd == "so_hai") {
          motorForwardPWM(200, "So 2");
        } else if (cmd == "so_ba") {
          motorForwardPWM(250, "So 3");
        }

        Serial.printf(">>> CMD = %s\n", cmd.c_str());
      }
    }
  }

  delay(80);
}
