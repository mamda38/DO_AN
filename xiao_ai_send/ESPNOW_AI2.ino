/* Edge Impulse Arduino examples - Enhanced Dual Device Control with ESP-NOW
 * Modified for controlling 2 devices with 4 keywords + noise class
 * Using FreeRTOS for better task management
 * Added ESP-NOW to send device status to remote ESP32
 */

#define EIDSP_QUANTIZE_FILTERBANK 0

/* Includes ---------------------------------------------------------------- */
#include <model_11.h>
#include <I2S.h>
#include <esp_now.h>
#include <WiFi.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

/* Configuration ----------------------------------------------------------- */
#define SAMPLE_RATE 16000U
#define SAMPLE_BITS 16
#define SAMPLE_BUFFER_SIZE 2048
#define CONFIDENCE_THRESHOLD 0.5  // Ngưỡng tin cậy

// Pin definitions for 2 devices
#define DEVICE1_PIN 2  // Device 1 (LED built-in)
#define DEVICE2_PIN 8  // Device 2 (GPIO 8)

// Label indices - QUAN TRỌNG: Phải khớp với thứ tự train trên Edge Impulse
#define LABEL_DEVICE1_ON  0   // Ví dụ: "bật đèn 1", "turn on light 1"
#define LABEL_DEVICE1_OFF 3   // Ví dụ: "tắt đèn 1", "turn off light 1"
#define LABEL_DEVICE2_ON  1   // Ví dụ: "bật đèn 2", "turn on light 2"
#define LABEL_DEVICE2_OFF 4   // Ví dụ: "tắt đèn 2", "turn off light 2"
#define LABEL_NOISE       2   // Background noise/unknown

/* ESP-NOW Configuration --------------------------------------------------- */
// MAC Address của ESP32 receiver: 1C:69:20:2B:9B:08
uint8_t receiverMacAddress[] = {0x1C, 0x69, 0x20, 0x2B, 0x9B, 0x08};

// ESP-NOW data structure - PHẢI GIỐNG NHAU Ở CẢ 2 THIẾT BỊ
typedef struct __attribute__((packed)) {
  uint8_t device_id;      // 1 or 2
  uint8_t state;          // 0 = OFF, 1 = ON
  float confidence;       // Confidence score
  char label[32];         // Command label
  uint32_t timestamp;     // Timestamp in milliseconds
  uint8_t checksum;       // Simple checksum for data integrity
} espnow_message_t;

/* Device Control Structure ------------------------------------------------ */
typedef struct {
  uint8_t device_id;
  bool state;         // true = ON, false = OFF
  float confidence;
  char label[32];
} device_command_t;

/* Audio Processing Structure ---------------------------------------------- */
typedef struct {
  int16_t *buffer;
  uint8_t buf_ready;
  uint32_t buf_count;
  uint32_t n_samples;
} inference_t;

/* Global Variables -------------------------------------------------------- */
static inference_t inference;
static signed short sampleBuffer[SAMPLE_BUFFER_SIZE];
static bool debug_nn = false;
static bool record_status = true;

// FreeRTOS handles
static QueueHandle_t command_queue;
static QueueHandle_t espnow_queue;
static SemaphoreHandle_t inference_mutex;
static TaskHandle_t capture_task_handle;
static TaskHandle_t control_task_handle;
static TaskHandle_t inference_task_handle;
static TaskHandle_t espnow_task_handle;

// Device states
static bool device1_state = false;
static bool device2_state = false;

// ESP-NOW status
static bool espnow_ready = false;
static uint32_t espnow_send_count = 0;
static uint32_t espnow_success_count = 0;
static uint32_t espnow_fail_count = 0;

/* Function Prototypes ----------------------------------------------------- */
static void capture_samples_task(void *arg);
static void device_control_task(void *arg);
static void inference_task(void *arg);
static void espnow_send_task(void *arg);
static void audio_inference_callback(uint32_t n_bytes);
static bool microphone_inference_start(uint32_t n_samples);
static int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr);
static void control_device(uint8_t device_id, bool state);
static void print_device_status(void);
static bool init_espnow(void);
static void espnow_send_callback(const uint8_t *mac_addr, esp_now_send_status_t status);
static void send_device_status(uint8_t device_id, bool state, float confidence, const char* label);
static uint8_t calculate_checksum(espnow_message_t *msg);

/**
 * @brief      ESP-NOW send callback
 */
static void espnow_send_callback(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    espnow_success_count++;
    Serial.println("[ESP-NOW] ✓ Message sent successfully");
  } else {
    espnow_fail_count++;
    Serial.println("[ESP-NOW] ✗ Message send failed");
  }
}

/**
 * @brief      Calculate simple checksum
 */
static uint8_t calculate_checksum(espnow_message_t *msg) {
  uint8_t sum = 0;
  sum += msg->device_id;
  sum += msg->state;
  sum += (uint8_t)(msg->confidence * 100);
  sum += (uint8_t)(msg->timestamp & 0xFF);
  return sum;
}

/**
 * @brief      Initialize ESP-NOW
 */
static bool init_espnow(void) {
  Serial.println("\n[ESP-NOW] Initializing...");
  
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  
  // Print MAC address
  Serial.print("[ESP-NOW] Local MAC Address: ");
  Serial.println(WiFi.macAddress());
  
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] ✗ Initialization failed!");
    return false;
  }
  Serial.println("[ESP-NOW] ✓ Initialized");
  
  // Register send callback
  esp_now_register_send_cb(espnow_send_callback);
  
  // Register peer
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = 0;  // Use current channel
  peerInfo.encrypt = false;  // No encryption
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ESP-NOW] ✗ Failed to add peer!");
    return false;
  }
  
  Serial.print("[ESP-NOW] ✓ Peer added: ");
  for (int i = 0; i < 6; i++) {
    Serial.printf("%02X", receiverMacAddress[i]);
    if (i < 5) Serial.print(":");
  }
  Serial.println();
  
  espnow_ready = true;
  return true;
}

/**
 * @brief      Send device status via ESP-NOW
 */
static void send_device_status(uint8_t device_id, bool state, float confidence, const char* label) {
  if (!espnow_ready) {
    Serial.println("[ESP-NOW] Not ready!");
    return;
  }
  
  espnow_message_t msg;
  msg.device_id = device_id;
  msg.state = state ? 1 : 0;
  msg.confidence = confidence;
  msg.timestamp = millis();
  strncpy(msg.label, label, 31);
  msg.label[31] = '\0';
  msg.checksum = calculate_checksum(&msg);
  
  // Add to queue for sending
  if (xQueueSend(espnow_queue, &msg, pdMS_TO_TICKS(100)) != pdTRUE) {
    Serial.println("[ESP-NOW] Queue full, message dropped!");
  }
}

/**
 * @brief      ESP-NOW send task
 */
static void espnow_send_task(void *arg) {
  espnow_message_t msg;
  
  Serial.println("[TASK] ESP-NOW send task started");
  
  while (1) {
    // Wait for message from queue
    if (xQueueReceive(espnow_queue, &msg, portMAX_DELAY) == pdTRUE) {
      espnow_send_count++;
      
      Serial.print("[ESP-NOW] Sending status: Device ");
      Serial.print(msg.device_id);
      Serial.print(" = ");
      Serial.print(msg.state ? "ON" : "OFF");
      Serial.print(" (");
      Serial.print(msg.confidence * 100, 1);
      Serial.println("%)");
      
      // Send data via ESP-NOW
      esp_err_t result = esp_now_send(receiverMacAddress, 
                                      (uint8_t *)&msg, 
                                      sizeof(espnow_message_t));
      
      if (result != ESP_OK) {
        Serial.print("[ESP-NOW] Send error: ");
        Serial.println(result);
      }
      
      // Small delay between sends
      vTaskDelay(pdMS_TO_TICKS(50));
    }
  }
}

/**
 * @brief      Arduino setup function
 */
void setup() {
  Serial.begin(115200);
  while (!Serial);
  
  Serial.println("\n===========================================");
  Serial.println("  Edge Impulse + ESP-NOW Control v3.0");
  Serial.println("===========================================\n");

  // Initialize GPIO pins
  pinMode(DEVICE1_PIN, OUTPUT);
  pinMode(DEVICE2_PIN, OUTPUT);
  digitalWrite(DEVICE1_PIN, LOW);
  digitalWrite(DEVICE2_PIN, LOW);
  
  Serial.println("[INIT] GPIO pins configured");

  // Initialize ESP-NOW first (before other wireless functions)
  if (!init_espnow()) {
    Serial.println("[ERROR] ESP-NOW initialization failed!");
    // Continue anyway, but ESP-NOW won't work
  }

  // Initialize I2S
  I2S.setAllPins(-1, 42, 41, -1, -1);
  if (!I2S.begin(PDM_MONO_MODE, SAMPLE_RATE, SAMPLE_BITS)) {
    Serial.println("[ERROR] Failed to initialize I2S!");
    while (1);
  }
  Serial.println("[INIT] I2S initialized successfully");

  // Print model information
  Serial.println("\n[MODEL INFO]");
  Serial.print("  Interval: ");
  Serial.print((float)EI_CLASSIFIER_INTERVAL_MS);
  Serial.println(" ms");
  Serial.print("  Frame size: ");
  Serial.println(EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);
  Serial.print("  Sample length: ");
  Serial.print(EI_CLASSIFIER_RAW_SAMPLE_COUNT / 16);
  Serial.println(" ms");
  Serial.print("  Number of classes: ");
  Serial.println(sizeof(ei_classifier_inferencing_categories) / sizeof(ei_classifier_inferencing_categories[0]));
  
  Serial.println("\n[LABELS]");
  for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
    Serial.print("  [");
    Serial.print(ix);
    Serial.print("] ");
    Serial.println(ei_classifier_inferencing_categories[ix]);
  }

  // Create FreeRTOS objects
  command_queue = xQueueCreate(10, sizeof(device_command_t));
  espnow_queue = xQueueCreate(20, sizeof(espnow_message_t));
  inference_mutex = xSemaphoreCreateMutex();
  
  if (command_queue == NULL || espnow_queue == NULL || inference_mutex == NULL) {
    Serial.println("[ERROR] Failed to create FreeRTOS objects!");
    while (1);
  }
  Serial.println("[INIT] FreeRTOS objects created");

  // Initialize inference
  if (microphone_inference_start(EI_CLASSIFIER_RAW_SAMPLE_COUNT) == false) {
    Serial.println("[ERROR] Could not allocate audio buffer");
    return;
  }

  // Create FreeRTOS tasks
  xTaskCreatePinnedToCore(
    capture_samples_task,
    "AudioCapture",
    1024 * 32,
    (void *)SAMPLE_BUFFER_SIZE,
    3,  // High priority for audio capture
    &capture_task_handle,
    0   // Core 0
  );

  xTaskCreatePinnedToCore(
    inference_task,
    "Inference",
    1024 * 16,
    NULL,
    2,  // Medium priority
    &inference_task_handle,
    1   // Core 1
  );

  xTaskCreatePinnedToCore(
    device_control_task,
    "DeviceControl",
    1024 * 4,
    NULL,
    1,  // Lower priority
    &control_task_handle,
    1   // Core 1
  );

  xTaskCreatePinnedToCore(
    espnow_send_task,
    "ESPNowSend",
    1024 * 4,
    NULL,
    1,  // Lower priority
    &espnow_task_handle,
    1   // Core 1
  );

  Serial.println("[INIT] FreeRTOS tasks created");
  Serial.println("\n[SYSTEM] Ready! Listening for commands...\n");
  
  delay(1000);
  print_device_status();
}

/**
 * @brief      Arduino main loop - monitoring only
 */
void loop() {
  static unsigned long last_status_print = 0;
  
  if (millis() - last_status_print > 30000) {  // Print status every 30s
    last_status_print = millis();
    Serial.println("\n[HEARTBEAT] System running...");
    Serial.print("[ESP-NOW] Stats - Sent: ");
    Serial.print(espnow_send_count);
    Serial.print(", Success: ");
    Serial.print(espnow_success_count);
    Serial.print(", Failed: ");
    Serial.println(espnow_fail_count);
    print_device_status();
  }
  
  vTaskDelay(pdMS_TO_TICKS(1000));
}

/**
 * @brief      Audio capture task (FreeRTOS)
 */
static void capture_samples_task(void *arg) {
  const int32_t i2s_bytes_to_read = (uint32_t)arg;
  size_t bytes_read = i2s_bytes_to_read;

  Serial.println("[TASK] Audio capture started");

  while (record_status) {
    esp_i2s::i2s_read(esp_i2s::I2S_NUM_0, (void *)sampleBuffer, 
                      i2s_bytes_to_read, &bytes_read, 100);
    
    if (bytes_read <= 0) {
      Serial.print("[ERROR] I2S read error: ");
      Serial.println(bytes_read);
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (bytes_read < i2s_bytes_to_read) {
      Serial.println("[WARN] Partial I2S read");
    }

    // Amplify audio signal
    for (int x = 0; x < i2s_bytes_to_read / 2; x++) {
      sampleBuffer[x] = (int16_t)(sampleBuffer[x]) * 8;
    }

    // Critical section
    if (xSemaphoreTake(inference_mutex, portMAX_DELAY) == pdTRUE) {
      audio_inference_callback(i2s_bytes_to_read);
      xSemaphoreGive(inference_mutex);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }

  vTaskDelete(NULL);
}

/**
 * @brief      Inference task (FreeRTOS)
 */
static void inference_task(void *arg) {
  Serial.println("[TASK] Inference task started");

  while (1) {
    while (inference.buf_ready == 0) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
    signal.get_data = &microphone_audio_signal_get_data;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR r = run_classifier(&signal, &result, debug_nn);

    if (r != EI_IMPULSE_OK) {
      Serial.print("[ERROR] Classifier failed: ");
      Serial.println(r);
      inference.buf_ready = 0;
      continue;
    }

    int pred_index = -1;
    float pred_value = 0.0;

    Serial.print("[INFERENCE] Results: ");
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
      Serial.print(ei_classifier_inferencing_categories[ix]);
      Serial.print("=");
      Serial.print(result.classification[ix].value, 2);
      Serial.print(" ");
      
      if (result.classification[ix].value > pred_value) {
        pred_index = ix;
        pred_value = result.classification[ix].value;
      }
    }
    Serial.println();

    if (pred_value > CONFIDENCE_THRESHOLD && pred_index != LABEL_NOISE) {
      device_command_t cmd;
      cmd.confidence = pred_value;
      strncpy(cmd.label, ei_classifier_inferencing_categories[pred_index], 31);
      cmd.label[31] = '\0';

      switch (pred_index) {
        case LABEL_DEVICE1_ON:
          cmd.device_id = 1;
          cmd.state = true;
          break;
        case LABEL_DEVICE1_OFF:
          cmd.device_id = 1;
          cmd.state = false;
          break;
        case LABEL_DEVICE2_ON:
          cmd.device_id = 2;
          cmd.state = true;
          break;
        case LABEL_DEVICE2_OFF:
          cmd.device_id = 2;
          cmd.state = false;
          break;
        default:
          cmd.device_id = 0;
          break;
      }

      if (cmd.device_id > 0) {
        if (xQueueSend(command_queue, &cmd, 0) != pdTRUE) {
          Serial.println("[WARN] Command queue full!");
        } else {
          Serial.print("[COMMAND] Detected: ");
          Serial.print(cmd.label);
          Serial.print(" (confidence: ");
          Serial.print(cmd.confidence * 100, 1);
          Serial.println("%)");
        }
      }
    } else if (pred_index == LABEL_NOISE) {
      Serial.println("[INFO] Background noise detected");
    } else {
      Serial.print("[INFO] Low confidence: ");
      Serial.print(pred_value * 100, 1);
      Serial.println("%");
    }

    inference.buf_ready = 0;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/**
 * @brief      Device control task (FreeRTOS)
 */
static void device_control_task(void *arg) {
  device_command_t cmd;
  
  Serial.println("[TASK] Device control task started");

  while (1) {
    if (xQueueReceive(command_queue, &cmd, portMAX_DELAY) == pdTRUE) {
      Serial.print("\n[ACTION] Executing: Device ");
      Serial.print(cmd.device_id);
      Serial.print(" -> ");
      Serial.println(cmd.state ? "ON" : "OFF");
      
      control_device(cmd.device_id, cmd.state);
      
      // Send status via ESP-NOW
      send_device_status(cmd.device_id, cmd.state, cmd.confidence, cmd.label);
      
      vTaskDelay(pdMS_TO_TICKS(500));
      print_device_status();
    }
  }
}

/**
 * @brief      Control device output
 */
static void control_device(uint8_t device_id, bool state) {
  switch (device_id) {
    case 1:
      digitalWrite(DEVICE1_PIN, state ? HIGH : LOW);
      device1_state = state;
      Serial.print("[DEVICE1] ");
      Serial.println(state ? "ON ✓" : "OFF ✗");
      break;
      
    case 2:
      digitalWrite(DEVICE2_PIN, state ? HIGH : LOW);
      device2_state = state;
      Serial.print("[DEVICE2] ");
      Serial.println(state ? "ON ✓" : "OFF ✗");
      break;
      
    default:
      Serial.println("[ERROR] Invalid device ID");
      break;
  }
}

/**
 * @brief      Print current device status
 */
static void print_device_status(void) {
  Serial.println("\n┌─────────────────────────┐");
  Serial.println("│   DEVICE STATUS         │");
  Serial.println("├─────────────────────────┤");
  Serial.print("│ Device 1: ");
  Serial.print(device1_state ? "ON  ✓" : "OFF ✗");
  Serial.println("        │");
  Serial.print("│ Device 2: ");
  Serial.print(device2_state ? "ON  ✓" : "OFF ✗");
  Serial.println("        │");
  Serial.println("└─────────────────────────┘\n");
}

/**
 * @brief      Audio buffer callback
 */
static void audio_inference_callback(uint32_t n_bytes) {
  for (int i = 0; i < n_bytes >> 1; i++) {
    inference.buffer[inference.buf_count++] = sampleBuffer[i];
    
    if (inference.buf_count >= inference.n_samples) {
      inference.buf_count = 0;
      inference.buf_ready = 1;
    }
  }
}

/**
 * @brief      Initialize microphone inference
 */
static bool microphone_inference_start(uint32_t n_samples) {
  inference.buffer = (int16_t *)malloc(n_samples * sizeof(int16_t));
  
  if (inference.buffer == NULL) {
    Serial.println("[ERROR] Failed to allocate inference buffer");
    return false;
  }

  inference.buf_count = 0;
  inference.n_samples = n_samples;
  inference.buf_ready = 0;

  Serial.println("[INIT] Inference buffer allocated");
  return true;
}

/**
 * @brief      Get audio signal data for inference
 */
static int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr) {
  numpy::int16_to_float(&inference.buffer[offset], out_ptr, length);
  return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_MICROPHONE
#error "Invalid model for current sensor."
#endif