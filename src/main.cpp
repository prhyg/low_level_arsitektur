#include <Arduino.h>

// Jika memakai micro-ROS, aktifkan blok #define USE_MICROROS dan hapus komentar include di bawah:
// #define USE_MICROROS
#ifdef USE_MICROROS
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#endif

// ================= KONFIGURASI PIN MOTOR =================
// Motor Kiri
constexpr uint8_t ENA_PIN = 14;
constexpr uint8_t IN1_PIN = 27;
constexpr uint8_t IN2_PIN = 26;

// Motor Kanan  
constexpr uint8_t ENB_PIN = 32;
constexpr uint8_t IN3_PIN = 25;
constexpr uint8_t IN4_PIN = 33;

// Konfigurasi PWM (Arduino-ESP32 v3.x)
constexpr uint32_t PWM_FREQ = 5000;
constexpr uint8_t PWM_RES = 8; // 0 - 255

// ================= PARAMETER FISIK ROBOT =================
constexpr float WHEELBASE = 0.20f; // Jarak antar roda (meter)
constexpr float MAX_SPEED = 0.50f; // Kecepatan linear maks roda (m/s)

// ================= TIMER GERAK 1 DETIK =================
constexpr unsigned long MOVE_DURATION_MS = 1000UL;
unsigned long lastCmdTime = 0;
bool isMoving = false;

#ifdef USE_MICROROS
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
#endif

void applySingleMotor(uint8_t pwmPin, uint8_t dirA, uint8_t dirB, int pwmVal) {
  if (pwmVal > 0) {
    digitalWrite(dirA, HIGH);
    digitalWrite(dirB, LOW);
    ledcWrite(pwmPin, pwmVal);
  } else if (pwmVal < 0) {
    digitalWrite(dirA, LOW);
    digitalWrite(dirB, HIGH);
    ledcWrite(pwmPin, static_cast<uint8_t>(-pwmVal));
  } else {
    digitalWrite(dirA, LOW);
    digitalWrite(dirB, LOW);
    ledcWrite(pwmPin, 0);
  }
}

void setMotorSpeeds(float leftVel, float rightVel) {
  int pwmL = static_cast<int>(constrain((leftVel / MAX_SPEED) * 255.0f, -255.0f, 255.0f));
  int pwmR = static_cast<int>(constrain((rightVel / MAX_SPEED) * 255.0f, -255.0f, 255.0f));

  applySingleMotor(ENA_PIN, IN1_PIN, IN2_PIN, pwmL);
  applySingleMotor(ENB_PIN, IN3_PIN, IN4_PIN, pwmR);
}

void stopMotors() {
  setMotorSpeeds(0.0f, 0.0f);
  isMoving = false;
}

void handleCmdVel(float linearX, float angularZ) {
  if (linearX == 0.0f && angularZ == 0.0f) {
    stopMotors();
    return;
  }

  // Kinematika 2 roda (Differential Drive)
  float vLeft = linearX - (angularZ * WHEELBASE * 0.5f);
  float vRight = linearX + (angularZ * WHEELBASE * 0.5f);

  setMotorSpeeds(vLeft, vRight);
  lastCmdTime = millis(); // Mulai atau perpanjang durasi gerak menjadi 1 detik dari saat ini
  isMoving = true;
}

#ifdef USE_MICROROS
void cmdVelCallback(const void *msgin) {
  const auto *twist = static_cast<const geometry_msgs__msg__Twist *>(msgin);
  handleCmdVel(twist->linear.x, twist->angular.z);
}
#endif

void setup() {
  Serial.begin(115200);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES);

  stopMotors();

#ifdef USE_MICROROS
  set_microros_serial_transports(Serial);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, nullptr, &allocator);
  rclc_node_init_default(&node, "esp32_diff_drive_node", "", &support);

  rclc_subscription_init_default(
      &subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "/cmd_vel");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &subscriber, &msg, &cmdVelCallback, ON_NEW_DATA);
#endif
}

void loop() {
#ifdef USE_MICROROS
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
#else
  // Uji cepat via Serial Monitor: kirim format "linear_x angular_z", misal: "0.25 0" atau "0 1.0"
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    float lin = 0.0f, ang = 0.0f;
    if (sscanf(line.c_str(), "%f %f", &lin, &ang) == 2) {
      handleCmdVel(lin, ang);
    }
  }
#endif

  // Hentikan otomatis setelah 1000 ms (1 detik) tanpa perintah baru
  if (isMoving && (millis() - lastCmdTime >= MOVE_DURATION_MS)) {
    stopMotors();
  }
}