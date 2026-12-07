#pragma once
// ---- Network ----
#define APN         "internet"                                  // your SIM's APN
#define SERVER_URL  "https://your-app.onrender.com/api/telemetry"
#define DEVICE_KEY  "change-me"                                 // must match server DEVICE_KEY
#define POST_MS     1000

// ---- EC200U (UART1) ----
#define MODEM_TX 17      // ESP TX -> EC200U RX
#define MODEM_RX 18
#define PIN_PWRKEY -1    // set a GPIO if your board needs PWRKEY pulsing

// ---- BTS7960 (EN = R_EN + L_EN tied) ----
#define L_RPWM 4
#define L_LPWM 5
#define L_EN   6
#define R_RPWM 7
#define R_LPWM 15
#define R_EN   16

// ---- Ultrasonic HC-SR04 (ECHO needs 5V->3.3V divider) ----
// order: front, right, back, left
const int US_TRIG[4] = {8, 10, 12, 14};
const int US_ECHO[4] = {9, 11, 13, 38};

// ---- VL53L0X (shared I2C, separate XSHUT) ----
#define I2C_SDA 47
#define I2C_SCL 48
#define TOF_XSHUT_L 41   // front-left  (-25 deg)
#define TOF_XSHUT_R 42   // front-right (+25 deg)

// ---- Others ----
#define PIN_SOIL  1      // ADC1
#define SOIL_DRY  3000   // raw in air  (calibrate)
#define SOIL_WET  1300   // raw in water (calibrate)
#define PIN_SERVO 40

// ---- Behaviour ----
#define OBST_CM   25     // stop if closer than this in direction of travel
#define WP_RADIUS 2.5    // metres
#define AUTO_SPEED 130
