#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Anchor settings
const int NUM_ANCHORS = 4;
const char* anchorIDs[NUM_ANCHORS] = {"A", "B", "C", "D"};
float anchorX[NUM_ANCHORS] = {0, 0, 100, 100};  // cm
float anchorY[NUM_ANCHORS] = {0, 50, 50, 0};    // cm

float rssiValues[NUM_ANCHORS] = {-100, -100, -100, -100}; // Initial RSSI

// Convert RSSI to distance (meters)
float rssiToDistance(int rssi) {
  rssi = constrain(rssi, -100, -30);  // clamp realistic RSSI range
  int txPower = -50;                  // RSSI at 1 meter (calibrate!)
  float n = 3.0;                      // Path-loss exponent (2–4 indoors)
  return pow(10.0, (txPower - rssi) / (10.0 * n));
}

// Trilateration using 3 anchors
bool trilaterate3(float x1, float y1, float r1,
                  float x2, float y2, float r2,
                  float x3, float y3, float r3,
                  float &x, float &y) {
  float A = 2 * (x2 - x1);
  float B = 2 * (y2 - y1);
  float C = r1 * r1 - r2 * r2 - x1 * x1 + x2 * x2 - y1 * y1 + y2 * y2;

  float D = 2 * (x3 - x2);
  float E = 2 * (y3 - y2);
  float F = r2 * r2 - r3 * r3 - x2 * x2 + x3 * x3 - y2 * y2 + y3 * y3;

  float denominator = (E * A - B * D);
  if (fabs(denominator) < 1e-6) return false;

  x = (C * E - F * B) / denominator;
  y = (C * D - A * F) / (B * D - A * E);
  return true;
}

// Multilateration using >=4 anchors (least squares)
bool multilaterate(int count, int indices[], float distances[], float &x, float &y) {
  if (count < 3) return false;

  float A[10][3]; // up to 10 anchors, col0=x, col1=y, col2=const
  float b[10];

  // Use anchor 0 as reference
  float x0 = anchorX[indices[0]];
  float y0 = anchorY[indices[0]];
  float r0 = distances[0];

  for (int i = 1; i < count; i++) {
    float xi = anchorX[indices[i]];
    float yi = anchorY[indices[i]];
    float ri = distances[i];

    A[i-1][0] = 2 * (xi - x0);
    A[i-1][1] = 2 * (yi - y0);
    A[i-1][2] = 0;

    b[i-1] = (r0 * r0 - ri * ri) - (x0 * x0 - xi * xi) - (y0 * y0 - yi * yi);
  }

  // Least squares for 2 unknowns
  float sumXX = 0, sumXY = 0, sumYY = 0;
  float sumXb = 0, sumYb = 0;

  for (int i = 1; i < count; i++) {
    sumXX += A[i-1][0] * A[i-1][0];
    sumXY += A[i-1][0] * A[i-1][1];
    sumYY += A[i-1][1] * A[i-1][1];

    sumXb += A[i-1][0] * b[i-1];
    sumYb += A[i-1][1] * b[i-1];
  }

  float det = sumXX * sumYY - sumXY * sumXY;
  if (fabs(det) < 1e-6) return false;

  x = (sumXb * sumYY - sumYb * sumXY) / det;
  y = (sumXX * sumYb - sumXY * sumXb) / det;

  return true;
}

// ESP-NOW Receive Callback
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  String id = "";
  for (int i = 0; i < len; i++) {
    id += (char)data[i];
  }

  int rssi = info->rx_ctrl->rssi;

  for (int i = 0; i < NUM_ANCHORS; i++) {
    if (id == anchorIDs[i]) {
      rssiValues[i] = rssi;
      Serial.printf("Anchor %s detected with RSSI = %d dBm\n", anchorIDs[i], rssi);
    }
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println(" ESP-NOW init failed");
    return;
  }

  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_max_tx_power(84); // Max = 84 (~+19.5 dBm)
  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("Receiver initialized (listening on channel 1)");
}

void loop() {
  delay(3000);  // Wait for RSSI updates

  Serial.println("\n=== Anchor Status ===");
  int validCount = 0;
  int validIndices[NUM_ANCHORS];
  float distances[NUM_ANCHORS];

  for (int i = 0; i < NUM_ANCHORS; i++) {
    if (rssiValues[i] > -90) {
      float dist = rssiToDistance(rssiValues[i]) * 100; // in cm
      Serial.printf("Anchor %s: RSSI = %.1f dBm → Dist = %.2f cm\n", anchorIDs[i], rssiValues[i], dist);
      validIndices[validCount] = i;
      distances[validCount] = dist;
      validCount++;
    } else {
      Serial.printf("Anchor %s: No signal\n", anchorIDs[i]);
    }
  }

  if (validCount < 3) {
    Serial.println("Not enough anchors for trilateration\n");
    return;
  }

  float x, y;
  bool success = false;

  if (validCount >= 4) {
    // Use multilateration with all available anchors
    success = multilaterate(validCount, validIndices, distances, x, y);
  } else {
    // Fallback: use trilateration with first 3 anchors
    success = trilaterate3(
      anchorX[validIndices[0]], anchorY[validIndices[0]], distances[0],
      anchorX[validIndices[1]], anchorY[validIndices[1]], distances[1],
      anchorX[validIndices[2]], anchorY[validIndices[2]], distances[2],
      x, y
    );
  }

  if (success) {
    Serial.printf("Estimated Position: X = %.2f cm, Y = %.2f cm\n", x, y);
  } else {
    Serial.println("Position calculation failed");
  }

  Serial.println("=========================\n");
}