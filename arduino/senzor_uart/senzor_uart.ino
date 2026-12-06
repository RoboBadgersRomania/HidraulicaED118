#include <SoftwareSerial.h>

const int sensorPin = A0;
SoftwareSerial piSerial(2, 3); // RX=2, TX=3

const float ALPHA = 0.40;
float ema = NAN;

void sortInt(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int k = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
}

float readDistanceInstant() {
  int samples[9];

  for (int i = 0; i < 9; i++) {
    samples[i] = analogRead(sensorPin);
  }

  sortInt(samples, 9);
  int medianRaw = samples[4];

  float v = (medianRaw) * (5.0 / 1023.0);
  if (v < 0.4) v = 0.4;
  return 29.988 * pow(v, -1.173);
}

void setup() {
  Serial.begin(115200);
  piSerial.begin(9600);
}

void loop() {
  float distRaw = readDistanceInstant();

  if (isnan(ema)) {
    ema = distRaw;
  } else {
    ema = ALPHA * distRaw + (1.0 - ALPHA) * ema;
  }

  piSerial.print(ema, 1);
  piSerial.print('\n');

  Serial.print("Realtime Dist: ");
  Serial.print(ema, 1);
  Serial.println(" cm");

  delay(20);
}
