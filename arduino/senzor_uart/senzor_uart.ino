// Sharp GP2Y0A21YK0F -> Arduino UNO -> Raspberry Pi Zero 2W
// UART spre RPi: SoftwareSerial 9600 baud, pin 3 (TX) prin divizor 1k/2k in GPIO15
// Iesire spre RPi: "xx.xx\n" in cm senzor; NIMIC in afara domeniului (RPi -> stale -> u = 0)
// Debug USB 115200: "d=xx.xx adc=xxx.x"
//
// Referinta ADC interna 1.1 V: pe cursa pistonului (35..56 cm) senzorul da 0.59..0.88 V,
// deci 1 LSB = 1.07 mV in loc de 4.88 mV. Saturare sub ~27 cm.

#include <SoftwareSerial.h>

const int   PIN_SENZOR = A0;
SoftwareSerial piSerial(2, 3);            // RX=2, TX=3

const float VREF    = 1.100;              // INLOCUIESTE cu tensiunea masurata pe pinul AREF
const int   N       = 32;                 // esantioane pe fereastra
const int   TAIE    = 8;                  // se arunca 8 jos + 8 sus; media pe cele 16 din mijloc
const unsigned long FEREASTRA_US = 38000; // ~ o perioada de masura a senzorului
const float ALPHA   = 0.5;                // EMA (~45 ms pe ciclu -> tau ~ 65 ms)
const int   ADC_SAT = 1015;               // langa capatul de scala -> obiect prea aproape
const float D_MIN = 10.0, D_MAX = 80.0;   // domeniul util al senzorului

int   s[N];
float ema = NAN;

void sortInt(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int k = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
}

// medie trunchiata pe N esantioane distribuite pe fereastra; -1 la saturare
float citesteADC() {
  const unsigned long dt = FEREASTRA_US / N;
  unsigned long t0 = micros();
  for (int i = 0; i < N; i++) {
    while (micros() - t0 < (unsigned long)i * dt) { }
    s[i] = analogRead(PIN_SENZOR);
  }
  sortInt(s, N);
  if (s[N / 2] >= ADC_SAT) return -1.0;
  long suma = 0;
  for (int i = TAIE; i < N - TAIE; i++) suma += s[i];
  return suma / (float)(N - 2 * TAIE);
}

void setup() {
  Serial.begin(115200);
  piSerial.begin(9600);
  analogReference(INTERNAL);              // 1.1 V; pinul AREF ramane nelegat
  for (int i = 0; i < 20; i++) { analogRead(PIN_SENZOR); delay(2); }   // stabilizare AREF
}

void loop() {
  float adc = citesteADC();
  float d = NAN;
  if (adc > 0) {
    float v = adc * VREF / 1024.0;
    d = 29.988 * pow(v, -1.173);
  }

  if (isnan(d) || d < D_MIN || d > D_MAX) {   // in afara domeniului: nu trimite nimic
    ema = NAN;
    Serial.print("invalid adc="); Serial.println(adc, 1);
    return;
  }

  ema = isnan(ema) ? d : ALPHA * d + (1.0 - ALPHA) * ema;

  piSerial.print(ema, 2);
  piSerial.print('\n');

  Serial.print("d="); Serial.print(ema, 2);
  Serial.print(" adc="); Serial.println(adc, 1);
}
