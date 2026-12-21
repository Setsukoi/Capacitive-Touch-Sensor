#include <Arduino.h>
#include <CapacitiveSensor.h>
#include <math.h>

const int N = 6;
const int READS = 30;
const int BASE_SAMPLES = 80;
const int CAL_SAMPLES = 40;
const int TEST_SAMPLES = 100;

const int PREP_TIME = 5;  // Preparation time in seconds

CapacitiveSensor sensors[N] = {
  CapacitiveSensor(4, 2),
  CapacitiveSensor(4, 3),
  CapacitiveSensor(4, 6),
  CapacitiveSensor(4, 7),
  CapacitiveSensor(4, 8),
  CapacitiveSensor(4, 9)
};

const float x[N] = {
  0, 200, 400, 600, 800, 1000
};

float baseline[N];
float response[N];
float gain[N] = {1, 1, 1, 1, 1, 1};

float threshold = 10;


// =====================================
// 1. Countdown
// =====================================

void countdown() {
  for (int t = PREP_TIME; t > 0; t--) {
    Serial.print(F("Starting in "));
    Serial.println(t);
    delay(1000);
  }
}


// =====================================
// 2. Read six electrodes
// =====================================

bool readSensors(float values[]) {
  for (int i = 0; i < N; i++) {
    long reading = sensors[i].capacitiveSensorRaw(READS);

    if (reading < 0) {
      return false;
    }

    values[i] = reading;
  }

  return true;
}


// =====================================
// 3. Automatic baseline
// =====================================

bool calibrateBaseline() {
  Serial.println(F("BASELINE: Keep hands away."));
  countdown();

  Serial.println(F("Measuring baseline..."));

  float sum[N] = {0};
  float sumMean = 0;
  float sumM2 = 0;
  int count = 0;

  for (int attempt = 0;
       attempt < BASE_SAMPLES * 3 && count < BASE_SAMPLES;
       attempt++) {

    float values[N];

    if (readSensors(values)) {
      count++;

      float total = 0;

      for (int i = 0; i < N; i++) {
        sum[i] += values[i];
        total += values[i];
      }

      // Running variance of total baseline
      float d = total - sumMean;
      sumMean += d / count;
      sumM2 += d * (total - sumMean);
    }

    delay(20);
  }

  if (count < BASE_SAMPLES) {
    Serial.println(F("BASELINE_FAILED"));
    return false;
  }

  for (int i = 0; i < N; i++) {
    baseline[i] = sum[i] / count;

    Serial.print(F("E"));
    Serial.print(i + 1);
    Serial.print(F("_baseline,"));
    Serial.println(baseline[i], 2);
  }

  float noiseSD = sqrt(max(0.0f, sumM2 / (count - 1)));

  threshold = max(10.0f, 3.0f * noiseSD);

  Serial.print(F("Noise_SD,"));
  Serial.println(noiseSD, 2);

  Serial.print(F("Threshold,"));
  Serial.println(threshold, 2);

  Serial.println(F("BASELINE_COMPLETE"));

  return true;
}


// =====================================
// 4. Automatic channel calibration
// =====================================

bool calibrateChannels() {

  for (int channel = 0; channel < N; channel++) {

    Serial.println();
    Serial.print(F("Touch E"));
    Serial.print(channel + 1);
    Serial.println(F(" centre and hold."));

    countdown();

    Serial.println(F("Measuring channel..."));

    float sum = 0;
    int count = 0;

    for (int attempt = 0;
         attempt < CAL_SAMPLES * 3 && count < CAL_SAMPLES;
         attempt++) {

      float values[N];

      if (readSensors(values)) {
        sum += values[channel] - baseline[channel];
        count++;
      }

      delay(20);
    }

    if (count < CAL_SAMPLES) {
      Serial.println(F("CHANNEL_READ_FAILED"));
      return false;
    }

    response[channel] = sum / count;

    if (response[channel] <= 5.0f) {
      Serial.println(F("CHANNEL_SIGNAL_TOO_LOW"));
      return false;
    }

    Serial.print(F("E"));
    Serial.print(channel + 1);
    Serial.print(F("_response,"));
    Serial.println(response[channel], 2);

    Serial.println(F("CHANNEL_COMPLETE"));
    Serial.println(F("Release finger."));
    delay(2000);
  }

  // Calculate reference response
  float reference = 0;

  for (int i = 0; i < N; i++) {
    reference += response[i];
  }

  reference /= N;

  Serial.println(F("electrode,response,gain"));

  for (int i = 0; i < N; i++) {
    gain[i] = reference / response[i];

    Serial.print(F("E"));
    Serial.print(i + 1);
    Serial.print(",");
    Serial.print(response[i], 2);
    Serial.print(",");
    Serial.println(gain[i], 4);
  }

  Serial.println(F("CHANNEL_CALIBRATION_COMPLETE"));

  return true;
}


// =====================================
// 5. Baseline subtraction
// =====================================

void getSignals(float values[], float signal[]) {
  for (int i = 0; i < N; i++) {
    signal[i] = max(0.0f, values[i] - baseline[i]);
  }
}


// =====================================
// 6. Method A: Global Centroid
// =====================================

float globalCentroid(float signal[]) {
  float sum = 0;
  float weighted = 0;

  for (int i = 0; i < N; i++) {
    sum += signal[i];
    weighted += signal[i] * x[i];
  }

  if (sum <= 0) return -1;

  return weighted / sum;
}


// =====================================
// 7. Method B: Local Centroid
// =====================================

float localCentroid(float signal[]) {
  int peak = 0;

  for (int i = 1; i < N; i++) {
    if (signal[i] > signal[peak]) {
      peak = i;
    }
  }

  float sum = 0;
  float weighted = 0;

  // Strongest electrode and its neighbours
  for (int i = 0; i < N; i++) {
    if (abs(i - peak) <= 1) {
      sum += signal[i];
      weighted += signal[i] * x[i];
    }
  }

  if (sum <= 0) return -1;

  return weighted / sum;
}


// =====================================
// 8. Method C: Local + Channel Calibration
// =====================================

float calibratedCentroid(float signal[]) {
  float corrected[N];

  for (int i = 0; i < N; i++) {
    corrected[i] = signal[i] * gain[i];
  }

  return localCentroid(corrected);
}


// =====================================
// 9. Touch detection
// =====================================

bool touchDetected(float signal[]) {
  float sum = 0;

  for (int i = 0; i < N; i++) {
    sum += signal[i];
  }

  return sum > threshold;
}


// =====================================
// 10. Automatic RMSE measurement
// =====================================

bool measurePosition(int truePosition,
                     float mseResult[],
                     int &valid) {

  Serial.println();

  Serial.print(F("Place finger at position: "));
  Serial.println(truePosition);

  countdown();

  Serial.print(F("MEASURE_START,"));
  Serial.println(truePosition);

  Serial.println(
    F("true_position,global,local,local_calibrated")
  );

  float squaredError[3] = {0};
  float errorSum[3] = {0};

  valid = 0;

  int readErrors = 0;
  int noTouch = 0;

  for (int k = 0; k < TEST_SAMPLES; k++) {

    float values[N];
    float signal[N];

    if (!readSensors(values)) {
      readErrors++;
      delay(20);
      continue;
    }

    getSignals(values, signal);

    if (!touchDetected(signal)) {
      noTouch++;
      delay(20);
      continue;
    }

    float positions[3];

    positions[0] = globalCentroid(signal);
    positions[1] = localCentroid(signal);
    positions[2] = calibratedCentroid(signal);

    for (int m = 0; m < 3; m++) {
      float error = positions[m] - truePosition;

      squaredError[m] += error * error;
      errorSum[m] += error;
    }

    valid++;

    // Output individual measurements
    Serial.print(truePosition);

    for (int m = 0; m < 3; m++) {
      Serial.print(",");
      Serial.print(positions[m], 2);
    }

    Serial.println();

    delay(20);
  }

  Serial.println(F("RESULT_START"));

  Serial.print(F("Position,"));
  Serial.println(truePosition);

  Serial.print(F("Valid_samples,"));
  Serial.println(valid);

  Serial.print(F("Read_errors,"));
  Serial.println(readErrors);

  Serial.print(F("No_touch,"));
  Serial.println(noTouch);

  if (valid == 0) {
    Serial.println(F("NO_VALID_DATA"));
    Serial.println(F("MEASURE_END"));
    return false;
  }

  float rmse[3];

  for (int m = 0; m < 3; m++) {
    mseResult[m] = squaredError[m] / valid;
    rmse[m] = sqrt(mseResult[m]);
  }

  Serial.println(F("Method,RMSE,Bias"));

  Serial.print(F("Global,"));
  Serial.print(rmse[0], 2);
  Serial.print(",");
  Serial.println(errorSum[0] / valid, 2);

  Serial.print(F("Local,"));
  Serial.print(rmse[1], 2);
  Serial.print(",");
  Serial.println(errorSum[1] / valid, 2);

  Serial.print(F("Local_Calibrated,"));
  Serial.print(rmse[2], 2);
  Serial.print(",");
  Serial.println(errorSum[2] / valid, 2);

  if (rmse[0] > 0) {
    Serial.print(F("Total_reduction_percent,"));
    Serial.println(
      100.0f * (rmse[0] - rmse[2]) / rmse[0], 2
    );
  }

  Serial.println(F("MEASURE_END"));

  return true;
}


// =====================================
// 11. Entire automatic experiment
// =====================================

void setup() {

  Serial.begin(9600);
  delay(2000);

  Serial.println(F("AUTOMATIC SLIDER EXPERIMENT"));

  // Step 1: Baseline
  if (!calibrateBaseline()) {
    Serial.println(F("Experiment stopped."));
    return;
  }

  // Step 2: Channel calibration
  if (!calibrateChannels()) {
    Serial.println(F("Experiment stopped."));
    return;
  }

  // Step 3: Position testing
  Serial.println();
  Serial.println(F("Starting position tests."));

  float summary[11][3];
  bool success[11];
  int counts[11];

  for (int i = 0; i < 11; i++) {
    int position = i * 100;

    success[i] = measurePosition(
      position, summary[i], counts[i]
    );

    Serial.println(F("Release finger."));
    delay(2000);
  }

  // Step 4: Final summary
  Serial.println();
  Serial.println(F("FINAL_SUMMARY"));

  Serial.println(
    F("Position,Global_RMSE,Local_RMSE,Calibrated_RMSE,Valid")
  );

  for (int i = 0; i < 11; i++) {

    Serial.print(i * 100);

    if (success[i]) {

      for (int m = 0; m < 3; m++) {
        Serial.print(",");
        Serial.print(sqrt(summary[i][m]), 2);
      }

      Serial.print(",");
      Serial.println(counts[i]);

    } else {
      Serial.println(F(",NA,NA,NA,0"));
    }
  }

  Serial.println(F("EXPERIMENT_COMPLETE"));
}


// =====================================
// 12. Stop after experiment
// =====================================

void loop() {
  delay(1000);
}