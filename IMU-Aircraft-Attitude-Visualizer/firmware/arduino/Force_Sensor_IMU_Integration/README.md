# Force Sensor + IMU Integration

This is a separate add-on version. The original aircraft/IMU sketch remains unchanged.

## Step 1 — diagnostic
Upload `Force_Sensor_Diagnostic/Force_Sensor_Diagnostic.ino` alone, select ESP32S3 Dev Module, and open Serial Monitor at 115200 baud. Keep the sensor unloaded during the 1.5-second baseline capture, then press gently, hold and release it. A clear raw/mV change and `SIGNAL RESPONSE SEEN` indicates the GPIO15 analog input responds.

This does not prove Newton calibration. It only checks an analog voltage signal. It requires common GND and a GPIO15 signal in the 0–3.3 V range. Do not connect a 5 V signal. A bare load cell or HX711 digital interface requires an HX711-specific driver, not this ADC sketch.

## Step 2 — combined interface
Open `Doctor_Interface_Force_IMU/Doctor_Interface_Force_IMU.ino`. It carries a copy of the existing Waveshare board drivers and the existing 3D aircraft/IMU application. Repeated touch cycles through aircraft, IMU telemetry and force gauge. GPIO15 is the force analog input; QMI8658 sampling/filtering, 3D mesh, calibration and the original two screens remain in place.

## Step 3 — calibrate Newtons
Use Serial Monitor at 115200 baud with Newline ending:
- `Z`: no load — set zero/tare.
- Apply a known reference load, then send `C 10.0` for a known +10.0 N, or use the actual known signed force.
- `U`: clear calibration and return to raw ADC/mV mode.

The reading uses a zero + one-known-load linear scale, stored in RAM only. It resets on reboot. Verify a second known load before using the scale; an FSR can be nonlinear and may require multiple calibration points. Until calibrated the gauge shows `--.-` N and the raw ADC/mV so no uncalibrated voltage is mislabeled as force.

This is a research prototype, not a medical diagnostic or certified force instrument. The sketches are structurally checked but were not compiled/flashed on the physical board in this environment.
