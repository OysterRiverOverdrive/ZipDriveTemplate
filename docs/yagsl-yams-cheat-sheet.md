# YAGSL & YAMS Swerve Drive Reference Cheat Sheet

This reference documents the core unit conventions, coordinate frames, hardware constants, and tuning rules of thumb for Yet Another Generic Swerve Library (YAGSL) and Yet Another Mechanism System (YAMS).

---

## 1. Unit Conventions Matrix

A frequent source of swerve bugs is unit mismatch across libraries (raw REVLib vs. WPILib vs. YAGSL/YAMS).

| Parameter | Configuration Location | Expected Unit | What Breaks If Wrong |
| :--- | :--- | :--- | :--- |
| **Azimuth Setpoint** | Internal / `SparkWrapper.setPosition` | **Full Rotations** ($1.0 = 360^\circ$) | Setpoints in radians ($2\pi$) or degrees ($360$) command massive over-rotation. |
| **Azimuth PID Wrapping** | Continuous wrapping range | **$[-0.5, +0.5]$ Rotations** ($-180^\circ$ to $+180^\circ$) | Default wrapping off or wrong range causes wheels to spin full turns instead of taking shortest path. |
| **Azimuth P Gain (`angle.p`)** | `modules/pidfproperties.json` | **Duty Cycle / Rotation** (typically **$20 - 40$**) | Values carried over from radian-based templates ($P = 1.0$) cannot overcome carpet friction; wheels never steer. |
| **Azimuth D Gain (`angle.d`)** | `modules/pidfproperties.json` | **Duty Cycle / (Rot/s)** (typically **$0.1 - 0.4$**) | $D = 0$ causes overshoot and ring-down oscillation at high P; $D > 1.0$ causes violent jitter. |
| **Drive Wheel Diameter** | `modules/physicalproperties.json` | **Inches** ($3.0$ or $4.0$) | Entering meters ($0.0762$) or radius ($1.5$) causes severe odometry scaling and velocity runaway. |
| **Drive Gear Ratio** | `modules/physicalproperties.json` | **Reduction Ratio ($X:1$)** (e.g., $5.08$) | Leaving ratio at $1.0$ distorts wheel speed calculations and theoretical feedforward ($kV$). |
| **Azimuth Gear Ratio** | `modules/physicalproperties.json` | **Reduction Ratio ($X:1$)** (e.g., $94.24$) | Leaving ratio at $1.0$ on a NEO 550 causes motor conversion factors and simulation to be completely wrong. |
| **Module Coordinates** | `modules/<module>.json` (`location`) | **Inches from chassis center** | Entering meters ($0.33$) makes the robot think its trackwidth is $< 1$ inch, commanding astronomical angular speeds. |
| **Absolute Encoder Offset** | `modules/<module>.json` (`absoluteEncoderOffset`) | **Degrees** ($-360^\circ$ to $+360^\circ$) | Entering rotations ($0.25$) or raw ticks ($1024$) leads to misaligned wheels that fight each other. |

---

## 2. Encoders & REV Through Bore

### Attachment Modes
1. **`revthroughbore_attached`**:
   - The encoder's 6-pin ribbon cable connects directly to the SPARK MAX data port via the REV Absolute Encoder Adapter board.
   - SPARK MAX reads the absolute signal via PWM duty cycle.
   - YAGSL automatically sets `cfg.absoluteEncoder.positionConversionFactor(1.0)`, so raw readings from `spark.getAbsoluteEncoder().getPosition()` are in the range **$[0.0, 1.0)$ rotations**.
2. **`dio`**:
   - The encoder's 3-pin PWM output connects to a RoboRIO Digital I/O (DIO) channel.
   - Read by WPILib `DutyCycleEncoder`, reporting in $[0.0, 1.0)$ rotations.

### Offset Application
- In YAGSL, `absoluteEncoderOffset` is specified in **Degrees**.
- YAGSL converts degrees to rotations internally:
  $$\text{Offset}_{\text{rot}} = \frac{\text{Offset}_{\text{deg}}}{360}$$
- For attached encoders, YAMS programs this directly into the SPARK MAX configuration using `absoluteEncoder.zeroOffset(...)`.

### Zeroing Procedure
1. Place the robot on a cart or blocks with wheels free to spin.
2. Manually align all 4 wheels straight forward (ensure all drive bevel gears face the documented side, typically robot-left or robot-right depending on module build).
3. Read the absolute encoder angles via REV Hardware Client or NetworkTables (`SmartDashboard` / `AdvantageScope`).
4. Enter the measured angle in degrees directly into `absoluteEncoderOffset` in each module's JSON file (`frontleft.json`, `frontright.json`, etc.).
5. If all 4 offsets are `0.0`, the encoders have **never been calibrated**.

---

## 3. Stiction, Friction & Azimuth PID Tuning

### The Stiction Problem
On a REV MAXSwerve module:
- Steering motor: **NEO 550** (high free speed $\approx 11{,}000\text{ RPM}$, low stall torque $\approx 0.097\text{ N}\cdot\text{m}$).
- Gearbox reduction: **94.24:1** planetary and spur reduction.
- Floor contact: Solid polyurethane or nitrile tread pressing into competition carpet.
- Overcoming static friction (stiction) to turn the module on carpet requires roughly **$1.0\text{ V} - 1.5\text{ V}$** ($\approx 8\% - 12\%$ duty cycle).

### Math Comparison: Radian Gains vs. Rotation Gains

| Parameter | Radian Basis (Old Template) | Rotation Basis (YAGSL/YAMS) |
| :--- | :--- | :--- |
| **Unit Scale** | $1\text{ radian} \approx 57.3^\circ$ | $1\text{ rotation} = 360^\circ$ |
| **Error at $30^\circ$** | $\frac{30}{57.3} \approx 0.524\text{ rad}$ | $\frac{30}{360} \approx 0.0833\text{ rot}$ |
| **Output with $P = 1.0$** | $0.524 \times 12\text{ V} \approx 6.3\text{ V}$ (moves) | $0.0833 \times 12\text{ V} \approx 1.0\text{ V}$ (**stalled by stiction**) |
| **Error at $10^\circ$** | $\frac{10}{57.3} \approx 0.175\text{ rad}$ | $\frac{10}{360} \approx 0.0278\text{ rot}$ |
| **Output with $P = 1.0$** | $0.175 \times 12\text{ V} \approx 2.1\text{ V}$ (moves) | $0.0278 \times 12\text{ V} \approx 0.33\text{ V}$ (**completely dead**) |
| **Output with $P = 30.0$** | N/A | $0.0278 \times 30 \times 12\text{ V} \approx 10.0\text{ V}$ (**snappy response**) |

### Recommended Starting Gains (REV MAXSwerve NEO 550)
```json
"angle": {
  "p": 30.0,
  "i": 0.0,
  "d": 0.25,
  "f": 0.0,
  "iz": 0.0
}
```
- If wheels oscillate rapidly around setpoint: decrease $P$ (try $20.0 - 25.0$) or slightly increase $D$ ($0.3$).
- If wheels are sluggish or stall on small corrections: increase $P$ ($35.0 - 40.0$).

---

## 4. Hardware Ratios & Physical Constants Reference

### REV MAXSwerve
- **Wheel Diameter:** $3.0\text{ in}$ ($0.0762\text{ m}$)
- **Azimuth Gear Ratio:** **94.24:1** (NEO 550) or **46.42:1** (High-Speed variant)
- **Drive Gear Ratios:**
  - 12T Pinion (Slow): **5.50:1**
  - 13T Pinion (Standard): **5.08:1**
  - 14T Pinion (Fast): **4.71:1**

### SDS (Swerve Drive Specialties) MK4 / MK4i
- **Wheel Diameter:** $4.0\text{ in}$ ($0.1016\text{ m}$)
- **Azimuth Gear Ratio:**
  - MK4: **12.8:1**
  - MK4i: **150/7:1 ($\approx 21.43:1$)**
- **Drive Gear Ratios:**
  - L1: **8.14:1**
  - L2: **6.75:1**
  - L3: **6.12:1**
  - L4: **5.14:1**

### WCP (WestCoast Products) SwerveX / X2
- **Wheel Diameter:** $4.0\text{ in}$ ($0.1016\text{ m}$)
- **Azimuth Gear Ratio:** **10.29:1** or **13.37:1**
- **Drive Gear Ratios:** **5.5:1** to **7.8:1** depending on pinion/spur selection

---

## 5. Gyro Polarity & Kinematics Coordinate System

WPILib kinematics follows the **NWU (North-West-Up)** convention:
- Forward ($+X$): Towards the opposing alliance wall
- Left ($+Y$): Towards the robot's left side
- Rotation ($+\theta$): **Counter-Clockwise (CCW) is positive**

### Sensor Polarity Table

| Gyro Sensor | Native Polarity | Inversion Setting Needed |
| :--- | :--- | :--- |
| **NavX (AHRS)** | **Clockwise (CW) is positive** from `getAngle()` / `getYaw()` | **Must be inverted!** Set `gyroInvert: true` in JSON, or pass `-m_gyro.getAngle()` in `withGyro(...)`. |
| **CTRE Pigeon 2** | **Counter-Clockwise (CCW) is positive** | Do not invert. Set `gyroInvert: false`. |
| **ADIS16470** | **Counter-Clockwise (CCW) is positive** | Do not invert. Set `gyroInvert: false`. |

### Diagnostic Check
1. Place robot on a cart and view the gyro angle on SmartDashboard.
2. Rotate the chassis **counter-clockwise** by hand.
3. The displayed angle **must increase**. If it decreases, gyro polarity is reversed.
4. *Symptom of inverted gyro:* The robot drives normally in robot-oriented mode, but in field-oriented mode it spins out of control or turns the wrong way when translating.

---

## 6. Common Gotchas & Code Traps

1. **`custom` Gyro Returns `null` on `devices.gyro()`:**
   - In `swervedrive.json`, setting `"type": "custom"` instructs `SwerveParser` not to instantiate a gyro device.
   - Consequently, `devices.gyro()` inside `createSwerveDriveDevices(cfg)` returns `null`.
   - **Fix:** Do not cast `devices.gyro()` to `AHRS` or `Pigeon2`. Maintain your own gyro field (`m_gyro`) and pass it via `cfg.withGyro(...)`.
2. **Wheels Snap to $0^\circ$ When Releasing Sticks:**
   - When joystick values reach zero deadband, `toSwerveModuleStates()` receives `ChassisSpeeds(0, 0, 0)`, which defaults target module angles to $0^\circ$.
   - If wheels were not steering while driving (due to low $P$), they will suddenly snap to $0^\circ$ upon releasing sticks.
   - Configure heading hold or deadband handling in drive subsystem.
3. **Meters vs. Inches in JSON:**
   - All YAGSL JSON physical dimensions (`location.front`, `location.left`, `diameter`) are in **inches**, not meters.
4. **Spotless Formatting & Sources JARs:**
   - Run `./gradlew spotlessApply` before pushing code.
   - Run `./gradlew downloadSources` to pull source JARs for YAGSL, YAMS, REVLib, and CTRE into the local Gradle cache for IDE navigation.
