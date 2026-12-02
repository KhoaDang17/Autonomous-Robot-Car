# Algorithms, Sensor Fusion & Behavior Tree

This document provides a complete mathematical and algorithmic walkthrough of the **Autonomous 4WD Mecanum Robot Car**, covering its perception filters, multisensor fusion, **VFH-lite (Vector Field Histogram-lite)** obstacle avoidance, Mecanum kinematics, 9-DOF IMU closed-loop control, and **Behavior Tree / Finite State Machine (FSM)** decision architecture.

---

## 1. End-to-End Perception–Planning–Control Pipeline

```mermaid
flowchart LR
    subgraph P["1. Perception (ESP32-C6)"]
        L["RPLiDAR C1 Driver<br/>5-byte Resync + 72x5° Bins<br/>2nd-Min + Thin-Object Filter"]
        U["3x HC-SR04 ISR Driver<br/>L->R->C (35 ms) + Median-3<br/>+ Hardware Emergency Bypass"]
    end

    subgraph F["2. Fusion & Spatial Modeling (100 Hz)"]
        INF["Asymmetric LiDAR Inflation<br/>Left: 165 mm | Right: 135 mm"]
        MIN["Frame-Aligned Min() Fusion<br/>US Center +160 mm, Side +110 mm"]
        BOX["Rectangular Swept Collision Box<br/>x in [-160, +130] mm, y > 0"]
    end

    subgraph D["3. Decision & Planning (100 Hz)"]
        VFH["VFH-Lite Gap Finder<br/>Forward 240° + Wide-Valley Clamp<br/>& 360° Escape Scoring"]
        BT["Priority Behavior Tree /<br/>9-State Navigation FSM"]
    end

    subgraph C["4. Low-Level Control (Arduino Uno, 100 Hz)"]
        IMU["Grove IMU 9-DOF<br/>Gyro Z + AK09918<br/>Complementary Filter"]
        PD["PD Heading Hold (Kp=3.0, Kd=0.2)<br/>Closed-Loop Turn (Kp=2.5, ±1.5°)"]
        MK["Mecanum Inverse Kinematics<br/>+ Saturation Scaling -> STC8"]
    end

    L --> INF --> MIN
    U --> MIN
    U -. "Direct Bypass (<15 cm)" .-> BT
    MIN --> BOX --> VFH --> BT
    BT -- "UART1 19200 bps<br/>V / R / S" --> PD
    IMU --> PD --> MK
```

---

## 2. Perception Algorithms

### 2.1 RPLiDAR C1 Protocol FSM & Dual-Confirmation Thin-Object Filter (`lib/LidarSensor/`)

The **SLAMTEC RPLiDAR C1** streams continuous 5-byte measurement packets at **460,800 bps** (~10 Hz revolution rate, ~500 points/rev).

1. **12-State Non-Blocking Startup & Auto-Recovery FSM**:
   - Startup executes `STOP (0xA5 0x25)` $\rightarrow$ wait `20 ms` $\rightarrow$ `GET_HEALTH (0xA5 0x52)` $\rightarrow$ match 7-byte descriptor `{A5 5A 03 00 00 00 06}` $\rightarrow$ read 3-byte body.
   - If health status is `2` (Protection Stop) or descriptor times out, the driver issues `RESET (0xA5 0x40)` and waits `600 ms` per SLAMTEC protocol rev 2.8.
   - Otherwise, it issues `SCAN (0xA5 0x20)`, matches `{A5 5A 05 00 00 40 81}`, and enters `FSM_STREAMING`.
   - A stream watchdog triggers automatic recovery (`FSM_BACKOFF_WAIT` $\rightarrow$ restart) if no valid packet arrives within `3500 ms` during motor spin-up or `1000 ms` once streaming.

2. **5-Byte Packet Verification & Byte-by-Byte Sliding Resync**:
   Every standard scan packet `p[0..4]` is validated using its embedded framing check bits:
   - Start flag $S = \text{bit}_0(p[0])$ and inverted start flag $\bar{S} = \text{bit}_1(p[0])$ must satisfy $S \neq \bar{S}$.
   - Check bit $C = \text{bit}_0(p[1])$ must satisfy $C = 1$.
   - If invalid, the driver shifts the 5-byte window left by 1 byte (`resync_count++`) rather than discarding large blocks, resynchronizing within milliseconds on noisy UART frames.
   - Valid points are decoded as:
     $$\text{quality} = p[0] \gg 2, \qquad \theta_{\text{raw}} = \frac{(p[2] \ll 7) \mid (p[1] \gg 1)}{64.0}\text{ deg}, \qquad d_{\text{mm}} = \frac{(p[4] \ll 8) \mid p[3]}{4.0}\text{ mm}$$
   - Points are rejected if `dist_q2 == 0`, `quality < 5` (tuned down from 10 to detect matte-black and stainless-steel chair legs), `d < 50 mm` (optical blind zone), or `d > 4000 mm` (avoidance horizon).
   - Angles are mapped into robot frame $[-180^\circ, +180^\circ)$ (`0°` = front, `-` Left, `+` Right) and binned into **72 polar sectors** of `5°` each (`sector 36 = 0°`).

3. **Double-Buffered Polar Sector Filtering (Noise Rejection vs. Thin Chair Legs)**:
   When a new revolution starts (`S == 1`, minimum `30` raw points), each sector $i \in [0, 71]$ tracks `work_min1_mm[i]` (closest), `work_min2_mm[i]` (2nd closest), and `work_hits[i]` (hit count):
   - **Case `hits >= 2`**: Publish `work_min2_mm[i]` (the **2nd-smallest distance**). This eliminates isolated single-ray dust/specular glints without blurring real obstacle edges.
   - **Case `hits == 1`** *(thin 2–3 cm chair leg at 0.7–1.2 m)*: Confirm the single hit is real (not transient noise) if **either**:
     - **(a) Cross-sector neighbor agreement**: Adjacent sector $i \pm 1$ in the current scan also has $\ge 1$ hit within `LIDAR_THIN_OBJ_TOL_MM = 180 mm`; **OR**
     - **(b) Temporal persistence**: Sector $i$ or $i \pm 1$ in the *previous* 360° revolution had a hit within `180 mm`.
     If confirmed, publish `work_min1_mm[i]`; otherwise publish `4000 mm` (clear).
   - **Case `hits == 0`**: Publish `4000 mm` (clear).
   - The finished 72-float array is swapped into `published_scan` inside a brief spinlock critical section, and consumers reject scans older than `500 ms`.

---

### 2.2 Non-Blocking ISR HC-SR04 Ultrasonic Array (`lib/UltrasonicSensor/`)

Traditional `pulseIn()` calls block the CPU for up to 25 ms per sensor, which would overflow the 460,800 bps RPLiDAR UART buffer on a single-core ESP32-C6. Instead, the driver uses:

1. **Hardware Edge Interrupts (`IRAM_ATTR`)**:
   - All three `ECHO` pins (`GPIO 2, 6, 20`) use `CHANGE` interrupts. On rising edge, `rise_us = micros()`; on falling edge, `pulse_us = now_us - rise_us` and `echo_ready = true`.
   - Distance is computed as $d_{\text{cm}} = \frac{\text{pulse\_us} \times 0.0343}{2}$ (speed of sound $343\text{ m/s}$ divided by 2 for round-trip flight).
   - Readings outside `[2.0, 350.0] cm` or exceeding `ULTRASONIC_TIMEOUT_US = 22000 us` (~377 cm) are mapped to `350.0 cm` (clear space), avoiding false `0 cm` emergency stops in open rooms.
2. **Acoustic Cross-Talk Avoidance (L $\rightarrow$ R $\rightarrow$ C Round-Robin)**:
   - Sensors fire one at a time every **`35 ms`** (`105 ms` full cycle) in the order **Left (`-60°`) $\rightarrow$ Right (`+60°`) $\rightarrow$ Center (`0°`)**, maximizing physical angular separation (`120°`) between consecutive pings so residual acoustic echoes dissipate.
3. **3-Sample Sliding Median Filter**:
   - Rejects single-ping spurious glitches while reacting fast after turns: when only 2 samples exist post-reset, it uses `min(s0, s1)` conservatively; once 3 samples exist, it outputs `median(s0, s1, s2)`.
   - Readings older than `250 ms` are marked stale (`fresh[i] = false`).
4. **Low-Latency Direct Emergency Bypass (`emergency_close`)**:
   - Independently of the ~100 ms LiDAR revolution period, `getUltrasonicData()` sets `emergency_close = true` whenever the **Center** sensor reads `< 150 mm` (from front bumper) **OR** both **Left and Right** sensors simultaneously read `< 140 mm`.

---

## 3. Multisensor Fusion & Spatial Geometry (`lib/NavigationLogic/`)

### 3.1 Asymmetric Configuration-Space Obstacle Inflation

To convert the robot into a point-mass for angular gap finding, every LiDAR obstacle within `D_AVOID_MM = 960 mm` is angularly dilated in `inflated_mm[]` according to the **asymmetric chassis half-widths**:
- Passing to the **Right (`+off` sectors)** of an obstacle puts the robot's wider **Left flank** (`120 + 45 = 165 mm`) adjacent to it:
  $$k_{\text{pos}}(d) = \operatorname{clamp}\!\left(\left\lceil \frac{\arcsin\!\left(\frac{165}{\max(d,\, 165)}\right) \cdot \frac{180}{\pi}}{5^\circ} \right\rceil,\; 1,\; 14\right)$$
- Passing to the **Left (`-off` sectors)** of an obstacle puts the robot's narrower **Right flank** (`90 + 45 = 135 mm`) adjacent to it:
  $$k_{\text{neg}}(d) = \operatorname{clamp}\!\left(\left\lceil \frac{\arcsin\!\left(\frac{135}{\max(d,\, 135)}\right) \cdot \frac{180}{\pi}}{5^\circ} \right\rceil,\; 1,\; 14\right)$$

For each neighbor offset `off` $\in [-k_{\text{neg}}, +k_{\text{pos}}]$, `inflated_mm[(i + off) mod 72] = min(inflated_mm[...], d)`.

### 3.2 Coordinate-Aligned Conservative Minimum Fusion

Because the HC-SR04 array sits at `~25 mm` above the floor (catching glass doors, dark matte surfaces, and low chair casters invisible to the `260 mm`-high LiDAR), fresh ultrasonic measurements in `[20, 1500] mm` are shifted into the **LiDAR-center coordinate frame** and fused via conservative `min()`:

| HC-SR04 Channel | Mounting Offset Added | Un-inflated `fused_mm` Cone | Inflated `inflated_mm` Cone |
| :--- | :---: | :---: | :---: |
| **Center (`0°`)** | `+160 mm` (`LIDAR_TO_FRONT_MM`) | `[-20°, +20°]` | `[-25°, +30°]` (asymmetric) |
| **Left (`-60°`)** | `+110 mm` (`US_SIDE_MOUNT_OFFSET_MM`) | `[-80°, -25°]` | `[-75°, -45°]` |
| **Right (`+60°`)** | `+110 mm` (`US_SIDE_MOUNT_OFFSET_MM`) | `[+25°, +80°]` | `[+45°, +75°]` |

### 3.3 Asymmetric Rectangular Swept Collision Box

A simple frontal angular cone (`[-25°, +25°]`) misses thin obstacles at `30°–55°` that would clip the robot's front-left (`-120 mm`) or front-right (`+90 mm`) Mecanum wheel corners. Therefore, `computeRectangularFrontBoxMinYMm()` projects every forward sector in `[-85°, +85°]` into Cartesian coordinates:
$$x = d \sin\theta, \qquad y = d \cos\theta$$
Any point inside the swept corridor $y > 0$ and $x \in [-160\text{ mm},\, +130\text{ mm}]$ updates `box_front_mm = min(box_front_mm, y)`. The effective frontal distance is then:
$$d_{\text{front}} = \min\!\big(\min_{\theta \in [-25^\circ, +25^\circ]} \text{fused\_mm}(\theta),\; \text{box\_front\_mm}\big)$$

### 3.4 Safety Distance Thresholds (LiDAR Frame vs. Body Edge)

| Zone | Body-Edge Clearance | LiDAR-Center Macro | Value | Reaction |
| :--- | :---: | :--- | :---: | :--- |
| **Emergency Stop** | `< 140 mm` front bumper | `D_EMERGENCY_MM` | `300 mm` | Immediate stop & controlled backup |
| **Danger Stop** | `< 200 mm` front bumper | `D_STOP_MM` | `360 mm` | Stop, settle `120 ms`, 360° gap search & IMU turn |
| **Avoidance Horizon** | `< 800 mm` front bumper | `D_AVOID_MM` | `960 mm` | Smooth VFH-lite continuous steering & strafing |
| **Side Safe (L / R)** | `< 170 mm` outside flank | `D_SIDE_LEFT/RIGHT_SAFE_MM` | `290 / 260 mm` | Side strafe nudge or narrow-corridor centering |
| **Side Critical (L / R)** | `< 95 mm` outside flank | `D_SIDE_LEFT/RIGHT_CRIT_MM` | `215 / 185 mm` | Pure lateral strafe (if 1 side) or Emergency Backup (if both) |
| **Rear Safe** | `< 180 mm` behind rear | `D_REAR_SAFE_MM` | `260 mm` | Inhibits backing up when LiDAR sees rear obstacle |
| **Clear Hysteresis** | `+80 mm` | `CLEAR_HYSTERESIS_MM` | `80 mm` | Prevents rapid state chatter at zone boundaries |

---

## 4. VFH-Lite Path Planning & Continuous Steering (`lib/NavigationLogic/`)

### 4.1 Forward Gap Finder (`findBestForwardGap`)
When $d_{\text{front}} \in [360\text{ mm}, 960\text{ mm})$ (or center inflated sector `< 960 mm`), the planner scans `inflated_mm[]` across the **240° forward arc (`[-120°, +120°]`)** for contiguous candidate valleys where all sectors satisfy $\ge 960\text{ mm}$ (falling back to `480 mm` in narrow corridors) and width $\ge 2$ sectors ($\ge 10^\circ$):
- **Wide-Valley Edge Clamping (VFH+ rule)**: If valley width exceeds $2 \times 14^\circ = 28^\circ$, the candidate heading is clamped inside $[\text{start} + 14^\circ,\, \text{end} - 14^\circ]$ as close to `0°` as possible instead of aiming unnecessarily at the middle of an open room. Narrow valleys aim at their midpoint `0.5 * (start + end)`.
- **Angular Cost with Hysteresis**:
  $$\text{cost}(\theta_{\text{cand}}) = |\theta_{\text{cand}}| - \begin{cases} 6^\circ & \text{if } \operatorname{sign}(\theta_{\text{cand}}) = \text{last\_steer\_dir} \\ 0^\circ & \text{otherwise} \end{cases}$$
- If no gap is found or $|\theta_{\text{best}}| > 72^\circ$ (`VFH_ROTATE_INPLACE_DEG`), the planner escalates to `AVOID_DANGER_STOP` (`NAV_DECIDE_TURN`) for an in-place IMU rotation.

### 4.2 Continuous Mecanum Velocity Synthesis
For an executable forward gap $\theta = \text{target\_deg}$:
1. **Linear Speed Scaling (`base_vx`)**: Linearly ramps between `NAV_SLOW_PWM` (`54`) at `D_STOP_MM` (`360 mm`) and `NAV_CRUISE_PWM` (`74`) at `D_AVOID_MM` (`960 mm`).
2. **Deadband Straight Cruise**: If $|\theta| \le 6^\circ$, drive `(base_vx, 0, 0)` with IMU heading hold enabled.
3. **Simultaneous Forward + Strafe + Yaw**:
   - **Forward component**: $v_x = \max\!\big(0.72 \cdot 54,\; \text{base\_vx} \cdot \max(0.40, \cos\theta)\big)$, multiplied by `0.80` if $d_{\text{front}} < 560\text{ mm}$.
   - **Side-guarded lateral strafe**: $v_y = \operatorname{clamp}(78 \sin\theta, -78, 78)$, zeroed if strafing toward a side with clearance `< D_SIDE_*_SAFE_MM`.
   - **Proportional yaw rate**: If $|\theta| > 9^\circ$, $\omega_z = -\operatorname{sign}(\theta) \cdot \operatorname{clamp}(1.20 \cdot |\theta|,\, 34,\, 74)$; else $\omega_z = 0$ (with IMU heading hold enabled).

### 4.3 Full 360° Escape Gap Scoring (`findBest360Gap`)
When stopped in `NAV_DECIDE_TURN` or `NAV_DEADEND_ESCAPE`, the planner searches the **entire circular 360° ring** (handling wrap-around seamlessly across `-180° / +180°` by starting from the first blocked sector) at threshold `D_STOP_MM + 140 = 500 mm`:
$$\text{score} = 1.4 \cdot \text{width\_deg} - 0.8 \cdot |\theta_{\text{mid}}| + \begin{cases} 20.0 & \text{if within 2.5 s of last turn and same turn direction} \\ 0 & \text{otherwise} \end{cases}$$
This balances wide open exits against minimal turn time while preventing left–right ping-pong oscillation.

---

## 5. Low-Level Motion & IMU Control Algorithms (`Arduino Uno`)

### 5.1 4WD Mecanum Inverse Kinematics (`lib/CarMotion/CarMotion.cpp`)

Given desired body velocity commands `(vx, vy, omega)` where `+vx` = forward, `+vy` = strafe right, and `+omega` = CCW left rotation:
$$\begin{aligned}
u_{\text{UL}} &= v_x + v_y - \omega \\
u_{\text{LL}} &= v_x - v_y - \omega \\
u_{\text{UR}} &= v_x - v_y + \omega \\
u_{\text{LR}} &= v_x + v_y + \omega
\end{aligned}$$

If $M = \max(|u_{\text{UL}}|, |u_{\text{LL}}|, |u_{\text{UR}}|, |u_{\text{LR}}|) > 255$, all four commands are scaled proportionally by $\frac{255}{M}$ rather than independently clipped, preserving the exact translational and rotational trajectory direction. Each signed value is written to the STC8 I2C coprocessor (`0x30`) across 8 PWM channels (`UL: 3/4`, `LL: 7/8`, `UR: 1/2`, `LR: 5/6`).

### 5.2 Grove IMU 9-DOF Sensor Fusion (`lib/ImuHeading/ImuHeading.cpp`)

- **ICM20600 6-Axis Gyroscope**: Configured to `ICM_6AXIS_LOW_NOISE`, range `±500 dps` (`65.536 LSB / dps`), and hardware **41 Hz DLPF** (`GYRO_RATE_1K_BW_41`) to attenuate Mecanum roller vibration. At boot, `300` stationary samples (~1.5 s) are averaged to measure `gyro_z_bias_dps`. Runtime rates below `0.3 dps` (`IMU_GYRO_DEADBAND_DPS`) are zeroed to eliminate stationary drift.
- **AK09918 3-Axis Magnetometer** (`100 Hz` continuous mode, `0.15 uT / LSB`): Supports 2D hard-iron offset and ellipse-radius normalization:
  $$m_x = (B_x - o_x)\frac{B_{\text{ref}}}{r_x}, \qquad m_y = (B_y - o_y)\frac{B_{\text{ref}}}{r_y}, \qquad \psi_{\text{mag}} = \operatorname{atan2}(m_y, m_x)$$
  A **magnetic anomaly gate** checks $\big|\sqrt{m_x^2 + m_y^2} - B_{\text{ref}}\big| \le 0.25 \cdot B_{\text{ref}}$, automatically rejecting compass updates near ferromagnetic metal desks or motor current spikes.
- **Complementary Filter (100 Hz)**:
  $$\psi_{\text{gyro}}[k] = \operatorname{wrap}_{180}\!\big(\psi[k-1] + \omega_z \cdot \Delta t\big)$$
  $$\psi[k] = \operatorname{wrap}_{180}\!\Big(\psi_{\text{gyro}}[k] + (1 - \alpha)\,\operatorname{wrap}_{180}\!\big(\psi_{\text{mag}}[k] - \psi_{\text{gyro}}[k]\big)\Big), \qquad \alpha = 0.98$$
  > [!NOTE]
  > **Current Runtime Configuration (`MAG_CALIBRATED = 0`)**: Because indoor metal furniture causes magnetic distortion unless locally calibrated, `ArduinoPinConfig.h` defaults to `MAG_CALIBRATED = 0`, which sets $\alpha = 1.0$ (pure bias-calibrated + deadbanded Gyro Z integration). Running `MODE_IMU_CALIBRATE` and setting `MAG_CALIBRATED = 1` enables the full `98% Gyro + 2% Magnetometer` Complementary Filter automatically.

### 5.3 100 Hz Closed-Loop Motion Controllers (`lib/CarMotion/CarMotion.cpp`)

1. **PD Straight-Line / Strafe Heading Hold (`CAR_MODE_VELOCITY_HOLD`)**:
   When `hold_heading == true` and `omega == 0`, the Uno latches `nb_target_yaw` once upon entering hold mode and computes a steering correction every `10 ms`:
   $$e_\psi = \operatorname{wrap}_{180}(\psi_{\text{target}} - \psi), \qquad \omega_{\text{corr}} = \operatorname{clamp}\!\big(3.0\, e_\psi - 0.2\, \omega_z,\; -60,\; +60\big)$$
   Using raw Gyro Z rate ($\omega_z$) directly for the Derivative term avoids numerical differentiation noise.
2. **Closed-Loop In-Place Rotation (`CAR_MODE_ROTATING`)**:
   Computes target heading $\psi_{\text{target}} = \operatorname{wrap}_{180}(\psi_0 + \Delta\psi)$ and drives:
   $$|\omega| = \operatorname{clamp}\!\big(2.5 \cdot |e_\psi|,\; \min(55, \text{max\_pwm}),\; \text{max\_pwm}\big), \qquad \omega = \operatorname{sign}(e_\psi) \cdot |\omega|$$
   - Stops when $|e_\psi| \le 1.5^\circ$ for **3 consecutive ticks (`30 ms`)** (`ROTATE_SETTLE_TICKS`) and transmits `DONE,R,<yaw>`.
   - Protected by a **`4500 ms` safety timeout**, with graceful fallback to open-loop timed rotation (`90 deg/s` ref speed) if the IMU is disconnected.

---

## 6. Behavior Tree & Navigation FSM Architecture

### 6.1 Conceptual Priority Behavior Tree

Decision-making inside `updateNavigation()` follows a **strict priority-ordered reactive Behavior Tree** evaluated at **100 Hz** (ticked from left to right; the highest-priority valid branch takes control):
- **`[?]` Selector (Fallback)**: Succeeds as soon as the first child succeeds (implements priority hierarchy).
- **`[->]` Sequence**: Executes children left-to-right; fails immediately if any guard condition is false.

```mermaid
flowchart TD
    ROOT["[?] Root Selector<br/>Autonomous Robot Behavior (100 Hz Tick)"]

    %% Priority 1: System / Operator Override
    S_PAUSE["[->] Operator Pause"]
    C_PAUSE(["Cond: User Paused / 's' / 'p'"])
    A_PAUSE["Act: NAV_PAUSED<br/>Send STOP every 300 ms"]

    S_WAIT["[->] Driver Handshake"]
    C_WAIT(["Cond: Uno Not Ready & t < 4 s"])
    A_WAIT["Act: NAV_WAIT_DRIVER<br/>Poll Heartbeat 'H' -> Zero Yaw 'Z'"]

    %% Priority 2: Tier 1 Emergency
    S_EMERG["[->] Tier 1: Emergency Escape"]
    C_EMERG(["Cond: US Bypass (<15 cm) OR<br/>Front < 30 cm OR Both Sides Crit"])
    A_EMERG["Act: NAV_EMERGENCY_BACKUP<br/>Stop 100 ms -> Check Rear LiDAR (>=26 cm)<br/>Backup 450 ms (PWM -68) -> Decide Turn"]

    %% Priority 3: Tier 2 Danger Stop / Dead-End / Rotate
    S_DANGER["[->] Tier 2: Danger Stop & Turn"]
    C_DANGER(["Cond: Front < 36 cm OR<br/>No Forward Gap OR |Gap| > 72°"])
    SEL_TURN["[?] Turn vs Dead-End Selector"]

    S_DEAD["[->] Dead-End Escape"]
    C_DEAD(["Cond: Boxed In (360° Blocked) OR<br/>Consecutive Turns >= 3"])
    A_DEAD["Act: NAV_DEADEND_ESCAPE<br/>Rear-Safe Backup 650 ms -> 360° Gap / 160° U-Turn"]

    S_TURN["[->] Normal 360° IMU Turn"]
    A_TURN["Act: NAV_DECIDE_TURN -> NAV_ROTATING<br/>Settle 120 ms -> R,-gap_deg,78 -> Wait DONE,R<br/>Reset Ultrasonic Median Filter"]

    %% Priority 4: Tier 3 VFH-lite Smooth Avoidance
    S_VFH["[->] Tier 3: VFH-Lite Smooth Avoid"]
    C_VFH(["Cond: Obstacle in [36, 96] cm<br/>& Executable Gap (|deg| <= 72°)"])
    A_VFH["Act: NAV_AVOID_SMOOTH<br/>Continuous Mecanum (vx, vy, wz)<br/>Wide-Valley Clamp + Side Guards"]

    %% Priority 5: Tier 4 Side Wall & Corridor
    S_SIDE["[->] Tier 4: Side Clearance Control"]
    SEL_SIDE["[?] Asymmetric vs Narrow Corridor"]
    S_NUDGE["[->] One Side Close (<17 cm edge)"]
    A_NUDGE["Act: NAV_SIDE_STRAFE_NUDGE<br/>Pure Strafe (<9.5 cm) or Diagonal Strafe<br/>Hold >=180 ms until +8 cm Hysteresis"]
    S_CORR["[->] Both Sides Close (Corridor)"]
    A_CORR["Act: Corridor Centering<br/>Slow Forward (PWM 54) + Proportional vy"]

    %% Priority 6: Default Cruise
    A_CRUISE["Act: Tier 5 — NAV_CRUISE_FORWARD<br/>V(74, 0, 0, hold=1) IMU Heading Hold<br/>Reset turn/backup counters after 1.2 s clear"]

    ROOT --> S_PAUSE & S_WAIT & S_EMERG & S_DANGER & S_VFH & S_SIDE & A_CRUISE

    S_PAUSE --> C_PAUSE & A_PAUSE
    S_WAIT --> C_WAIT & A_WAIT
    S_EMERG --> C_EMERG & A_EMERG

    S_DANGER --> C_DANGER & SEL_TURN
    SEL_TURN --> S_DEAD & S_TURN
    S_DEAD --> C_DEAD & A_DEAD
    S_TURN --> A_TURN

    S_VFH --> C_VFH & A_VFH

    S_SIDE --> SEL_SIDE
    SEL_SIDE --> S_NUDGE & S_CORR
    S_NUDGE --> A_NUDGE
    S_CORR --> A_CORR
```

### 6.2 Exact 9-State Navigation FSM (`lib/NavigationLogic/NavigationLogic.cpp`)

In embedded C++, the Behavior Tree above is compiled into a deterministic, zero-allocation **9-State Hierarchical Finite State Machine (`enum NavState`)** so multi-tick stateful maneuvers (settling pauses, timed backups, closed-loop rotations, and strafe minimum-hold timers) execute cleanly without dynamic BT node objects:

```mermaid
stateDiagram-v2
    [*] --> NAV_WAIT_DRIVER : initNavigation()

    NAV_WAIT_DRIVER --> NAV_CRUISE_FORWARD : Uno RDY/ST received or 4s timeout<br/>(sendZeroYawCmd + resetUS)

    NAV_CRUISE_FORWARD --> NAV_AVOID_SMOOTH : cmd == AVOID_STEERING<br/>(36 <= front < 96 cm, |gap| <= 72°)
    NAV_AVOID_SMOOTH --> NAV_CRUISE_FORWARD : front >= 96 cm & center clear

    NAV_CRUISE_FORWARD --> NAV_SIDE_STRAFE_NUDGE : One side < safe margin
    NAV_AVOID_SMOOTH --> NAV_SIDE_STRAFE_NUDGE : Forward clear, one side < safe margin
    NAV_SIDE_STRAFE_NUDGE --> NAV_CRUISE_FORWARD : Escaping edge >= safe + 8 cm (after 180 ms)<br/>OR opposite side < critical
    NAV_SIDE_STRAFE_NUDGE --> NAV_DECIDE_TURN : front < 36 cm OR strafe > 1400 ms

    NAV_CRUISE_FORWARD --> NAV_DECIDE_TURN : front < 36 cm OR no forward gap
    NAV_AVOID_SMOOTH --> NAV_DECIDE_TURN : front < 36 cm OR |gap| > 72°

    NAV_CRUISE_FORWARD --> NAV_EMERGENCY_BACKUP : US bypass (<15 cm) OR front < 30 cm<br/>OR both sides critical
    NAV_AVOID_SMOOTH --> NAV_EMERGENCY_BACKUP : US bypass OR front < 30 cm
    NAV_SIDE_STRAFE_NUDGE --> NAV_EMERGENCY_BACKUP : US bypass OR front < 30 cm

    NAV_EMERGENCY_BACKUP --> NAV_DECIDE_TURN : Rear blocked (<26 cm) OR<br/>450 ms backup complete

    NAV_DECIDE_TURN --> NAV_CRUISE_FORWARD : After 120 ms settle &<br/>front >= 44 cm (+8 cm hysteresis)
    NAV_DECIDE_TURN --> NAV_EMERGENCY_BACKUP : Still < 30 cm & backups < 2
    NAV_DECIDE_TURN --> NAV_DEADEND_ESCAPE : Boxed in OR consecutive_turns >= 3
    NAV_DECIDE_TURN --> NAV_ROTATING : Send R,-gap_deg,78 (or US fallback ±45°/±65°)

    NAV_DEADEND_ESCAPE --> NAV_ROTATING : Stop 120 ms -> Rear-safe backup 650 ms<br/>-> Settle 120 ms -> 360° gap / 160° U-turn

    NAV_ROTATING --> NAV_DECIDE_TURN : DONE,R received OR Uno IDLE (>450 ms)<br/>OR timeout -> resetUltrasonicFilter()

    NAV_PAUSED --> NAV_CRUISE_FORWARD : Resume ('g' / 'p')<br/>(resetUS + clear counters)
    NAV_CRUISE_FORWARD --> NAV_PAUSED : Stop/Pause ('s' / 'p')
    NAV_AVOID_SMOOTH --> NAV_PAUSED : Stop/Pause ('s' / 'p')
    NAV_ROTATING --> NAV_PAUSED : Stop/Pause ('s' / 'p')
```

### 6.3 Anti-Oscillation & Anti-Trap Safeguards

| Mechanism | Constant / Logic | Problem Prevented |
| :--- | :--- | :--- |
| **Clear Hysteresis** | `CLEAR_HYSTERESIS_MM = 80 mm` | Prevents rapid jitter between `NAV_DECIDE_TURN`/`NAV_SIDE_STRAFE_NUDGE` and `NAV_CRUISE_FORWARD` at boundary distances. |
| **Steer Direction Hysteresis** | `-6°` cost bonus for `last_steer_dir` | Stops the robot from wiggling left–right when centered in front of a symmetric obstacle. |
| **Turn Direction Memory** | `NAV_TURN_MEMORY_MS = 2500 ms` (`+20` score bonus) | Prevents left–right ping-pong turns in corners or cluttered chair forests. |
| **Consecutive Turn Escalation** | `NAV_MAX_CONSECUTIVE_TURNS = 3` | Escalates from incremental turns to `NAV_DEADEND_ESCAPE` (backup + ~160° U-turn) to escape U-shaped traps. |
| **Backup Cap** | `consecutive_backups < 2` | Prevents infinite emergency-backup loops if a sensor stays close; forces a rotation decision. |
| **Rear-LiDAR Guard** | `rear_mm < D_REAR_SAFE_MM` (`260 mm`) | Aborts reverse motion immediately if an obstacle is behind the robot. |
| **Post-Rotation Filter Flush** | `resetUltrasonicFilter()` | Clears stale pre-rotation ultrasonic median samples so the robot does not react to an old wall after turning away. |
| **Clear-Cruise Counter Reset** | `CRUISE_CLEAR_RESET_MS = 1200 ms` | Resets `consecutive_turns`, `consecutive_backups`, and `last_steer_dir` after 1.2 s of unobstructed forward travel. |
