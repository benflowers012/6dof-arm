# Start and Run the 6-DOF Arm

This is the complete step-by-step guide for powering the arm, running the laptop code, and using the live dashboard.

> **Safety first:** the arm can move suddenly when the servo power comes on. Keep the workspace clear, keep a hand on the 5 V plug the first few times, and never let the arm push against a table or its own frame.

---

## 1. What you need

- Assembled 6-DOF arm with 6× MG996R servos
- Arduino Uno R3 and USB cable
- Adafruit PCA9685 16-channel servo driver
- 5 V 10 A servo power supply and barrel-jack adapter
- 1000 µF capacitor fitted across the driver's power terminals
- Xbox controller and USB cable
- Laptop with Python 3
- Arduino IDE with the **Adafruit PWM Servo Driver Library** installed

---

## 2. One-time setup

### 2.1 Set up the Arduino IDE

1. Install the **Arduino IDE**.
2. Open **Tools → Manage Libraries**.
3. Search for **Adafruit PWM Servo Driver Library** and install it.
4. Open:

   ```text
   firmware/arm/arm.ino
   ```

5. Select **Tools → Board → Arduino Uno**.
6. Select the Uno's port under **Tools → Port**.
7. Make sure the **5 V servo power supply is unplugged**.
8. Click **Upload**.
9. Wait for "Done uploading".

### 2.2 Set up the laptop

Open a terminal in the project folder:

```powershell
cd C:\Users\Ben\Documents\GitHub\6dof-arm\laptop
```

Install the Python dependencies:

```powershell
python -m pip install -r requirements.txt
```

Check that the hardware-free logic works:

```powershell
python test_arm.py
```

You should see:

```text
all checks passed
```

---

## 3. Before the first run

1. Check the wiring:
   - Servo power goes **only** to the driver's blue screw terminal.
   - The Uno's `GND` is connected to the driver's `GND`.
   - The Uno's `5V` goes to the driver's `VCC` (driver chip power only).
   - The Uno's `A4` goes to `SDA`.
   - The Uno's `A5` goes to `SCL`.
   - Servos are plugged into driver channels `0` through `5`.
2. Check that the 1000 µF capacitor is fitted with the striped leg on `GND`.
3. Check with a multimeter that `V+` and `GND` are not shorted.
4. Clear the area around the arm.

---

## 4. First power-on test

The servos do **not** know where they are. On power-up, every joint moves to its home angle.

1. Keep the 5 V servo supply **unplugged**.
2. Plug the Uno into the laptop with USB.
3. Open the Arduino **Serial Monitor** at `115200` baud.
4. You should see:

   ```text
   READY
   LIMITS 20 160 90 ...
   POSE 90 90 90 90 90 90
   ```

5. Type `hello` and press Enter. Nothing should happen.
6. Type `P 90 90` and press Enter. Nothing should happen. Bad commands are ignored.
7. **Move the arm by hand** until every joint is near the middle of its travel (about 90°).
8. Plug in the 5 V servo supply. The arm will move to its home pose.
9. Close the Serial Monitor before starting `arm.py`. Only one program can use the serial port.

---

## 5. Start the arm

1. Plug in the Xbox controller **before** starting the program.
2. Open a terminal in the laptop folder:

   ```powershell
   cd C:\Users\Ben\Documents\GitHub\6dof-arm\laptop
   ```

3. Start the program:

   ```powershell
   python arm.py
   ```

4. The program will:
   - Find the Uno automatically
   - Read the joint limits and current pose from the Uno
   - Start the dashboard
   - Open the dashboard in your browser

5. If it picks the wrong port, use:

   ```powershell
   python arm.py --port COM5
   ```

   Replace `COM5` with the Uno's actual port from **Device Manager → Ports**.

6. If you do not want the browser to open automatically:

   ```powershell
   python arm.py --no-browser
   ```

7. To stop the program:

   ```text
   Ctrl+C
   ```

   The arm holds its last pose.

### Restarting safely

Restarting `arm.py` does **not** reset the Uno. It asks the Uno where the arm is and continues from that pose.

---

## 6. Open and use the dashboard

The dashboard normally opens automatically at:

```text
http://127.0.0.1:8765/
```

If port `8765` is busy, `arm.py` chooses another free port and prints the URL in the terminal. Use that URL instead.

The dashboard is **read-only**. It shows what the arm is doing; it does not send commands.

### What the dashboard shows

- **Mode** — teleop, playing a program, or recording
- **Last command sent to the Uno** — the exact `P ...` line
- **Controller** — live stick, trigger, and button values
- **Joints** — commanded angle, allowed range, home position, and stick speed
- **Log** — the same messages printed in the terminal

### If the dashboard says STOPPED

`arm.py` is not running. Start it again:

```powershell
python arm.py
```

The page reconnects automatically.

---

## 7. Drive the arm

| Input | Action |
|---|---|
| Left stick ↔ | Base |
| Left stick ↕ | Shoulder |
| Right stick ↕ | Elbow |
| Right stick ↔ | Wrist |
| LB / RB | Rotate the claw |
| LT / RT | Close / open the claw grip |
| **A** | Run the flip program |
| **B** | Stop playback and hold still |
| **X** | Start / stop recording |
| **Y** | Replay the most recent recording |
| **Start / Menu** | Go to home pose |
| **Back / View** | Print the current pose in the terminal |
| **Ctrl+C** | Quit |

The sticks control speed: push farther to move faster. Touching a stick while a program is playing stops the program.

---

## 8. Record and replay a movement

1. Drive the arm to the starting position.
2. Press **X** to start recording.
3. Move the arm through the sequence.
4. Press **X** again to stop and save.
5. The recording is saved in:

   ```text
   laptop/recordings/
   ```

6. Press **Y** to replay the most recent recording.

Recordings shorter than two frames are discarded.

---

## 9. Run the flip

1. Make sure the arm is at a safe starting position.
2. Press **A**.
3. The arm plays `laptop/programs/flip.json`.
4. Press **B** at any time to stop.

The flip angles in `flip.json` are starting values. To tune them:

1. Drive the arm to each position by hand with the controller.
2. Press **View** to print the current angles.
3. Copy those angles into the matching frame in `flip.json`.
4. Keep the `"t"` times increasing.
5. Press **A** again. The file is re-read on every press, so no restart is needed.

If the shoulder sags or buzzes, keep the elbow bent more as the arm passes over the top.

---

## 10. Stop and shut down

1. Press **Ctrl+C** in the terminal.
2. The arm holds its last pose.
3. Unplug the 5 V servo supply.
4. Unplug the Uno's USB cable.
5. Unplug the controller if you are finished.

If the USB cable is unplugged while the program is running, the Uno freezes the arm within about half a second. The laptop program exits because it lost the connection.

---

## 11. Run the code without the real arm

### 11.1 Run the tests

The tests do not need the Uno or the controller:

```powershell
cd C:\Users\Ben\Documents\GitHub\6dof-arm\laptop
python test_arm.py
```

### 11.2 Dry-run the controller program

```powershell
python arm.py --dry-run
```

This skips the Uno and prints the poses instead of sending them. The Xbox controller must still be plugged in, because `arm.py` opens the controller before it chooses the dry-run link.

---

## 12. Project layout

| Path | What it is |
|---|---|
| `firmware/arm/arm.ino` | Arduino firmware: limits, smoothing, watchdog |
| `laptop/arm.py` | Main laptop program: controller, record, replay, dashboard |
| `laptop/arm_core.py` | Hardware-free logic: limits, teleop, playback, recording |
| `laptop/dashboard.py` | Local web server for the dashboard |
| `laptop/dashboard.html` | Dashboard page |
| `laptop/programs/flip.json` | The flip program |
| `laptop/recordings/` | Saved recordings |
| `docs/` | Wiring, controls, guide, and reference pages |

---

## 13. Quick troubleshooting

| Problem | What to do |
|---|---|
| `No controller found.` | Plug the Xbox controller in before starting `arm.py`. |
| `No serial port found.` | Plug in the Uno's USB cable. |
| `Uno didn't answer with LIMITS/POSE` | Upload `arm.ino`, close the Serial Monitor, or pass the correct `--port`. |
| `Lost the USB connection` | The USB cable came out. Reconnect it and run `arm.py` again. |
| Servos twitch or jitter | Check the Uno `GND` → driver `GND` jumper. Check the servo power supply and capacitor. |
| The Uno resets when the arm moves | Servo power must not go through the Uno. Check the 5 V supply wiring and capacitor. |
| A joint hums or buzzes while still | It is pushing against an end stop or holding too much weight. Tighten its limits or narrow its pulse range. |
| Nothing moves, but dashboard angles change | The 5 V servo supply is off, or the driver's `SDA` / `SCL` jumpers are swapped. |
| Dashboard says STOPPED | `arm.py` is not running. Start it again. |

---

## 14. Command summary

```powershell
# Go to the laptop code
cd C:\Users\Ben\Documents\GitHub\6dof-arm\laptop

# Install dependencies (once)
python -m pip install -r requirements.txt

# Test the hardware-free code
python test_arm.py

# Run the arm and open the dashboard
python arm.py

# Run with a specific serial port
python arm.py --port COM5

# Do not open the browser automatically
python arm.py --no-browser

# Dry run: print poses instead of sending them
python arm.py --dry-run

# Stop
Ctrl+C
```
