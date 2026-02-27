# The Hello World of Closed-Loop Hardware Control

Most programmers write:

``` python
print("Hello, world")
```

I wanted the same but for a hardware closed-loop.

I wanted:

> Make a physical system sense, decide, and stabilize itself.

This repository is my personal **Hello World of real-world feedback
control**.

Not simulation.
Not theory.
Not "tweak Kp until it kind of works".

This is a motor, spinning on a desk, learning to regulate itself.

And it failed before it worked.

------------------------------------------------------------------------

# Why This Matters

Closed-loop control is the foundation of:

-   Spacecraft attitude control
-   Autonomous vehicles
-   Robotics
-   Power systems
-   Environmental and life-support systems

If you can't close a loop on a motor, you don't truly understand
feedback.

This project proves something simple but powerful:

> I can make a physical system measure itself, reason about itself, and
> correct itself.

That is the beginning of autonomy.

------------------------------------------------------------------------

# The Physical Setup

This is not a lab-grade encoder.

It's better --- because you can build it today.

## Full Setup

![Full Setup](docs/images/full_setup.jpg)

Arduino + L298N + motor clamped in a vise.
Battery powering the motor.
Everything visible. Everything real.

------------------------------------------------------------------------

## The Encoder Disk

![Cardboard Disk](docs/images/encoder_disk.jpg)

-   Cut a cardboard circle (6--10 cm diameter)
-   Mount it to the motor shaft
-   Tape two magnets to the edge

It doesn't need to be perfect.

It just needs to spin.

------------------------------------------------------------------------

## The Hall Sensor

![Hall Sensor Closeup](docs/images/hall_sensor.jpg)

-   Digital Hall sensor module
-   Positioned 1--5 mm from magnet path
-   LED blinks twice per revolution

If it doesn't blink: - Flip magnet polarity - Reduce gap - Check ground
connection

------------------------------------------------------------------------

# Hardware Connections

## Hall Sensor

-   VCC → 5V
-   GND → GND
-   OUT → D2

## Motor Driver (L298N)

-   ENA → D10 (PWM)
-   IN1 → D8
-   IN2 → D9
-   Motor → OUT1 / OUT2
-   Motor supply → Battery
-   Arduino GND and motor GND must be connected

Common ground is critical.

------------------------------------------------------------------------

# Control Architecture (v0.1)

## Measurement

-   Control period: `100 ms`
-   Rolling window: `RPM_WINDOW_TICKS = 3`
-   Effective estimator window ≈ 300 ms
-   EMA smoothing: `rpmAlpha = 0.7`

We design around estimator lag instead of pretending it doesn't exist.

## Control Structure

``` text
u = Feedforward(targetRPM) + controller
```

### FAR Mode (Startup)

``` text
rpmFiltered < 0.8 * targetRPM
```

-   Limited proportional boost
-   Hard clamp above feedforward
-   Integrator disabled

Startup overshoot was structural --- not a tuning mistake.

### NEAR Mode (Regulation)

-   `Kp = 0.07`
-   `Ki = 0.009`
-   Integrator clamp ±150
-   Conditional anti-windup

------------------------------------------------------------------------

# How To Run It

## 1. Install uv

https://github.com/astral-sh/uv

## 2. Create Environment

``` bash
uv venv
uv pip install pyserial pandas matplotlib
```

## 3. Upload Firmware

Open:

``` text
firmware/final_state.ino
```

Upload to Arduino.
Close Serial Monitor.

## 4. Start Interactive Logging

``` bash
uv run python -m serial.tools.miniterm /dev/cu.usbmodem1101 115200 | tee runs/run_01_baseline.csv
```

## 5. Control Commands

-   `r` → start
-   `s` → stop
-   `+` → increase targetRPM
-   `-` → decrease targetRPM

------------------------------------------------------------------------

# Plotting

``` bash
uv run python scripts/motor_plot.py runs/run_01_baseline.csv
```

# Metrics

``` bash
uv run python scripts/motor_metrics.py runs/run_10_step_response.csv
```

------------------------------------------------------------------------

# Build This in 60 Minutes

1.  Wire everything
2.  Upload firmware
3.  Start logging
4.  Run it
5.  Disturb it
6.  Plot it

You built a real feedback loop.

------------------------------------------------------------------------

# Why You Should Try This

Because hardware teaches what simulation hides:

-   Friction
-   Sensor noise
-   Quantization ripple
-   Estimator delay
-   Saturation effects

Build your own Hello World.

Then break it.

Then fix it.

That's where the real learning starts.
