# Double Inverted Pendulum on a Cart

A belt-driven cart with a double inverted pendulum, controlled by nonlinear model predictive control (NMPC). Starting from rest hanging down, the NMPC swings both links up and balances them upright on its own. There is no pre-planned swing-up trajectory and no separate balancing controller: the same optimization runs every 25 ms from start to finish.

![Simulated swing-up](pi/sim.png)

## Hardware

| Part | Details |
| --- | --- |
| Cart | 0.1 kg, V-slot rail, 1 m track |
| Drive | NEMA 17 stepper, GT2 belt, 30-tooth pulley (60 mm per revolution) |
| Driver | TMC2209, 1/8 microstep (MS1 = MS2 = GND), 1600 steps/rev |
| Links | Two 0.3 m poles, 0.02 kg each |
| Encoders | Two AS5600 magnetic encoders at 3.3 V. Joint 1 is on the cart; joint 2 is on top of link 1 and measures link 2 relative to link 1 |
| Real-time I/O | Teensy 4.1 |
| Controller | Raspberry Pi 5, connected to the Teensy over USB |

### Wiring

| Teensy 4.1 pin | Connects to |
| --- | --- |
| 2 | TMC2209 STEP |
| 3 | TMC2209 DIR |
| 4 | TMC2209 EN |
| 18 (SDA) / 19 (SCL) | Joint 1 AS5600 (`Wire`) |
| 17 (SDA1) / 16 (SCL1) | Joint 2 AS5600 (`Wire1`) |
| 3.3V / GND | Both AS5600 boards |

The AS5600 has a fixed I2C address (0x36), so each encoder gets its own bus.

## How it works

```
Teensy 4.1, 1 kHz                              Raspberry Pi 5, 40 Hz
read encoders, estimate velocities   --state-->  NMPC (CasADi + fatrop)
step generation, safety cutoffs      <--accel--
```

### Model (`pi/model.py`)

The equations of motion are derived symbolically with the Lagrangian method. The generalized coordinates are cart position `x` and the absolute angles `th1`, `th2` of each link, measured from upright, with the links modeled as uniform rods with viscous joint friction. A stepper moves the cart wherever it is told, so the control input is cart acceleration, and the two link equations are solved for the angular accelerations. The cart equation gives the belt force, which is used to check the motor torque.

### NMPC (`pi/nmpc.py`)

- 60-step horizon at 25 ms (1.5 s), RK4 multiple shooting.
- Stage cost on `x`, `1 - cos(th1)`, `1 - cos(th2)`, cart speed, link rates and acceleration. The cosine terms make every full rotation count as upright, so the optimizer picks its own swing direction and timing.
- Constraints: track within ±0.4 m, speed within 1.5 m/s, acceleration within 30 m/s².
- Solved with fatrop, a structure-exploiting interior point solver, warm-started from the previous solution shifted by one step, capped at 10 iterations per solve.
- On first run, the NLP functions are generated as C, compiled with gcc and cached in `pi/build/`.
- Each solve starts from the state predicted 25 ms ahead, and its result is applied at the next tick, so the solver has a full period.

### Teensy firmware (`teensy/src/main.cpp`)

- 1 kHz loop: reads both AS5600 encoders over I2C, unwraps the angles into continuous values, and estimates angular velocity with a low-pass filtered derivative.
- Integrates the Pi's acceleration command into a cart velocity, clamped to the speed limit.
- A 100 kHz hardware timer (`IntervalTimer`) turns that velocity into STEP pulses with a phase accumulator and counts steps for cart position.
- Safety cutoffs stop the cart and hold it for any of these: cart beyond ±0.45 m, no command from the Pi for 100 ms, or a failed encoder read.

### Serial protocol

| Direction | Message |
| --- | --- |
| Teensy to Pi, every 1 ms | `state,x,th1,th2,v,w1,w2` (state 0 = stopped, 1 = running; SI units, angles from upright) |
| Pi to Teensy | `r` calibrates the encoders (pendulum hanging), zeroes the cart and starts |
| Pi to Teensy | `s` stops and releases the motor |
| Pi to Teensy | a number sets the cart acceleration in m/s² |

## Simulation results

`python pi/simulate.py` runs the NMPC against the nonlinear model at 1 kHz, starting from hanging at rest.

| Result | Value |
| --- | --- |
| Upright within 5° | from 2.0 s |
| Max cart travel | 0.40 m |
| Peak motor torque | 0.03 N·m |
| Solve time on a desktop CPU | 5 ms median, 15 ms max |

It still swings up and balances with 12-bit encoder quantization plus the firmware's velocity filter, and with ±20% error in link mass. Joint friction matters more: with five times the modeled friction it fails, so measure it. The full `controller.py` loop was also run in real time over the serial protocol against a simulated Teensy. It swung up in 2.1 s, provided the state it received was no more than a few ms old.

## Setup

### Teensy

```
cd teensy
pio run -t upload
```

### Raspberry Pi 5

```
sudo apt install build-essential python3-venv
python3 -m venv venv
source venv/bin/activate
pip install -r pi/requirements.txt
```

The first `NMPC()` compiles the solver, which takes a few minutes on the Pi. Later runs load the cached library.

## Running

1. Center the cart and let both links hang still.
2. Run `python pi/controller.py --port /dev/ttyACM0`.
3. The Teensy calibrates the encoders, treating hanging as 180°, and zeroes the cart. The NMPC then swings up and balances.
4. Ctrl-C stops and releases the motor. If a safety cutoff trips, the controller exits and releases the motor.

Keep the Pi otherwise idle while running. The NMPC needs fresh state data every 25 ms.

## Commissioning

1. **Motor direction:** `python pi/jog.py` moves the cart about 7 cm and stops. That direction is +x. Watch which way it goes.
2.  **Encoder direction:** `pio device monitor` shows the state stream. Viewed with +x to the right, `th1` and `th2` must increase when the links rotate clockwise. If not, flip `ENC1_DIR` / `ENC2_DIR` in `teensy/src/config.h`. Flip `MOTOR_DIR` instead to make +x point the other way.
3. **Parameters:** weigh the links and measure joint friction (for example from the decay of a free swing), then set them in `PARAMS` in `pi/model.py`. Cost weights are in `pi/nmpc.py`.
