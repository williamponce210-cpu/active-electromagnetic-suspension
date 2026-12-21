# Active Electromagnetic Suspension System

Closed-loop speed/actuator control, dynamic modeling, and physical prototyping for an active hybrid electromagnetic suspension testbed, combining **SolidWorks CAD**, **CNC machining**, **3D printing**, bare-metal **TI MSP430G2553** firmware, custom **KiCad** power electronics, and a real-time **Python** telemetry dashboard.

## Demo Video
[Watch the Motor Vibration & Mechanical Testbed Demo on YouTube](https://youtu.be/5Wp0DHtJvYw)

## System Overview
This project integrates a mechanical spring-and-linear-guide suspension platform with an electromagnetic coil core and a disturbance-generating DC motor controlled in closed loop. A **TI MSP-EXP430G2ET (`MSP430G2553`)** runs a discrete PID controller at 10 Hz (`Tm = 100 ms`, `SP = 350 RPM`) while reading vertical displacement via an ultrasonic sensor, displaying live metrics on an I2C LCD, and streaming telemetry over UART to Python.

## Key Engineering Components
* **CAD & Mechanical Manufacturing (`cad/`, `docs/`):**
  * SolidWorks assemblies (`Active_Suspension_Assembly.SLDASM`) and 3D-printed suspension plates (redesigned in PLA on a Bambu Lab A1 with dedicated spring seats to prevent lateral slipping during vibration tests).
  * **CNC lathe-machined** central cylindrical core for uniform electromagnetic coil winding and improved concentricity.
  * Linear guide rods restricting motion to a single vertical axis.
* **Custom PCB & Power Stage (documented in `docs/`):**
  * Custom circular **KiCad** PCB featuring an **IRLZ44N** N-channel MOSFET, **TIP120** Darlington transistor, and **1N4007** flyback protection diodes (5–6 V external supply). *Note: original KiCad layout files are no longer archived; full schematic and PCB layout captures are included in the project presentation PDF.*
* **Simulation & Control Analysis (documented in `docs/`):**
  * MATLAB, Simulink, and Simscape models of the DC motor plant and PI/PID controller, plus an Euler–Lagrange 2-DOF dynamic derivation.
* **Embedded Firmware (`firmware/msp430_suspension_control.c`):**
  * **Discrete PID Controller:** Velocity-form PID (`Kp = 0.1`, `Ki = 0.1`, `Kd = 0.0`, `Tm = 0.1 s`) with `0–255` output clamping mapped to `Timer1_A` hardware PWM (`P2.4`).
  * **Dual-Timer Architecture:** `Timer0_A0` provides non-blocking `millis()` and `micros()` timing for ultrasonic echo capture without disturbing PWM generation.
  * **Sensors & Filtering:** External interrupt (`PORT1_VECTOR`, `P1.3`) counts encoder pulses (`300 PPR`) for RPM; ultrasonic sensor (`TRIG: P1.4`, `ECHO: P1.5`) measures vertical displacement in `mm`. Both signals use an exponential low-pass filter (`0.7 / 0.3`).
  * **I2C LCD & UART Telemetry:** Bare-metal `UCB0` I2C driver (`0x27`) for live RPM/displacement display and `9600`-baud `UCA0` UART stream (`CV`, `PV`, `Error`, `Dist_mm`).
* **Real-Time Telemetry GUI (`gui/pid_monitor.py`):**
  * Live **Python (`pyserial` + `matplotlib`)** dashboard plotting Setpoint vs. Process Variable (RPM), PWM control signal (`0–255`), and PID error over a 100-sample rolling window.

## Dynamic Modeling (Euler–Lagrange Formulation)

To analyze the coupled vertical and angular dynamics of the suspension platform with an eccentric disturbance mass, the equations of motion were derived using the **Euler–Lagrange** method with Rayleigh viscous damping.

### 1. Generalized Coordinates
* $x$: vertical displacement of the suspension platform (mass $M$)
* $\theta$: angular displacement of the eccentric/pendulum disturbance (mass $m$, length $L$)

### 2. Kinetic Energy ($T$)
$$T = \frac{1}{2}M\dot{x}^2 + \frac{1}{2}mv_2^2$$

Where the squared absolute velocity of mass $m$ is:
$$v_2^2 = \left(\dot{x} + L\cos(\theta)\dot{\theta}\right)^2 + \left(L\sin(\theta)\dot{\theta}\right)^2 = \dot{x}^2 + L^2\dot{\theta}^2 + 2\dot{x}L\cos(\theta)\dot{\theta}$$

Substituting $v_2^2$ into $T$:
$$T = \frac{1}{2}M\dot{x}^2 + \frac{1}{2}m\left(\dot{x}^2 + L^2\dot{\theta}^2 + 2\dot{x}L\cos(\theta)\dot{\theta}\right)$$

### 3. Potential Energy ($U$) & Rayleigh Dissipation ($D$)
Taking equilibrium at $x = 0$ and $\theta = 0$:
$$U = mgL\left(1 - \cos\theta\right) + \frac{1}{2}kx^2$$

$$D = \frac{1}{2}b\dot{x}^2$$

### 4. Lagrangian ($\mathcal{L} = T - U$)
$$\mathcal{L} = \frac{1}{2}M\dot{x}^2 + \frac{1}{2}m\left(\dot{x}^2 + L^2\dot{\theta}^2 + 2\dot{x}L\cos(\theta)\dot{\theta}\right) - mgL\left(1 - \cos\theta\right) - \frac{1}{2}kx^2$$

### 5. Euler–Lagrange Equations
$$\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} + \frac{\partial D}{\partial \dot{q}_i} = 0 \qquad (q_i \in \{x, \theta\})$$

**For coordinate $x$:**
$$\frac{d}{dt}\left(M\dot{x} + m\dot{x} + mL\cos(\theta)\dot{\theta}\right) + kx + b\dot{x} = 0$$

$$(M + m)\ddot{x} + mL\left(\ddot{\theta}\cos\theta - \dot{\theta}^2\sin\theta\right) + b\dot{x} + kx = 0$$

**For coordinate $\theta$:**
$$\ddot{\theta} + \frac{1}{L}\ddot{x}\cos\theta + \frac{g}{L}\sin\theta = 0$$

## Hardware & Pin Mapping (`MSP430G2553`)
| Peripheral | Pin | Notes |
| --- | --- | --- |
| I2C LCD (`0x27`) | `P1.6` (SCL), `P1.7` (SDA) | `UCB0` I2C master |
| Ultrasonic Sensor | `P1.4` (`TRIG`), `P1.5` (`ECHO`) | `Timer0` microsecond capture |
| Encoder (Channel A) | `P1.3` | Rising-edge interrupt (`300 PPR`) |
| Motor PWM (`ENA`) | `P2.4` | `TA1.2` hardware PWM |
| H-Bridge Direction | `P2.0` (`DIR_SW`), `P2.1` (`IN1`), `P2.2` (`IN2`) | Hardware direction toggle |
| UART Telemetry | `P1.1` / `P1.2` | `UCA0` at 9600 baud |

## Repository Layout
* `/firmware` — TI MSP430G2553 embedded C source code
* `/gui` — Python real-time serial plotting script
* `/cad` — SolidWorks parts and assembly (`Active_Suspension_Assembly.SLDASM`)
* `/docs` — Technical reports (`10. Proyecto P2.pdf`, `11. Proyecto P3.pdf`) and presentation PDF containing KiCad PCB schematic/layout captures

## Tools & Technologies
TI MSP430G2553 · Embedded C · Discrete PID Control · Euler–Lagrange Dynamics · SolidWorks · CNC Lathe · 3D Printing · KiCad · MATLAB/Simulink · I2C / UART · Python · PySerial · Matplotlib
```[cite: 13, 22, 35]

Ya que le des **`Commit changes`**, solo te falta regresar a tu perfil de GitHub, dar clic en **`Customize your pins`** y fijar **`3dof-rrr-robotic-manipulator`** y **`active-electromagnetic-suspension`**. Avísame cuando los tengas fijados para pasar a redactar tu primer mensaje de InMail en inglés para reclutadores en EE. UU.
