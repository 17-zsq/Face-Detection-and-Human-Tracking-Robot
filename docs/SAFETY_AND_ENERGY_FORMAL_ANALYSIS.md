# Formal Kinematic Safety Guarantee & Electro-Mechanical Endurance Analysis

## 1. Formal Control Barrier & Emergency Braking Proof

Consider a differential-drive tracking robot approaching or following a human along line-of-sight range $d(t)$ with forward velocity $v(t) \in [v_{\min}, v_{\max}]$ ($v_{\max} = 1.25\text{ m/s}$) and bounded controlled braking deceleration $a_{\text{brake}} = 1.80\text{ m/s}^2$.

### End-to-End Worst-Case Sensing-to-Actuation Latency
In our two-board **PolarFire SoC Video Kit → UART → ATSAME70-XULT** architecture:
$$\tau_{\text{total}} = \tau_{\text{cam}} + \tau_{\text{uart}} + \tau_{\text{ctrl}} = 33.0\text{ ms} + 1.04\text{ ms} + 20.0\text{ ms} = 54.04\text{ ms}$$
where:
- $\tau_{\text{cam}} = 1 / 30\text{ Hz} = 33.0\text{ ms}$ (worst-case frame exposure-to-inference age),
- $\tau_{\text{uart}} = 120\text{ bits} / 115200\text{ bps} = 1.04\text{ ms}$ (12-byte 8N1 CRC-8 frame serialization),
- $\tau_{\text{ctrl}} = 1 / 50\text{ Hz} = 20.0\text{ ms}$ (Zero-Order Hold digital MCU loop step).

### Minimum Stopping Distance & Control Barrier Condition
If the human comes to an instantaneous stop ($\dot{x}_h = \dot{y}_h = 0$) at $t = t_0$, the robot travels at most $v(t_0)\tau_{\text{total}}$ before braking initiates, followed by kinematic deceleration $v(t_0)^2 / (2 a_{\text{brake}})$:
$$\Delta d_{\text{stop}}(v) = v \cdot \tau_{\text{total}} + \frac{v^2}{2 a_{\text{brake}}}$$

At maximum forward speed $v_{\max} = 1.25\text{ m/s}$:
$$\Delta d_{\text{stop}}(1.25) = 1.25 \times 0.0541 + \frac{1.25^2}{2 \times 1.80} = 0.0676 + 0.4340 = 0.5016\text{ m}$$

Adding a physical residual bumper clearance $d_{\text{margin}} = 0.05\text{ m}$ yields a worst-case emergency stopping distance of **$0.552\text{ m}$**—strictly below our supervisory FSM's `SAFE_STOP` hard brake trigger ($d_{\text{SAFE\_STOP}} = 0.65\text{ m}$) and well below the regulated following setpoint ($d_{\text{ref}} = 1.50\text{ m}$).

More generally, defining the **Discrete-Time Kinematic Safety Barrier Function**:
$$h(d, v) = d - \left(v_+ \tau_{\text{total}} + \frac{v_+^2}{2 a_{\text{brake}}} + d_{\text{personal}}\right) \ge 0, \quad v_+ = \max(0, v), \quad d_{\text{personal}} = 0.50\text{ m}$$
ensures that even if the human halts abruptly at any instant, the robot stops before entering the $0.50\text{ m}$ personal safety zone. Across all 5 nominal/extreme scenarios (`S1–S5`), $h(d(t), v(t)) > 0$ holds strictly at every timestep (`results/energy_and_safety_barrier.png`).

This S1–S5 barrier check is separate from the 200-trial Monte Carlo study. In that randomized study, the champion controller was collision-free in `97.0%` of trials. The worst-case minimum human distance was `0.347 m`, and `2 / 200` trials reached `<= 0.55 m`. Those Monte Carlo violations are reported in `results/monte_carlo_summary.txt` and are not overwritten by the S1–S5 barrier result.

---

## 2. Electro-Mechanical Power & Battery Endurance Model

Grounded directly in our **14-body SolidCraft 3D CAD assembly** (`measured structural/PCB/battery mass = 2.6025 kg`, total loaded mass $M = 3.20\text{ kg}$ with dual gearmotors and wiring harness; $r = 0.05\text{ m}$, $L = 0.30\text{ m}$):

1. **Wheel Dynamics & Motor Torque**:
   $$F_{\text{traction}}(t) = M \dot{v}(t) + \mu_r M g \tanh(5 v(t)), \qquad \tau_{\text{yaw}}(t) = I_{zz} \dot{\omega}(t)$$
   $$\tau_{R,L}(t) = \frac{r}{\eta_{\text{gear}}} \left(\frac{1}{2} F_{\text{traction}}(t) \pm \frac{\tau_{\text{yaw}}(t)}{L}\right)$$
2. **Electrical Traction + Winding Copper Loss**:
   $$P_{\text{drive}}(t) = \max(0, \tau_R \omega_R) + \max(0, \tau_L \omega_L) + \left(\left(\frac{\tau_R}{K_t}\right)^2 + \left(\frac{\tau_L}{K_t}\right)^2\right) R_{\text{arm}}$$
3. **Two-Board Embedded Avionics Load**:
   - PolarFire SoC Video Kit + CoreVectorBlox INT8 NNA + CMOS sensor: $5.20\text{ W}$
   - ATSAME70-XULT MCU + motor driver logic: $0.45\text{ W}$
   - Total continuous avionics load: $P_{\text{compute}} = 5.65\text{ W}$
4. **4S 5000 mAh LiPo Battery Pack (`14.8 V`, `74.0 Wh` nominal, `62.9 Wh` @ 85% usable DoD)**:
   -Exact simulation power, continuous runtime (hours), and travel range (km) are computed automatically by `src/analysis/run_energy_and_safety_analysis.m` and reported in `results/energy_safety_summary.txt`.
