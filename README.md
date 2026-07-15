# Pump Speed Compensation — Gas Emission Measurement

> **Compensation volumique de pompe pour la mesure normalisée des émissions de CO2 et autres gaz industriels.**

## Problem

Gas emission certification labs install pumps in factories to extract air samples for analysis. These pumps run at **constant speed**, which violates measurement norms (ISO 10780, EN 15259) because gas volume varies with temperature and pressure. Measured concentrations become inaccurate when ambient conditions change.

## Solution

A **closed-loop control system** that dynamically adjusts pump speed based on real-time temperature and pressure measurements to maintain a constant **normalized flow rate** (in Nm³/h):

```
Q_real_ref = Q_norm_setpoint × (T_real / T_norm) × (P_norm / P_real)
```

### Architecture

```
┌─────────────┐     OPC UA      ┌──────────────────┐
│  S7-1500    │◄───────────────►│    Simulink       │
│  (PID_Comp) │  CMD_Vitesse    │  (Plant Model)    │
│  Controller │  MES_Temp/P/Q   │  VFD + Pump +     │
│             │                 │  Thermodynamics   │
└──────┬──────┘                 └──────────────────┘
       │ 4-20mA / Modbus
       ▼
┌──────────────┐
│ VFD (SINAMICS│
│   G120)      │──► Pump Motor
└──────────────┘
```

### Key Components

| Component | Role |
|-----------|------|
| **PT100 sensor** | Real-time temperature measurement |
| **Pressure transmitter** | Absolute pressure measurement |
| **VFD (Variable Frequency Drive)** | Adjusts pump motor speed |
| **S7-1500 PLC** | Runs PI controller with gas law compensation |
| **Simulink Plant Model** | Simulates physics for virtual commissioning |

## Project Structure

```
pump-speed-compensation/
├── matlab/
│   ├── init_cosim_pump_compensation.m    # Parameter initialization
│   ├── build_pump_compensation_model.m   # Simulink model builder
│   └── post_analysis_pump_compensation.m # Post-sim analysis & plots
├── docs/
│   └── thermodynamic_model_cosimulation.md  # Full technical reference
└── README.md
```

## Quick Start

### Prerequisites

- MATLAB R2022b+ with Simulink, Control System Toolbox, OPC Toolbox
- TIA Portal V17+ with S7-PLCSIM Advanced V4+
- (Optional) Simulink Desktop Real-Time for pacing

### Workflow

```matlab
% 1. Load all parameters
run('matlab/init_cosim_pump_compensation.m')

% 2. Build the Simulink model programmatically
run('matlab/build_pump_compensation_model.m')

% 3. Edit MATLAB Function blocks (code printed to console)

% 4. Start PLCSIM Advanced, load TIA Portal program, run CPU

% 5. Configure OPC UA in Simulink (opc.tcp://192.168.0.1:4840)

% 6. Run simulation

% 7. Analyze results
run('matlab/post_analysis_pump_compensation.m')
```

## Economics (OPEX)

The pump affinity law states **P ∝ N³** — reducing average speed by just 20% saves ~50% energy:

| Metric | Without Compensation | With Compensation |
|--------|---------------------|-------------------|
| Annual energy | ~19,270 kWh | ~8,120 kWh |
| Annual cost | ~2,891 € | ~1,218 € |
| **Savings** | — | **~1,673 €/year (57.8%)** |

*Based on 2.2 kW pump, 24/7 operation, 0.15 €/kWh*

## Technical Reference

See [`docs/thermodynamic_model_cosimulation.md`](docs/thermodynamic_model_cosimulation.md) for:
- Full thermodynamic equations with humidity correction
- Plant model transfer functions
- Sensor noise models
- PI tuning methodology (Ziegler-Nichols modified)
- Stability analysis (Bode margins)
- OPC UA variable dictionary

## Standards Compliance

- **ISO 10780** — Stationary source emissions — Measurement of velocity and volume flow rate
- **EN 15259** — Air quality — Measurement of stationary source emissions
- **EN 14181** — Stationary source emissions — Quality assurance of automated measuring systems

## License

MIT
