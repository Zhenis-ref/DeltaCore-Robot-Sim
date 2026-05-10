# DeltaCore-Robot-Sim

A simulation testbed for validating the ΔN–ΔD regulator for autonomous robot behavior in dynamic environments.

The project demonstrates how the DeltaCore supervisory layer can modify the robot's behavioral mode based on two parameters:

* `ΔN` — external non-equilibrium of the environment.
* `ΔD` — internal duality / decision conflict.

The purpose of the simulation is to compare the behavior of a conventional planner (`baseline`) and the DN regulator (`DN`) under conditions of external chaos and internal decision ambiguity.

---

# 1. Core Idea

A conventional robot planner attempts to reach the goal along the most advantageous trajectory. However, in a dynamic environment this can lead to:

* dangerous close encounters;
* oscillations between equivalent alternatives;
* unstable behavior;
* delayed reaction to threats.

The DN regulator adds a supervisory layer that analyzes the system state in the `ΔN–ΔD` coordinate space and temporarily changes the robot's operating mode.

Depending on the situation, DN can:

* reduce the number of considered candidates;
* decrease speed;
* increase penalties for dangerous proximity;
* suppress oscillations;
* select a safer trajectory instead of the shortest one.

---

# 2. Canonical Model

The simulation is based on the dynamic equation:

```text
dS/dt = α(ΔN, ΔD) · ΔN + β · ΔD
```

where:

* `ΔN` is a measure of external non-equilibrium;
* `ΔD` is a measure of internal duality / decision conflict;
* `α(ΔN, ΔD)` is the system response function;
* `β` is the coefficient representing the contribution of internal duality;
* `S(t)` is the accumulated structural state of the system.

Canonical response function:

```text
α(ΔN, ΔD) = A / [(1 + e^{-k(ΔN - ΔNcrit)}) · (ΔD^p + ε)]
```

where:

* `A` is the response potential of the system;
* `k` is the threshold steepness;
* `ΔNcrit` is the critical level of external non-equilibrium;
* `p` is the exponent governing the influence of internal duality;
* `ε` is a minimal fluctuation preventing singularity.

---

# 3. Scenarios

## 3.1. `random_chaos`

A chaotic environment scenario.

Agents move from different directions, along different paths, and at different speeds. This scenario tests the response of the DN regulator to increasing external non-equilibrium `ΔN`.

Main question:

> Can DN improve robot safety in a chaotic environment?

## 3.2. `internal_conflict`

An internal decision-conflict scenario.

Agents are positioned to create a nearly symmetric choice situation: passing on the left, on the right, or maintaining the central trajectory. This scenario tests the response of the DN regulator to increasing internal duality `ΔD`.

Main question:

> Can DN suppress oscillations and stabilize the robot's decision-making?

---

# 4. Metrics

The following metrics are compared in the simulations:

* goal achievement;
* goal non-achievement;
* number of near-collisions;
* number of oscillations;
* minimum distance to agents;
* trajectory length;
* goal achievement step;
* average number of retained candidates;
* maximum value of `ΔN`;
* maximum value of `ΔD`;
* number of steps in the reactive zone;
* number of steps in the conflict zone.

---

# 5. Batch Validation Results

Simulations were performed using a fixed set of seeds:

```text
101, 202, 303, 404, 505
```

## 5.1. Scenario `random_chaos`

| Metric                | Baseline |      DN |
| --------------------- | -------: | ------: |
| Goal achievement      |    5 / 5 |   2 / 5 |
| Goal non-achievement  |    0 / 5 |   3 / 5 |
| Near-collision mean   |   27.000 |   2.200 |
| Oscillations mean     |    0.000 |   0.000 |
| Minimum distance mean |    0.180 |   1.018 |
| Path length mean      |   10.481 |  14.230 |
| Goal step mean        |  158.800 | 203.000 |
| DN better NC count    |        — |   5 / 5 |
| DN better DIST count  |        — |   5 / 5 |

### Interpretation

In the chaotic environment, the DN regulator dramatically improves safety:

* reduces the number of dangerous close encounters;
* increases the minimum distance to agents;
* outperforms the baseline in safety for all seeds.

However, DN often sacrifices goal achievement:

* the goal is reached in only 2 out of 5 runs;
* in 3 out of 5 runs, DN prioritizes risk avoidance over reaching the goal.

This indicates that under strong external chaos, DN acts as a safety-priority mode.

## 5.2. Scenario `internal_conflict`

| Metric                | Baseline |      DN |
| --------------------- | -------: | ------: |
| Goal achievement      |    5 / 5 |   5 / 5 |
| Goal non-achievement  |    0 / 5 |   0 / 5 |
| Near-collision mean   |    0.000 |   0.000 |
| Oscillations mean     |    5.000 |   0.000 |
| Minimum distance mean |    0.818 |   1.479 |
| Path length mean      |   10.428 |  11.788 |
| Goal step mean        |  158.000 | 184.000 |
| DN better OSC count   |        — |   5 / 5 |
| DN better DIST count  |        — |   5 / 5 |

### Interpretation

In the internal conflict scenario, the DN regulator consistently suppresses decision oscillations:

* the baseline exhibits oscillatory behavior;
* DN eliminates oscillations in all 5 out of 5 runs;
* DN increases the minimum distance to agents;
* the goal is reached in all runs.

This demonstrates that DN can stabilize decision-making under symmetric ambiguity without losing navigability.

---

# 6. General Conclusion

The simulation series showed that the DN regulator operates not as a simple trajectory optimizer, but as a behavioral mode switching mechanism.

When external chaos `ΔN` increases, DN:

* improves safety;
* reduces dangerous close encounters;
* increases distance to agents;
* may sacrifice goal achievement.

When internal duality `ΔD` increases, DN:

* suppresses oscillations;
* stabilizes decision-making;
* preserves goal achievement.

Thus, the `ΔN–ΔD` model demonstrates two key behavioral modes:

* safety-priority mode;
* decision-stabilization mode.

---

# 7. Project Structure

```text
DeltaCore-Robot-Sim/
├── batch_outputs/
│   ├── batch_results_detailed.csv
│   └── batch_results_summary.csv
│
├── config.py
├── dn_controller.py
├── main.py
├── scenarios.py
├── simulation.py
├── visualization.py
│
├── README.md
├── requirements.txt
├── LICENSE
├── PATENT_NOTICE.md
└── .gitignore
```

---

# 8. Running the Simulation

Install dependencies:

```bash
pip install -r requirements.txt
```

Run the simulation:

```bash
python main.py
```

By default, batch validation is executed for two scenarios:

* `random_chaos`;
* `internal_conflict`.

Results are saved to:

```text
batch_outputs/
```

After the batch run is completed, plots are automatically generated for a representative seed.

---

# 9. Dependencies

Minimum dependencies:

```text
numpy
matplotlib
```

---

# 10. Output Files

After execution, the following files are created:

```text
batch_outputs/batch_results_detailed.csv
batch_outputs/batch_results_summary.csv
```

* `batch_results_detailed.csv` contains data for each scenario and seed.
* `batch_results_summary.csv` contains aggregated results by scenario.

---

# 11. Limitations

The current version is a research simulation testbed.

Limitations:

* the model is validated in a simplified 2D environment;
* agents are procedurally generated;
* real robot physics is not fully modeled;
* the DN regulator may be overly cautious in chaotic environments;
* the results do not represent a production-ready industrial controller.

---

# 12. Significance of the Results

Despite these limitations, the simulations demonstrate an important effect:

> Autonomous behavior can be regulated through the coordinates of external non-equilibrium `ΔN` and internal duality `ΔD`.

This makes it possible to view the DN regulator as a supervisory layer for autonomous systems capable of:

* improving safety;
* suppressing oscillations;
* stabilizing decision-making;
* changing behavioral modes depending on the state of the environment.

---

# 13. Intellectual Property

The core principles implemented in this project are the subject of an international patent application (PCT).

Details are provided in `PATENT_NOTICE.md`.

The source code is published exclusively for:

* scientific research;
* technology evaluation;
* non-commercial use.

Commercial use requires a separate licensing agreement.

---

# 14. Author

**Zhengis Tileubay**
Founder, DeltaCore Robotics
Kazakhstan

---

# 15. Contact

For collaboration, licensing, and technology integration inquiries:

* GitHub Issues
* GitHub Discussions
* LinkedIn
* Email
