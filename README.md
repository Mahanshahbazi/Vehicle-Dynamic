# Vehicle Dynamics — MATLAB Engineering Projects

A collection of four vehicle dynamics studies from my undergraduate mechanical engineering coursework. I used MATLAB to model vehicle performance, handling, ride response and braking under different operating conditions.

**Author:** Mahan Shahbazi  
**Tools:** MATLAB · numerical simulation · engineering modeling · signal processing

## Projects

| Project | Engineering focus | Materials |
| --- | --- | --- |
| 01 — Longitudinal dynamics | Engine torque, traction, gear ratios, acceleration, gradeability and fuel consumption | [MATLAB](projects/01-longitudinal-dynamics/matlab/) · [Report (PDF)](projects/01-longitudinal-dynamics/report.pdf) |
| 02 — Lateral dynamics | Steering response, yaw rate, load-dependent tire stiffness and trajectory | [MATLAB](projects/02-lateral-dynamics/matlab/) · [Report (PDF)](projects/02-lateral-dynamics/report.pdf) |
| 03 — Ride and suspension | Quarter-car model, modal analysis, road excitation, PSD and RMS | [MATLAB and data](projects/03-ride-and-suspension/matlab/) · [Report (PDF)](projects/03-ride-and-suspension/report.pdf) |
| 04 — Braking dynamics | Axle load transfer, braking force distribution and friction-limited stopping | [MATLAB](projects/04-braking-dynamics/matlab/) · [Report (PDF)](projects/04-braking-dynamics/report.pdf) |

## 01. Longitudinal dynamics

Performance modeling using Peugeot 405 parameters: engine torque curve fitting, tractive force across gears, CVT comparison, top-speed force balance, 0–100 km/h acceleration, hill climbing and fuel consumption estimates.

![Tractive force versus speed across gears](projects/01-longitudinal-dynamics/figures/tractive-force.png)

## 02. Lateral dynamics

A planar vehicle model with lateral velocity, yaw rate and heading response under ramp-hold and sinusoidal steering inputs. The scripts compare two vehicle loading conditions using load-dependent tire cornering stiffness and integrate the resulting trajectory.

![Vehicle trajectory comparison](projects/02-lateral-dynamics/figures/vehicle-trajectory.png)

## 03. Ride and suspension

A two-degree-of-freedom quarter-car model with sprung and unsprung masses, suspension stiffness and damping, and tire stiffness. Includes modal analysis, time-domain response to supplied Type B and Type D road profiles, frequency-domain analysis and a simulated road bump.

![Example body acceleration power spectral density](projects/03-ride-and-suspension/figures/body-acceleration-psd.png)

The original road profiles are included as [Type B](projects/03-ride-and-suspension/matlab/data/TypeB.xls) and [Type D](projects/03-ride-and-suspension/matlab/data/TypeD.xlsx).

## 04. Braking dynamics

An academic model of braking force distribution between the front and rear axles, incorporating longitudinal load transfer, different road friction coefficients and two-stage proportioning. The scripts explore idealized stopping time and distance.

![Brake force distribution analysis](projects/04-braking-dynamics/figures/brake-force-proportioning.png)

## Running the simulations

Clone the repository, open MATLAB, and change the current folder to the relevant project's `matlab` directory.

| Project | Entry point(s) |
| --- | --- |
| Longitudinal | `Project1.m` (combined study); `Question1.m` through `Question5.m` (individual questions) |
| Lateral | `Q1_Q2_Proj2.m`, `Q3_Proj2.m` |
| Ride and suspension | `Proj3.m` |
| Braking | `Proj4_A.m`, `Proj4_B.m`, `Proj4_C.m`, `Proj4_D.m` |

The ride study requires MATLAB's Signal Processing Toolbox for Welch PSD estimation and windowing, and a MATLAB release supporting `readmatrix`. Keep the road datasets in the supplied `data/` folder.

## Reports and results

The embedded figures come from the original coursework reports (written in Persian). They illustrate the submitted simulations, not newly regenerated results from the revised scripts. The original reports and submission archives are preserved for reference.

See [model notes](docs/model-notes.md) for calculation conventions, source revisions and limitations. These are educational simulations, not experimentally validated vehicle designs or evidence of regulatory compliance.
