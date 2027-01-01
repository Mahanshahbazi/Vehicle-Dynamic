# Model notes and reproducibility

The original Persian reports and submission archives are preserved unchanged. The organized MATLAB sources incorporate the following revisions. Report plots are historical and may not match the revised sources until the simulations are rerun in MATLAB.

## Longitudinal dynamics

- Bisection checks the root bracket and terminates with a finite iteration limit.
- Acceleration integration checks for failed convergence, prevents indexing beyond the final gear following a gear shift, and retains the terminal time/speed sample.
- The minimum-fuel gear search uses the same lower and upper RPM bounds as the fuel-use curves (1500–5550 rpm); its intermediate fuel units are g/h, converted to kg/h in the calling script.
- The original engine, vehicle, transmission and tire parameters remain the basis of the model. Polynomial torque extrapolation and idealized driveline behavior should be interpreted with care.

## Lateral dynamics

- Front and rear static loads use the opposite longitudinal moment arms relative to the center of gravity: front load = weight × rear arm / wheelbase.
- Tire cornering stiffness is expressed in N/degree in the original model. The understeer gradient is converted to radians before evaluating characteristic or critical speed.
- The original steering inputs and two loading cases are retained. The historical trajectory and steering classification may therefore differ from rerun results.

## Ride and suspension

- Road datasets are located relative to the script rather than the MATLAB working directory.
- Type D PSD uses the Type D signal and its own sampling frequency.
- Welch window length is bounded by the available acceleration samples.
- The acceleration frequency response is evaluated from the original mass, damping and stiffness matrices using the complex dynamic stiffness matrix, instead of an approximate product of modal factors.
- The road bump is constrained to real nonnegative heights; time histories are plotted against time with corrected axis labels.
- Original model masses, suspension parameters, road profiles and excitation speeds are unchanged. The original report's comfort comparison is not a validated standard assessment.

## Braking dynamics

- Numerical grid lookups use nearest samples rather than exact floating-point equality.
- Duplicate plot properties in the two-stage plots are corrected.
- The idealized constant-friction stopping calculation reports both modeled friction coefficients separately. It assumes level ground and instantaneous friction-limited deceleration, and omits reaction time, transient effects and other real-world conditions.
- The coursework's reference lines are not evidence of compliance with a braking regulation.

## Execution status

The reorganized sources have been reviewed statically; full MATLAB execution of the revised four studies is not recorded here. Original report figures are retained as historical outputs rather than represented as fresh simulations.

The original RAR submissions under [archive/original-submissions](../archive/original-submissions/) retain the original sources and report copies.
