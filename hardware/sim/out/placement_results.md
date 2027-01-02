# Vacuum placement study (first pass, estimated vacuum)

Rover alone (EST mass model): 1130 g, CoM 46 mm behind the axle, 66 mm high -> caster carries 37%, tips forward at 0.70 g braking.
Vacuum EST: 140 mm x Ø56 mm, 156 g, CoM 62% from the nozzle.

| Placement | CoM vs axle | Caster load | Tips at braking | Collisions | Lidar blocked | Camera view blocked | Extra swept radius | Nozzle drop, 5 mm bump at caster |
|---|---|---|---|---|---|---|---|---|
| Upright 90° | 29 mm behind | 23% | 0.42 g | 0 | 0° | 91% | 0 mm | 3.0 mm |
| Upright 70° | 32 mm behind | 26% | 0.48 g | 6 + floor | 0° | 49% | 0 mm | 2.9 mm |
| Upright 55° | 35 mm behind | 28% | 0.53 g | 21 + floor | 0° | 0% | 0 mm | 2.7 mm |
| Crosswise + floor head | 26 mm behind | 21% | 0.42 g | 0 | 0° | 0% | 0 mm | 3.1 mm |
| Lengthwise on top + duct | 39 mm behind | 31% | 0.57 g | 16 | 0° | 0% | 0 mm | 2.1 mm |

Braking reference: typical stop ≈ 0.3 g, hard e-stop ≈ 0.5 g. A placement should tip only above the e-stop value, and keep the caster loaded (≥ 15 %) for steering.

- **Upright 90°**: nozzle down at the front, body leaning back 0° from vertical.
- **Upright 70°**: nozzle down at the front, body leaning back 20° from vertical.
- **Upright 55°**: nozzle down at the front, body leaning back 35° from vertical.
- **Crosswise + floor head**: vacuum lying across the front bumper, printed elbow + 150 mm slot floor head.
- **Lengthwise on top + duct**: vacuum lying on the top plate under the lidar tower, nozzle forward into a printed duct down the front.
