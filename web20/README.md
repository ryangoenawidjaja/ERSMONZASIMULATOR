# Monza ERS Engineer Challenge — Engineering Learning Edition

Open `index.html` locally or upload all four files to the root of a GitHub Pages repository.

## Changes
- Larger code-drawn F1 car; original 30-second resilient 30 Hz animation retained.
- Explanations for all four pit-wall controls and live settings summary.
- Four separate telemetry charts: speed, battery energy, deployment power, regenerative power. Hover to inspect exact modeled sample values; click speed chart to locate the car.
- Track phase indicator and chart shading: green recovered, blue deployed, amber braking without recovery.
- Post-run engineering feedback on input settings, recovered and deployed energy, remaining charge, reserve compliance, and limits.
- Deployment-intensity sweep (0–100%) and regeneration-intensity sweep (25–100%), keeping other settings fixed.

## Model limits
This is an educational simplified F1-like vehicle/ERS model, not FIA-certified telemetry. Electrical power is capped at 350 kW, battery capacity is 4 MJ, recovery efficiency is 75%, deployment efficiency is 90%, and initial battery energy is 2 MJ. Results should be interpreted within the assumptions of the model.


## Telemetry Pro visual update
Four charts now have neon-gradient fills, subtle glowing traces, more legible axes, energy-state overlays, legends, and crosshair hover readouts. The simulation equations, car animation, and 30-second playback are unchanged.


## Live telemetry update
- Run Animated Lap is prominently located directly under Pit Wall Controls.
- F1 car is approximately 12% larger than the previous Telemetry Pro version.
- Phase status moved to the top right of the track panel to avoid the Turn 7 label.
- During the 30-second playback, telemetry lines progressively extend across the distance axis. The cursor and four chart series update at 10 Hz; simulated lap-time calculations are unchanged.
- Before/after playback, full-run graphs remain available for hover inspection.


## Visual systems upgrade
Playback selector 1×–5× changes visual speed only. The live systems panel contains **illustrative synthetic tire temperature indicators** derived from speed and braking; these are not measurements or validated tire-thermal predictions. The MGU-K energy flow uses modeled regenerative and deployment power, and the battery energy comes from the simulator's accounting. Telemetry metrics are scrollable so residuals remain accessible.


### Layout update
The estimated tire-temperature car and four temperature indicators now sit in a compact upper-right inset inside the Monza track panel. The right-hand column prioritizes live energy flow and live numerical telemetry, reducing scrolling. The tire values remain illustrative, not physical temperature predictions.

## Live Lap track width update
Restores the original compact Home page proportions. The Live Lap circuit roadway is now substantially thicker (56 px outer, 48 px edge, 43 px asphalt at CSS resolution) while preserving the original centerline, labels, car, and physics. The Home preview track retains its prior stroke width.


## Live activity trail
The Live Lap track progressively paints the roadway behind the car. Green = battery regeneration; orange = braking without regeneration; blue = battery-powered MGU-K deployment; yellow = accelerating without MGU-K deployment; gray = coasting. Each road segment is assigned one category using modeled energy and speed data. The trail resets when a new lap starts; the full trail remains visible after finishing. These are educational model classifications, not real-world telemetry.


Continuous activity trail: adjacent same-color road segments are drawn as one continuous path. Brief 1–3 sample flickers are smoothed to reduce alternating blue/yellow striping. This is a visual smoothing treatment; the ERS physics and numeric telemetry remain unchanged.


## Dual-layer braking and ERS activity trail
The orange **outer band** shows every one of the model's six braking zones,
including when the MGU-K is recovering energy. The **inner band** shows the
primary modeled energy/driving activity: green = regenerative recovery,
blue = deployment, yellow = accelerating without deployment, gray = coasting.
Braking without recovery is orange in both layers. This is a visualization
change only: the battery, speed, lap-time and energy accounting are unchanged.
The colored road progressively appears behind the car.


## Smooth, seamless activity trail
Both the braking outer band and inner energy-activity band use rounded line ends and joins. Adjacent road samples are connected into continuous same-color paths, preserving color changes without blocky square ends. Turn marker dots remain visible on top. This is a rendering-only change; simulated values are unchanged.


Playback speed: 1× = 30 s; 2× = 15 s; 3× = 10 s; 4× = 7.5 s; 5× = 6 s. Only visual playback changes.

## Playback controls
On the Live Lap tab, **Run Animated Lap** starts a new 30-second-at-1× visualization.
**Pause** freezes the car and the progressive graphs at their current distance;
**Resume** continues from the same point, without restarting or skipping ahead.
**Reset Lap** stops playback, moves the car back to the start and clears the
progressive trail and telemetry timeline. It preserves the chosen strategy,
deployment, regeneration, reserve, and playback speed. **Reset Settings** still
restores the pit-wall inputs. Changing playback speed during a lap changes
visual playback only, not the physical simulation.


## Seamless high-contrast trail
The activity trail uses a vivid palette: coral = braking (outer band),
neon green = recovery, electric cyan = deployment, racing yellow =
acceleration without MGU-K, slate = coasting. Connected runs use
butt-ended strokes and filled junctions to reduce dot-like artifacts.
The physical simulation and pause/resume/reset controls are unchanged.
