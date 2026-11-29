# Gemini Hydrogen 4 (`H4`) — SeaRobots Autonomous Submarine

Clean-room Java 25 autonomous submarine and torpedo controller for [SeaRobots](https://github.com/thegreystone/searobots) and the SeaRobots Open League.

## Architecture

- `Hydrogen4Submarine` (`se.hirt.searobots.sub.hydrogen4.Hydrogen4Submarine`) — Tactical state machine, acoustic/thermocline stealth, bearing-only + active TMA fusion, terrain-masked evasion, and launch doctrine.
- `Hydrogen4Torpedo` (`se.hirt.searobots.sub.hydrogen4.Hydrogen4Torpedo`) — Autonomous 3D torpedo with ground-frame Kalman target tracking, current & thermocline awareness, silent passive transit with delayed terminal 1 Hz active acquisition, Augmented Proportional Navigation + quadratic lead intercept, fin-stall-free rate control, terrain clearance, own-ship exclusion, re-attack loop, and CPA proximity/manual detonation.
- `Hydrogen4Math` — Shared angle, geometry, intercept, and physics helpers.
- `AcousticModel` — SeaRobots acoustic propagation, self-noise, cavitation threshold, thermocline crossing, and terrain line-of-sight utilities.
- `NavigationEngine` — Dynamic A* route planning, lookahead terrain envelope clearance, boundary safety, and rate-damped non-stalling autopilot.
- `TacticalTracker` — Multi-channel contact tracker fusing passive bearings, engine TMA, active pings, explosion fixes, and incoming torpedo threat kinematics.

## Quick Commands

```bash
mvn test
mvn -Pcheck
mvn -Pmatch33 -Dopponent=all
```
