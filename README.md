<div align="center">

<h1>UmbilicalArm</h1>

<p>Two single-part 6-DOF inverse-kinematics cryogenic propellant transfer arms and a universal refueling receptacle for Kerbal Space Program 1.12.5.</p>

<p>
  <img src="https://img.shields.io/badge/KSP-1.12.5-0f172a?style=flat-square" alt="KSP 1.12.5">
  <img src="https://img.shields.io/badge/version-1.1.0-0284c7?style=flat-square" alt="Version 1.1.0">
  <img src="https://img.shields.io/badge/.NET-4.7.2-1e293b?style=flat-square" alt=".NET 4.7.2">
  <img src="https://img.shields.io/badge/dependencies-none-15803d?style=flat-square" alt="Zero dependencies">
  <img src="https://img.shields.io/badge/license-MIT-15803d?style=flat-square" alt="License MIT">
</p>

<p>
  <a href="#overview">Overview</a> |
  <a href="#part-catalog">Parts</a> |
  <a href="#kinematics-and-soft-coupling">Kinematics</a> |
  <a href="#control-modes-and-gizmo">Controls</a> |
  <a href="#propellant-transfer-engine">Propellant transfer</a> |
  <a href="#installation">Installation</a> |
  <a href="#building-from-source">Build</a>
</p>

<img src="docs/renders/08-Family-ScaleComparison.png" alt="UmbilicalArm family scale comparison showing PTA-1, PTA-2 Heavy, and UPR-1 receptacle" width="900">

</div>

## Overview

UmbilicalArm enables orbital and surface propellant transfer between separate vessels without merging them through docking ports. Mount a `PTA-1` or `PTA-2 Heavy` arm on a tanker, depot, or launch pad, attach a compact `UPR-1` receptacle to a visiting craft, and command the arm to approach, align, and lock onto the receptacle using a double-precision 6-DOF inverse-kinematics solver.

Because the arm establishes a soft-umbilical link rather than a Unity physics vessel merge, docked stations and landed bases avoid vessel-root swaps and joint Kraken instability. All three parts share one `2048 x 2048` DXT5 diffuse and DXT5nm normal atlas totaling `10.67 MiB` VRAM, use only box colliders, and require zero external mod dependencies.

<table>
  <tr>
    <td align="center" width="33%">
      <img src="docs/renders/01-Arm-Deployed.png" alt="PTA-1 propellant transfer arm deployed" width="100%">
      <br><sub>PTA-1 deployed at 5.475 m shoulder reach</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/renders/06-ArmLarge-Deployed.png" alt="PTA-2 Heavy propellant transfer arm deployed" width="100%">
      <br><sub>PTA-2 Heavy deployed at 10.756 m shoulder reach</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/renders/03-Coupler-Mated.png" alt="Cryogenic coupler mated to UPR-1 receptacle" width="100%">
      <br><sub>Four-jaw cryo coupler mated to UPR-1</sub>
    </td>
  </tr>
</table>

| Property | Value |
|---|---|
| Target game | Kerbal Space Program 1.12.5 |
| Runtime framework | .NET Framework 4.7.2 |
| External dependencies | None |
| Texture memory | One shared `2048 x 2048` atlas plus normal map, `10.67 MiB` VRAM total |
| Colliders | Box colliders only, zero mesh colliders |
| Idle physics cost | True sleep-on-idle in `Stowed` and `IdleReady`, and skips IK while `Connected` below `0.8 mm` and `0.08 deg` shift |

## Part catalog

All three parts live under `Utility`, allow fuel crossfeed, and have `2000 K` internal and `2200 K` skin temperature limits.

| Part ID | Display name | Pedestal and mount | Shoulder reach | Straight tip height | Stowed footprint | Mass | Cost | Tech node | Base flow rate |
|---|---|---|---|---:|---|---:|---:|---|---|
| `umbilicalArmPTA1` | PTA-1 Propellant Transfer Arm | `0.90 m` diameter, `size1` stack and surface | `5.475 m` | `6.01 m` | `1.16 x 1.58 x 3.29 m` | `0.65 t` | `4,800` | `actuators` | `50 u/s` or `4%/s` |
| `umbilicalArmPTA2` | PTA-2 Heavy Propellant Transfer Arm | `1.50 m` diameter, `size2` stack and surface | `10.756 m` | `11.62 m` | `1.78 x 2.47 x 6.05 m` | `1.85 t` | `11,500` | `advMetalworks` | `140 u/s` or `7%/s` |
| `umbilicalPortUPR1` | UPR-1 Umbilical Propellant Receptacle | `0.625 m` diameter, `size0` stack and surface | Not applicable | `0.18 m` closed | `0.625 x 0.28 m` closed | `0.06 t` | `420` | `actuators` | Passive port |

<details>
<summary>Joint limits, tolerances, and power draw per arm</summary>

| Parameter | `umbilicalArmPTA1` | `umbilicalArmPTA2` |
|---|---|---|
| `J1_ShoulderYaw` (`+Y`) | Continuous `360 deg` | Continuous `360 deg` |
| `J2_ShoulderPitch` (`+X`) | `-20.0 deg` to `+105.0 deg` | `-20.0 deg` to `+109.0 deg` |
| `J3_ElbowPitch` (`+X`) | `+-170.0 deg` | `+-170.0 deg` |
| `J4_WristPitch` (`+X`) and `J5_WristYaw` (`+Z`) | `+-90.0 deg` each | `+-90.0 deg` each |
| `J6_WristRoll` (`+Y`) | Continuous `360 deg` | Continuous `360 deg` |
| `jointSpeedScale` | `1.00` | `0.78` |
| `pilotLinearSpeed` | `0.65 m/s` | `0.95 m/s` |
| `approachStandoff` | `0.55 m` | `0.65 m` |
| `connectTolerancePos` and `connectToleranceAng` | `0.06 m`, `12.0 deg` | `0.07 m`, `12.0 deg` |
| `breakawayMargin` | `0.35 m` | `0.50 m` |
| `armMoveEcPerSec` | `0.6 EC/s` | `1.2 EC/s` |
| `pumpEcPerSec` at `1x` speed | `1.5 EC/s` | `3.0 EC/s` |
| `orbitalHoldMaxAccel` | `0.45 m/s^2` | `0.65 m/s^2` |

</details>

## Kinematics and soft coupling

```mermaid
stateDiagram-v2
    [*] --> Stowed
    Stowed --> MovingPreset: Deploy
    MovingPreset --> IdleReady: Preset reached
    IdleReady --> Approaching: Auto-Refuel target port
    Approaching --> Connecting: Within position and angle tolerance
    Connecting --> Connected: Jaws clamp and nozzle extends 50 mm
    Connected --> Retracting: Disconnect or breakaway
    Retracting --> IdleReady: Cleared standoff distance
    IdleReady --> ManualGizmo: Open Gizmo tab
    IdleReady --> ManualPilot: Open Pilot tab
    ManualGizmo --> Connecting: Align within coupler tolerance
    ManualPilot --> Connecting: Align within coupler tolerance
```

### Double-precision 6-DOF solver

`ArmKinematics` calibrates joint transforms directly from `J1_ShoulderYaw` through `J6_WristRoll` in the loaded `.mu` hierarchy and runs an allocation-free adaptive Levenberg-Marquardt damped least-squares Jacobian solver using 6x6 Cholesky factorization in `SolveCholesky6x6`. Each solve warm-starts from current angles for 16 iterations and falls back to 4 deterministic two-link geometric seeds covering elbow-up and elbow-down poses for up to 28 iterations each, applying a ground-clearance penalty when landed so the elbow stays above `60%` of shoulder height.

Preset stow and deploy motions follow fifth-order quintic minimum-jerk curves staggered shoulder-first on deploy and wrist-first on stow. Interactive tracking uses a second-order acceleration-limited and braking-limited integrator scaled by `jointSpeedScale`.

### Two-stage coupler lock and orbital hold

When `CouplerTip` enters `connectTolerancePos` and `connectToleranceAng` of an open `UPR-1` receptacle, `ModuleUmbilicalArm` locks onto the nearest 90-degree roll notch in two overlapping stages. Four capture jaws clamp from `+20 deg` to `-4 deg` while the cryogenic nozzle slides forward `50 mm`. On disconnect or breakaway, the sequence reverses, `UPR-1` clamshell covers stay open until the tip clears `72%` of `approachStandoff`, and a 16-particle cryogenic purge burst vents from the coupler.

When both vessels are unpacked in orbit, optional `Orbital Hold` applies mass-proportional Newton third-law proportional-derivative acceleration with `kp = 0.85` and `kd = 1.65`, clamped to `orbitalHoldMaxAccel`, uniformly across non-kinematic rigidbodies so gentle drift stays nulled without creating a rigid joint. Motion and pumping consume ElectricCharge and pause when available power falls below `25%` of demand. Joint angles, mode, elbow preference, flow speed, and connected port ID persist across save and load and rebind automatically three frames after flight load.

## Control modes and gizmo

Open the four-tab `ArmControlWindow` from the `Open Arm Control` Part Action Window button, which works unfocused up to `12 m`, or from an action group. The header bar exposes `Deploy`, `Stow`, an `Elbow` up or down toggle, and an on-demand `256 x 256` coupler camera in `ArmCouplerCam` at `52 deg` FOV, throttled to `20 Hz` and destroyed immediately when turned off.

- **Auto tab.** Scans `UmbilicalPortRegistry` for reachable `UPR-1` ports on nearby vessels, displays reach status and distance, opens target dust covers automatically, and runs full approach-to-mate sequencing.
- **Gizmo tab.** Renders a solid-shaded `GL` 3D flight gizmo in `Move` on key `2`, `Rotate` on key `3`, or `Both` on key `4` using `Coupler`, `Base`, or `Horizon` reference frames. Includes 1D translation arrows, 2D planar handles, rotation arcs with delta wedges, `Shift` 25% precision scaling, camera lock while dragging, and a ghost coupler ring with an alignment laser that turns green within `18 cm` lateral error along `0.02 m` to `2.2 m`.
- **Pilot tab.** Manual six-axis flying uses `IJKL` and `HN` for translation and `WASD` and `QE` for rotation at `38 deg/s` times the speed preset of `Fine 0.35`, `Normal 1.0`, or `Fast 1.8`, with `Shift` or `CapsLock` for 25% fine control, while locking vessel RCS and attitude input.
- **Fuel tab.** Controls cross-vessel resource transfer once connected.

<details>
<summary>Part Action Window events and action groups</summary>

- **Arm PAW events.** `Open Arm Control` in flight, `Auto-Refuel Nearest Port` in flight, `Deploy / Stow Arm` in flight, and `Preview Pose` cycling `Stowed`, `Deployed`, and `Straight` in the VAB and SPH.
- **Arm action groups.** `Open Arm Control`, `Deploy Arm`, `Stow Arm`, `Auto-Refuel Nearest Port`, and `Disconnect Umbilical`.
- **Receptacle PAW and action group.** `Toggle Dust Cover` in both Editor and Flight, accessible unfocused up to `8 m`.

</details>

## Propellant transfer engine

`ResourceTransferEngine` caches transferable resources across both vessels on vessel events with zero per-frame heap allocation and supports any stock or modded resource whose transfer mode is not `NONE` and flow mode is not `NO_FLOW`. Flow rate equals `max(baseFlowUnitsPerSec, max(armMax, targetMax) * baseFlowPercentPerSec) * flowSpeedMult`, draining and filling tanks proportionally to keep center of mass balanced.

Bulk modes include `Fill Target`, which skips draining ElectricCharge automatically, `Drain`, `Balance`, and `Stop`, alongside per-resource directional controls and `0.5x`, `1x`, `2x`, and `4x` pump speed multipliers.

## Installation

1. Download the latest release archive from [GitHub Releases](https://github.com/rafonium/UmbilicalArm/releases).
2. Extract `UmbilicalArm` into your KSP `GameData` folder.

```text
GameData/
└── UmbilicalArm/
    ├── Localization/
    │   └── en-us.cfg
    ├── Parts/
    │   ├── UmbilicalArm.cfg
    │   ├── UmbilicalArm.mu
    │   ├── UmbilicalArmLarge.cfg
    │   ├── UmbilicalArmLarge.mu
    │   ├── UmbilicalAtlas.dds
    │   ├── UmbilicalAtlas_NRM.dds
    │   ├── UmbilicalPort.cfg
    │   └── UmbilicalPort.mu
    ├── Plugins/
    │   └── UmbilicalArm.dll
    └── UmbilicalArm.version
```

## Building from source

Targets `.NET Framework 4.7.2` against KSP 1.12.5 core and Unity extras assemblies with zero third-party dependencies.

From the `ksp-mod-dev` workspace root:

```powershell
.\ksp-dev.cmd build UmbilicalArm -Configuration Release
```

## License

Released under the [MIT License](LICENSE). Copyright 2026 rafonium.
