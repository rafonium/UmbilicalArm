# UmbilicalArm

UmbilicalArm adds two single-part 6-DOF inverse-kinematics cryogenic propellant transfer arms and a universal refueling receptacle for Kerbal Space Program 1.12.5. All three parts share one 2048x2048 texture atlas and use only primitive box colliders.

![UmbilicalArm part family scale comparison](docs/renders/08-Family-ScaleComparison.png)
![PTA-1 propellant transfer arm deployed](docs/renders/01-Arm-Deployed.png)
![PTA-2 Heavy propellant transfer arm deployed](docs/renders/06-ArmLarge-Deployed.png)
![Cryogenic coupler mated to UPR-1 receptacle](docs/renders/03-Coupler-Mated.png)

## Parts included

| Part | Config name | Extended reach | Pedestal | Tech node | Base pump rate |
|---|---|---:|---:|---|---|
| PTA-1 Propellant Transfer Arm | `umbilicalArmPTA1` | 6.01 m (5.48 m shoulder) | 0.90 m (`size1` or surface) | `actuators` | 50 units/s or 4%/s |
| PTA-2 Heavy Propellant Transfer Arm | `umbilicalArmPTA2` | 11.62 m (10.76 m shoulder) | 1.50 m (`size2` or surface) | `advMetalworks` | 140 units/s or 7%/s |
| UPR-1 Umbilical Propellant Receptacle | `umbilicalPortUPR1` | 0.18 m height | 0.625 m (`size0` or surface) | `actuators` | Mates with both PTA-1 and PTA-2 Heavy |

## Controls and kinematics

- **One-click auto-connect.** Targets the nearest compatible `UPR-1` receptacle, solves an unobstructed approach path, and mates the cryogenic coupler automatically.
- **3D flight gizmo and keyboard pilot.** Press `2` for translation, `3` for rotation, or `4` for combined 6-DOF positioning in either Live Follow or Plan and Execute mode. Keyboard controls support camera, tool, or base reference frames via `IJKL`, `HN`, `WASD`, `QE`, and `Shift` for fine motion.
- **Coupler camera and editor pose preview.** Toggle an on-demand 20 Hz Coupler Cam picture-in-picture feed during docking, or preview `Stowed`, `Deployed`, and `Extended` poses in the VAB and SPH.
- **Cleared disconnect sequence.** On disconnect, `UPR-1` clamshell dust covers remain open at 105 degrees until the capture jaws release, the nozzle retracts 50 mm, and `CouplerTip` exits the cover sweep along `MateNode.up`.

## Performance and asset budget

- **Zero-GC 6-DOF solver.** A pure-math `double` struct Jacobian damped-least-squares and 6x6 Cholesky solver runs in 5 to 6 microseconds per solve with 0 bytes of heap allocation across 10,000 consecutive solves.
- **Verified joint limits and sleep on idle.** Joint stops enforce `J2` between -20 and +105 degrees on `PTA-1`, -20 and +110 degrees on `PTA-2 Heavy`, and `J4`/`J5` between -90 and +90 degrees. Stowed or stationary arms sleep at 0.00 ms CPU cost.
- **Shared VRAM and physics budget.** All three `.mu` models share one 2048x2048 DXT5 plus DXT5nm atlas (10.67 MiB total VRAM, `KSP/Bumped Specular`, no emissive map) and 11 total primitive `MuColliderBox` colliders (5 on `PTA-1`, 5 on `PTA-2 Heavy`, and 1 on `UPR-1`).

## Requirements and installation

Requirements:

- Kerbal Space Program 1.12.5 (zero external plugin dependencies)

Installation:

1. Download `UmbilicalArm.zip` from [GitHub Releases](https://github.com/rafonium/UmbilicalArm/releases).
2. Extract `GameData/UmbilicalArm/` into `<KSP>/GameData/`.

## Building from source

Compile `src/UmbilicalArm.csproj` targeting `.NET Framework 4.7.2` against KSP 1.12.5 managed assemblies with `<Private>false</Private>` on all KSP and Unity references.

## License

MIT License. See [LICENSE](LICENSE).
