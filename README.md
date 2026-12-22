<a href="https://discord.gg/5GT9C5Z9QB"><img alt="Join us on Discord" src="https://img.shields.io/badge/Join%20us%20on%20Discord-5865F2?style=for-the-badge&logo=discord&logoColor=white" height="40"></a>

## Aero

Replaces Stormworks air physics with a voxel aerodynamics model ported from [Ferram Aerospace Research Continued](https://github.com/KSPModStewards/Ferram-Aerospace-Research) (FAR) with major improvements and tweaks to fit Stormworks' blocky nature, along with workbench analysis and in-flight tools.

- Voxel aerodynamics, blade-element propellers and rotors, ground effect, vortex ring state, and jet ram-air thrust.
- Workbench **Aero wings** toolbar for marking wings, control surfaces, and aerofoil presets, plus the `F7` analysis window (AoA/Mach sweeps, stability derivatives, area ruling, voxel view).
- In-flight `F9` flight data and force/stall overlays, `F8` vehicle list with camera tracking, wingtip vortices, condensation, rotor blur, and G-force effects.
- Multiplayer host-to-client sync for settings and effects.

## Mechanisms

Workbench tools for checking and animating jointed assemblies. Was originally part of Aero to allow dynamic analysis of different swing-wing angles, effect of dihedral/anhedral angle, checking how much drag airbrakes produce, etc. but I decided to split it off since it is also useful standalone and has grown to be more like a CAD's motion study.

- **Mechanisms** toolbar mode to check joint mobility, flag locked loops, and sweep sub-grids for collisions across their travel.
- **Fixed** tool to pick which sub-grids stay stationary during joint movement.
- **Workbench Angle** / **Offset** sliders on joint config panels to pose sub-grids in the editor.
- **Sequences** timeline window to animate multiple joints in order.

## Install

### SWML (alpha)

SWML compatibility has had limited testing. If you hit a conflict, report the enabled mods and their versions along with the logs below.

1. Install the [Stormworks Mod Loader (SWML)](https://swml.kivts.net/install).
2. In the SWML launcher, use **Add mod…** to import `stormworks_aero_swml.zip` and/or `stormworks_mechanisms_swml.zip` from Releases.
3. Enable the mods and launch Stormworks from SWML. Restart the game after adding or updating a mod.

### Proxy loader

Use the proxy loader below if you prefer to launch straight into Stormworks from Steam.

1. Install the [proxy mod loader](https://github.com/dongfengmissile/stormworks_proxy_mod_loader): place its `dbghelp.dll` next to `stormworks64.exe`. On Linux (Proton), set the game's Steam launch options to:
   ```
   WINEDLLOVERRIDES="dbghelp=n,b" %command%
   ```
2. Download `StormworksAero.dll` and/or `StormworksMechanisms.dll` from Releases (or build them below) and copy them into `<Stormworks>/Mods/`.


Plugin logs go to `%LOCALAPPDATA%\swml\logs\mods\` under SWML, or `<Stormworks>/UserData/logs/` (`aero.log` / `mechanisms.log`) with the proxy loader.

## Build

Requires Rust and the `x86_64-pc-windows-gnu` target (plus the MinGW-w64 POSIX cross-compiler on Linux):

```sh
rustup target add x86_64-pc-windows-gnu
cargo build --release --target x86_64-pc-windows-gnu --workspace --lib
```

Or with verbose diagnostic logging enabled:

```sh
cargo build --target x86_64-pc-windows-gnu --features logging --workspace --lib
```

For SWML (requires Python 3; on Windows `x86_64-pc-windows-msvc` also works with static CRT configured in `.cargo/config.toml`):

```sh
cargo build --target x86_64-pc-windows-gnu --profile swml --no-default-features --features swml --workspace --lib
python3 swml/package.py target/x86_64-pc-windows-gnu/swml target/swml-packages
```

## Credits & License

- Aerodynamics model ported from FAR Continued (Ferram Aerospace Research, © ferram4 and the KSPModStewards contributors).
- Licensed under the GNU General Public License v3.0 ([LICENSE](LICENSE)). Third-party crate licenses are listed in [THIRD_PARTY_NOTICES.txt](THIRD_PARTY_NOTICES.txt).
- Not affiliated with or endorsed by the developers or publishers of Stormworks: Build and Rescue. Stormworks: Build and Rescue and all related content are the property of their respective owners.
