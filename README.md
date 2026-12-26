# Perseus Simulation

Gazebo simulation of ROAR's Perseus rover, used for testing code from
[perseus-v3](https://github.com/ROAR-QUTRC/perseus-v3).

**There is no simulation code on `main`.** Each competition has its own branch,
so pick the one you need:

| Branch | Competition | Default arena |
| --- | --- | --- |
| [`ARCh`](https://github.com/ROAR-QUTRC/perseus-sim/tree/ARCh) | Australian Rover Challenge (ARCh) | ARC 2026 Mapping & Autonomous arena |
| [`Lunabotics`](https://github.com/ROAR-QUTRC/perseus-sim/tree/Lunabotics) | Lunabotics | Lunabotics arena, with a random start in the starting zone |

## Getting started

Clone the branch for your competition:

```bash
# Australian Rover Challenge
git clone -b ARCh https://github.com/ROAR-QUTRC/perseus-sim.git

# Lunabotics
git clone -b Lunabotics https://github.com/ROAR-QUTRC/perseus-sim.git
```

If you have already cloned the repository, switch with `git switch ARCh` or
`git switch Lunabotics`.

Then install [pixi](https://pixi.sh) and, from the repository root, run:

```bash
pixi run sim      # build and launch the simulation
pixi run teleop   # in a second terminal: drive with the keyboard
```

See the README on each branch for full setup instructions and launch options.

## Contributing

Base your work on the competition branch it is for, and open the pull request
against that branch, not `main`. The two branches have diverged, so a fix that
both need has to be applied to each one.
