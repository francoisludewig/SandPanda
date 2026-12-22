# SandPanda

*[Version française](README.fr.md)*

**SandPanda** is a discrete element method (DEM) code for simulating granular materials. It computes
the motion of every grain and the contact forces between grains and with the walls of a container,
time step after time step.

It was designed for research on granular packings in containers: deposition, compaction by taps,
wall-induced convection, mechanics of packings at rest.

> SandPanda is part of a suite of five programs (see [The SandPanda ecosystem](#the-sandpanda-ecosystem)).
> Technical details (file formats, options, architecture) are in the appendix
> [docs/TECHNICAL.md](docs/TECHNICAL.md).

## Features

**Grains**
- Spheres of different radii, grouped into species.

**Container**
- Planes, disks, cones and cylinders (a cylinder is a cone with equal radii), elbows.
- Moving walls: translational and rotational velocities of the form A0 + A1 sin(ωt + φ).
- Gravity with a fixed or rotating direction.

**Contacts**
- Normal force: damped linear spring, set by the stiffness k and the restitution coefficient e.
- Two tangential models:
  - **dynamic** model: Coulomb friction;
  - **static** model: tangential spring with contact memory, coefficients μs and μd. It produces
    packings that are truly at rest.
- Optional rolling resistance.

**Simulation modes**
- Simple **evolution** over a given duration (default mode).
- **Compaction**: a series of sinusoidal taps of reduced acceleration Γ and frequency f, each followed
  by a relaxation.
- **A single tap**, to study the response to it.
- **Restart** of a simulation from its last saved state.

**Output**
- Positions, orientations and velocities of the grains and walls at regular intervals.
- Complete state for a restart or to prepare a new simulation (`Start_stop/`).

**Computation**
- Neighbour search with linked cells.
- OpenMP parallelisation of grain–grain contact detection and force computation.

## Building

Requirements: a C++20 compiler (GCC or Clang), CMake ≥ 3.5 and OpenMP. The code is developed and used
on Linux and macOS.

```bash
git clone https://github.com/francoisludewig/SandPanda.git
cd SandPanda
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=OpenMP ..    # parallel version (recommended)
make -j
make install                          # installs SandPanda in ~/.local/bin
```

| `CMAKE_BUILD_TYPE` | Use |
|---|---|
| `OpenMP` | parallel, optimised version (`-O3 -march=native`) |
| `Release` | optimised sequential version |
| `Debug` | sequential debug version, with `gprof` profiling |

## Quick start

A simulation is a **directory** containing an `Export/` subdirectory with the initial files. They are
usually prepared with [SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign)
(three files must be added after the export, see the [appendix](docs/TECHNICAL.md#input-files-export)).

```bash
# Simple evolution (duration and recording interval set in Export/data.txt)
OMP_NUM_THREADS=8 SandPanda -d /path/to/simulation/

# Compaction: taps 1 to 1000, Γ = 4, f = 25 Hz
SandPanda -d /path/to/simulation/ -mc 1 1000 4 25

# A single tap, Γ = 4, f = 25 Hz
SandPanda -d /path/to/simulation/ -ot 4 25

# Restart from the last saved state
SandPanda -d /path/to/simulation/ -r
```

SandPanda creates `Out/` (one file per record) and `Start_stop/` (last complete state) in the
simulation directory. The number of threads is set with the `OMP_NUM_THREADS` environment variable.

### Main options

| Option | Effect |
|---|---|
| `-d directory/` | simulation directory |
| `-mc n0 n1 Γ f` | compaction: taps n0 to n1, reduced acceleration Γ, frequency f (Hz) |
| `-ot Γ f` | a single tap |
| `-r` | restart from `Start_stop/` |
| `-e x`, `-mu x`, `-mur x` | override the restitution, friction and rolling resistance of `data.txt` |
| `-t0 t`, `-t1 t`, `-fps n` | start time, end time, number of records per second |
| `-tgz` | archive the simulation directories at the end |

The full list is in the [technical appendix](docs/TECHNICAL.md#command-line-options).

## Tests

`IntegrationTests/` contains reference cases in a box and in a cone. `tests.sh` reruns each case and
compares the final state (`Start_stop/`) with the reference:

```bash
cd IntegrationTests
sh tests.sh /absolute/path/to/SandPanda /absolute/path/to/IntegrationTests
```

## The SandPanda ecosystem

```mermaid
flowchart LR
    D["SandPandaDesign<br/>setup design"] -->|"Export/"| S["SandPanda<br/>DEM simulation"]
    Q["SandPandaScheduler<br/>job queue"] -->|starts| S
    S -->|"Out/"| V["SandPandaViewer<br/>visualisation"]
    S -->|"Out/"| A["SandPandaAnalytics<br/>post-processing"]
    S -->|"Start_stop/"| D
```

| Program | Role |
|---|---|
| [SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign) | Graphical interface (Qt): builds the container and the grains, sets the parameters; writes `Export/` |
| **SandPanda** | Simulation engine |
| [SandPandaScheduler](https://github.com/francoisludewig/SandPandaScheduler) | Job queue for simulations on a compute server |
| [SandPandaViewer](https://github.com/francoisludewig/SandPandaViewer) | 3D visualisation (Qt/OpenGL) of finished simulations, image and video export |
| [SandPandaAnalytics](https://github.com/francoisludewig/SandPandaAnalytics) | Post-processing: packing fraction, energy, convection |

## Work in progress

- Export of contact forces (options `-oc` for text and `-ocv` for a compact binary format), including
  the contacts of all OpenMP threads — [PR #5](https://github.com/francoisludewig/SandPanda/pull/5).

## Author

François Ludewig.

## Licence

No licence has been chosen for this repository yet. Without a licence, the code can be read, but all
rights remain reserved by the author.
