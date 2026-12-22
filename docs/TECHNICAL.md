# SandPanda — technical appendix

*[Version française](TECHNIQUE.md)*

This document describes how a simulation is organised, the file formats, the command-line options and
the code architecture. It matches the `master` branch (version 5.2).
For a general presentation, see the [README](../README.md).

All quantities are in SI units (m, kg, s, N). Text files are tab-separated.

## Contents

- [Simulation layout](#simulation-layout)
- [Input files (`Export/`)](#input-files-export)
- [Output files (`Out/`, `Start_stop/`)](#output-files-out-start_stop)
- [Command-line options](#command-line-options)
- [Physical model](#physical-model)
- [Code architecture](#code-architecture)
- [Parallelisation](#parallelisation)
- [Known limitations](#known-limitations)

## Simulation layout

```
simulation/
├── Export/          initial files (written by SandPandaDesign)
│   ├── data.txt             gravity, time, contact model, linked cells
│   ├── container.txt        walls (planes, disks, cones, elbows)
│   ├── grain.txt            spheres
│   ├── particleSpecies.txt  contains 0
│   ├── particle.txt         contains 0
│   └── hollowBall.txt       contains 0
├── Out/             one set of files per record n (created by SandPanda)
├── Start_stop/      last complete state, for a restart (-r) or a new simulation
└── option.txt       command-line options used (written at start-up)
```

The time between two records (`dts`) is set in `data.txt`.
Record n corresponds to time t = t0 + n·dts.

## Input files (`Export/`)

These files are normally produced by
[SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign). Their format is described here so
that they can be prepared or edited by hand.

**All six files are required.** `particleSpecies.txt`, `particle.txt` and `hollowBall.txt` simply
contain `0`. SandPandaDesign does not write these three files: create them after the export, for
example with `for f in particleSpecies particle hollowBall; do echo 0 > Export/$f.txt; done`.

### `data.txt`

The file is read as a sequence of values, in this order:

| Line | Content |
|---|---|
| 1 | gravity direction (nx, ny, nz) |
| 2 | gravity orientation: quaternion (q0, q1, q2, q3) |
| 3–5 | rotation of the gravity direction about x, y, z: sinusoids `a0 a1 ω φ` |
| 6 | gravity magnitude g (m/s²) |
| 7 | `dt TIME Total`: time step, current time, end time |
| 8 | `Nsp`: number of species |
| 9 | `model e μ1 μ2 k`: tangential model (0 dynamic, 1 static), restitution, friction (μ, μ for model 0; μs, μd for model 1), normal stiffness |
| 10 | `dts t0`: interval between records, time of the first record |
| 11–12 | lower and upper corners of the linked-cell domain |
| 13 | cell size (ax, ay, az), at least one grain diameter |
| 14 | number of cells (Nx, Ny, Nz) |

Each sinusoid has the form a0 + a1 sin(ωt + φ).

### `grain.txt`

First line: number of spheres. Then 5 lines per sphere:

```
x  y  z                 position
q0 q1 q2 q3             orientation (quaternion)
vx vy vz                velocity
wx wy wz                angular velocity
r  m  I  sp  -9         radius, mass, moment of inertia, species, -9
```

### `container.txt`

First line: numbers of planes, disks (`PlanR`), cones and elbows. Then each wall, in this order. Each
wall starts with its position, its orientation (quaternion) and six velocity sinusoids (vx, vy, vz,
ωx, ωy, ωz), followed by its own dimensions. For a cone these are `h r0 r1 dr` (height, bottom radius,
top radius). A cylinder is a cone with r0 = r1.

## Output files (`Out/`, `Start_stop/`)

| File | Content |
|---|---|
| `Out/grain_<n>.txt` | spheres at record n |
| `Out/container_<n>.txt` | walls at record n |
| `Start_stop/*` | complete state, same format as `Export/` (restart, or starting point of a new simulation) |

### `Out/grain_<n>.txt`

First line: number of spheres. Then one line per sphere:

```
n  sp  r  x  y  z  q0 q1 q2 q3  vx vy vz  wx wy wz  -9  -9
```

`n` is the sphere index.

## Command-line options

`SandPanda -h` prints the help.

**Directory and modes**

| Option | Effect |
|---|---|
| `-d directory/`, `-directory` | simulation directory (default: current directory) |
| `-me`, `-modeevolution` | simple evolution up to `Total` (default mode) |
| `-mc n0 n1 Γ f`, `-modecompaction` | compaction: taps n0 to n1, reduced acceleration Γ, frequency f (Hz); each tap is followed by a relaxation |
| `-ot Γ f`, `-onetap` | a single tap |
| `-r`, `-restart` | restart from `Start_stop/` |
| `-tgz` | archive `Out/`, `Start_stop/` and `Export/` as `.tgz` at the end, then delete the directories |

**Parameters overridden at start-up** (they replace the values in `data.txt`)

| Option | Effect |
|---|---|
| `-e x` | restitution coefficient |
| `-mu x` | friction coefficient (μ, μs and μd) |
| `-mur x`, `-rollingresistance x` | rolling resistance coefficient (e.g. 0.005); 0 = disabled |
| `-cg` | cancels gravity |
| `-fps n` | n records per second (dts = 1/n) |
| `-t0 t` | start time |
| `-t1 t` | end time |
| `-nn i angle` | noise on the normal of plane i (all planes if i = -1), angle in degrees |

**Initial state of the grains**

| Option | Effect |
|---|---|
| `-vc`, `-velocitycancel` | sets all velocities to zero |
| `-vrdm V W`, `-velocityrandom V W` | random velocities of amplitudes V (translation) and W (rotation) |

**Monitoring**

| Option | Effect |
|---|---|
| `-m name script` | progress monitoring: at each record, runs `python3 script name t Total pid` (example: `Ressources/bridgeToInflux.py`, to InfluxDB) |
| `-v`, `-version` | prints the version |

## Physical model

- **Normal force**: linear spring of stiffness k, with a viscous damping chosen to give the restitution
  coefficient e:
  γ = √(4 m_eff k / (1 + (π / ln e)²)).
- **Tangential force**:
  - model 0 (dynamic): Coulomb friction with coefficient μ;
  - model 1 (static): tangential spring whose elongation is stored from one step to the next for each
    contact (`ElongationManager`), capped by the Coulomb criterion (μs to stay stuck, μd when sliding).
- **Rolling resistance** (if μr > 0): torque of magnitude μr R_eff N opposing the relative rolling
  velocity.
- **Integration**: positions are advanced in two half-steps around the force computation (leapfrog-type
  scheme). Moving walls and gravity follow their sinusoidal laws.
- **Time step**: set in `data.txt`. SandPandaDesign computes it from the minimum mass, k and e (about
  1/100 of the contact duration).

## Code architecture

```
Sources/, Includes/
├── main.cpp                 reads options and data, selects the mode
├── Configuration/           options, parameters (data.txt), gravity, monitoring
├── Solids/                  Sphere, Plan, PlanR (disk), Cone, Elbow, …
├── LinkedCells/             linked cells (neighbour search)
├── Contact/                 contact detection, one detector per pair of types
├── ComputingForce.*         normal, tangential and rolling forces; sums over objects
├── Elongations/             tangential spring memory per contact
├── Dynamic/                 time loop (Evolution), Compaction, Move
└── Repository/              file reading and writing
```

A time step (`Evolution::Evolve`) proceeds as follows:
1. half-step on the positions of grains and walls;
2. linked-cell filling;
3. grain–grain contact detection, then grain–wall;
4. contact force computation and summation on each object;
5. velocity update, then second half-step on the positions;
6. recording if t = t0 + n·dts.

## Parallelisation

The linked-cell domain is split into slabs along x, one per OpenMP thread.
- **Run in parallel**: grain–grain contact detection and force computation.
- **Run by a single thread** (`#pragma omp single`): displacements, cell filling, wall contacts,
  velocity update.
- **Force summation**: done in a `critical` section.

## Known limitations

- A missing file in `Export/` causes an abrupt stop (segmentation fault) without an explicit message.
- The help describes `-e` as "evolution mode", but it sets the restitution coefficient to the
  following value. For the evolution mode, use `-me` (or nothing).
- Some options listed in the help have no effect in the current version: `-p`, `-s` (parallelism is
  chosen at compile time and the number of threads by `OMP_NUM_THREADS`), `-a`, `-gvd`.
- A significant part of each time step is sequential, which limits the parallel speed-up for small
  systems (a few thousand grains).
- No MPI or GPU support: a simulation runs on a single machine.
