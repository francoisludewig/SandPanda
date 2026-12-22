# SandPanda — annexe technique

Ce document décrit l'organisation d'une simulation, les formats de fichiers, les options de la ligne de
commande et l'architecture du code. Il correspond à la branche `master` (version 5.2).
Pour une présentation générale, voir le [README](../README.md).

Toutes les grandeurs sont en unités SI (m, kg, s, N). Les fichiers texte utilisent des tabulations.

## Sommaire

- [Organisation d'une simulation](#organisation-dune-simulation)
- [Fichiers d'entrée (`Export/`)](#fichiers-dentrée-export)
- [Fichiers de sortie (`Out/`, `Start_stop/`)](#fichiers-de-sortie-out-start_stop)
- [Options de la ligne de commande](#options-de-la-ligne-de-commande)
- [Modèle physique](#modèle-physique)
- [Architecture du code](#architecture-du-code)
- [Parallélisation](#parallélisation)
- [Limites connues](#limites-connues)

## Organisation d'une simulation

```
simulation/
├── Export/          fichiers de départ (écrits par SandPandaDesign)
│   ├── data.txt             gravité, temps, modèle de contact, cellules liées
│   ├── container.txt        parois (plans, disques, cônes, coudes)
│   ├── grain.txt            sphères
│   ├── particleSpecies.txt  espèces de bodies
│   ├── particle.txt         bodies
│   └── hollowBall.txt       sphères creuses
├── Out/             un jeu de fichiers par enregistrement n (créé par SandPanda)
├── Start_stop/      dernier état complet, pour une reprise (-r) ou une nouvelle simulation
└── option.txt       options de la ligne de commande utilisées (écrit au lancement)
```

Le temps entre deux enregistrements (`dts`) est fixé dans `data.txt`.
L'enregistrement n correspond au temps t = t0 + n·dts.

## Fichiers d'entrée (`Export/`)

Ces fichiers sont normalement produits par
[SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign). Leur format est décrit ici pour
les préparer ou les modifier à la main.

**Les six fichiers sont obligatoires.** S'il n'y a ni body ni sphère creuse, `particleSpecies.txt`,
`particle.txt` et `hollowBall.txt` contiennent simplement `0`. SandPandaDesign n'écrit pas ces trois
fichiers : il faut les créer après l'export, par exemple avec
`for f in particleSpecies particle hollowBall; do echo 0 > Export/$f.txt; done`.

### `data.txt`

Le fichier se lit comme une suite de valeurs, dans cet ordre :

| Ligne | Contenu |
|---|---|
| 1 | direction de la gravité (nx, ny, nz) |
| 2 | orientation de la gravité : quaternion (q0, q1, q2, q3) |
| 3–5 | rotation de la direction de la gravité autour de x, y, z : sinusoïdes `a0 a1 ω φ` |
| 6 | norme de la gravité g (m/s²) |
| 7 | `dt TIME Total` : pas de temps, temps courant, temps final |
| 8 | `Nsp` : nombre d'espèces |
| 9 | `modèle e μ1 μ2 k` : modèle tangentiel (0 dynamique, 1 statique), restitution, frottement (μ, μ en modèle 0 ; μs, μd en modèle 1), raideur normale |
| 10 | `dts t0` : intervalle entre enregistrements, temps du premier enregistrement |
| 11–12 | coins inférieur et supérieur du domaine des cellules liées |
| 13 | taille des cellules (ax, ay, az), au moins un diamètre de grain |
| 14 | nombre de cellules (Nx, Ny, Nz) |

Chaque sinusoïde a la forme a0 + a1 sin(ωt + φ).

### `grain.txt`

Première ligne : nombre de sphères. Puis 5 lignes par sphère :

```
x  y  z                 position
q0 q1 q2 q3             orientation (quaternion)
vx vy vz                vitesse
wx wy wz                vitesse angulaire
r  m  I  sp  nhb        rayon, masse, moment d'inertie, espèce, hollow ball contenante (-9 : aucune)
```

### `container.txt`

Première ligne : nombres de plans, de disques (`PlanR`), de cônes et de coudes. Puis chaque paroi,
dans cet ordre. Chaque paroi commence par sa position, son orientation (quaternion) et six sinusoïdes
de vitesse (vx, vy, vz, ωx, ωy, ωz), suivies de ses dimensions propres. Pour un cône, ce sont
`h r0 r1 dr` (hauteur, rayon en bas, rayon en haut). Un cylindre est un cône avec r0 = r1.

## Fichiers de sortie (`Out/`, `Start_stop/`)

| Fichier | Contenu |
|---|---|
| `Out/grain_<n>.txt` | sphères à l'enregistrement n |
| `Out/container_<n>.txt` | parois à l'enregistrement n |
| `Out/particle_<n>.txt` | bodies |
| `Out/hollowBall_<n>.txt` | sphères creuses |
| `Out/contact_<n>.txt`, `Out/contactD_<n>.txt` | contacts, si `-ocv` ou `-oc` (voir plus bas) |
| `Start_stop/*` | état complet, même format que `Export/` (sert à une reprise ou de point de départ) |

### `Out/grain_<n>.txt`

Première ligne : nombre de sphères. Puis une ligne par sphère libre (les sphères des bodies et des
hollow balls sont dans leurs propres fichiers) :

```
n  sp  r  x  y  z  q0 q1 q2 q3  vx vy vz  wx wy wz  body  nhb
```

`n` est l'indice de la sphère. C'est ce numéro qu'utilisent les fichiers de contacts.

### Fichiers de contacts

| Option | Fichier | Colonnes |
|---|---|---|
| `-ocv` | `Out/contact_<n>.txt` | `type delta xi yi zi xf yf zf` |
| `-oc` | `Out/contactD_<n>.txt` | `type numA numB px py pz delta Stick nx ny nz tx ty tz Fx Fy Fz` |

Types de contacts : 0 sphère–sphère, 1 sphère–plan, 2 sphère–disque, 3 sphère–cône, 4 sphère–coude ;
10 à 14 pour les mêmes contacts impliquant un body, 20 body–body.

> Sur `master`, ces fichiers ne sont pas exploitables : forces nulles, contacts d'un seul thread en
> OpenMP, `xi…zf` jamais renseignés. La [PR #5](https://github.com/francoisludewig/SandPanda/pull/5)
> corrige l'export. `-oc` y écrit `contactD_<n>.txt` avec la force réellement appliquée à l'objet A,
> et `-ocv` écrit un format binaire compact `contactD_<n>.bin`.

## Options de la ligne de commande

`SandPanda -h` affiche l'aide. Les options effectives de la version actuelle :

**Dossier et modes**

| Option | Effet |
|---|---|
| `-d dossier/` | dossier de la simulation (défaut : dossier courant) |
| `-me`, `-modeevolution` | évolution simple jusqu'à `Total` (mode par défaut) |
| `-mc n0 n1 Γ f`, `-modecompaction` | compaction : secousses n0 à n1, accélération réduite Γ, fréquence f (Hz) ; chaque secousse est suivie d'une relaxation |
| `-ot Γ f`, `-onetap` | une seule secousse |
| `-mpq n0 n1 h v`, `-modepowderpaq` | mode PowderPaQ : chute libre de hauteur h puis remontée à la vitesse v, pour les taps n0 à n1 |
| `-r`, `-restart` | reprend depuis `Start_stop/` |
| `-tgz` | archive `Out/`, `Start_stop/` et `Export/` en `.tgz` à la fin, puis supprime les dossiers |

**Paramètres modifiés au lancement** (ils remplacent les valeurs de `data.txt`)

| Option | Effet |
|---|---|
| `-e x` | coefficient de restitution |
| `-mu x` | coefficient de frottement (μ, μs et μd) |
| `-mur x`, `-rollingresistance x` | coefficient de résistance au roulement (par ex. 0,005) ; 0 = désactivée |
| `-cg` | annule la gravité |
| `-fps n` | n enregistrements par seconde (dts = 1/n) |
| `-t0 t` | temps de départ |
| `-t1 t` | temps final |
| `-nn i angle` | bruit sur la normale du plan i (tous les plans si i = -1), angle en degrés |

**État initial des grains**

| Option | Effet |
|---|---|
| `-vc`, `-velocitycancel` | annule toutes les vitesses |
| `-vrdm V W`, `-velocityrandom V W` | vitesses aléatoires, d'amplitudes V (translation) et W (rotation) |
| `-nr`, `-norotation` | bloque la rotation des bodies |
| `-N ns nb` | ne charge que les ns premières sphères et nb premiers bodies |
| `-fusion np i… nd j… nc k…` | regroupe np plans, nd disques et nc cônes (indices listés) en un solide maître |

**Sorties et suivi**

| Option | Effet |
|---|---|
| `-oc`, `-outcontact` | export des contacts (voir plus haut) |
| `-ocv`, `-outcontactv` | export des contacts (voir plus haut) |
| `-m nom script` | suivi de l'avancement : à chaque enregistrement, lance `python3 script nom t Total pid` (exemple : `Ressources/bridgeToInflux.py`, vers InfluxDB) |
| `-v`, `-version` | affiche la version |

**Options sans effet dans la version actuelle** : `-p`/`-parallel` et `-s`/`-sequential` (le
parallélisme est choisi à la compilation et le nombre de threads par `OMP_NUM_THREADS`),
`-a`/`-affinitycache`, `-gvd`/`-globalviscousdamping` (valeur lue mais jamais utilisée), `-melt`
(sélectionne un mode qui n'existe plus : la simulation s'arrête avec « mode selected doesn't exist »).

## Modèle physique

- **Force normale** : ressort linéaire de raideur k, avec un amortissement visqueux calculé pour
  obtenir le coefficient de restitution e :
  γ = √(4 m_eff k / (1 + (π / ln e)²)).
- **Force tangentielle** :
  - modèle 0 (dynamique) : frottement de Coulomb de coefficient μ ;
  - modèle 1 (statique) : ressort tangentiel dont l'élongation est mémorisée d'un pas à l'autre pour
    chaque contact (`ElongationManager`), plafonné par le critère de Coulomb (μs pour rester collé,
    μd en glissement). L'état collé ou glissant est noté `Stick`.
- **Résistance au roulement** (si μr > 0) : couple de norme μr R_eff N opposé à la vitesse de
  roulement relative.
- **Intégration** : positions avancées en deux demi-pas autour du calcul des forces (schéma de type
  saute-mouton). Les parois mobiles et la gravité suivent leurs lois sinusoïdales.
- **Pas de temps** : fixé dans `data.txt`. SandPandaDesign le calcule à partir de la masse minimale,
  de k et de e (environ 1/100 de la durée d'un contact).

## Architecture du code

```
Sources/, Includes/
├── main.cpp                 lecture des options et des données, choix du mode
├── Configuration/           options, paramètres (data.txt), gravité, suivi
├── Solids/                  Sphere, Body, HollowBall, Plan, PlanR (disque), Cone, Elbow, MasterSolid
├── LinkedCells/             cellules liées (recherche des voisins)
├── Contact/                 détection des contacts, un détecteur par paire de types
├── ComputingForce.*         forces normales, tangentielles, roulement ; somme sur les objets
├── Elongations/             mémoire du ressort tangentiel par contact
├── Dynamic/                 boucle en temps (Evolution), Compaction, PowderPaQ, Move, Periodicity
└── Repository/              lecture et écriture des fichiers
```

Un pas de temps (`Evolution::Evolve`) se déroule ainsi :
1. demi-pas sur les positions des grains et des parois ;
2. remplissage des cellules liées ;
3. détection des contacts grain–grain, puis grain–paroi ;
4. calcul des forces de contact et somme sur chaque objet ;
5. mise à jour des vitesses, puis second demi-pas sur les positions ;
6. enregistrement si t = t0 + n·dts.

## Parallélisation

Le domaine des cellules liées est découpé en tranches selon x, une par thread OpenMP.
- **Exécuté en parallèle** : détection des contacts grain–grain et calcul des forces.
- **Exécuté par un seul thread** (`#pragma omp single`) : déplacements, remplissage des cellules,
  contacts avec les parois, mise à jour des vitesses.
- **Somme des forces** : faite dans une section `critical`.

Chaque thread garde ses contacts dans un tableau privé.

## Limites connues

- Un fichier manquant dans `Export/` provoque un arrêt brutal (erreur de segmentation) sans message
  explicite.

- L'option `-e` est présentée par l'aide comme « mode évolution », mais elle fixe le coefficient de
  restitution à la valeur qui suit. Pour le mode évolution, utiliser `-me` (ou ne rien préciser).
- Une part importante du pas de temps est séquentielle, ce qui limite le gain du parallélisme pour les
  petits systèmes (quelques milliers de grains).
- Pas de MPI ni de GPU : une simulation tourne sur une seule machine.
- Contacts périodiques : les deux grains sont aux deux bords du domaine ; les outils de visualisation
  et d'analyse les ignorent pour l'instant.
