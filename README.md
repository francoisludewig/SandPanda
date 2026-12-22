# SandPanda

**SandPanda** est un code de simulation de milieux granulaires par la méthode des éléments discrets
(DEM). Il calcule le mouvement de chaque grain et les forces de contact entre grains et avec les parois
d'un container, pas de temps après pas de temps.

Il a été conçu pour la recherche sur les empilements granulaires en container : dépôt, compaction par
secousses (*taps*), convection induite par les parois, mécanique des empilements au repos.

> SandPanda fait partie d'une suite de cinq logiciels (voir [L'écosystème SandPanda](#lécosystème-sandpanda)).
> Les détails techniques (formats de fichiers, toutes les options, architecture) sont dans
> l'annexe [docs/TECHNIQUE.md](docs/TECHNIQUE.md).

## Fonctionnalités

**Particules**
- Sphères de rayons différents, organisées en espèces.
- *Bodies* : particules non sphériques rigides formées de plusieurs sphères.
- *Hollow balls* : sphères creuses pouvant contenir d'autres sphères.

**Container**
- Plans, disques, cônes et cylindres (un cylindre est un cône de rayons égaux), coudes (*elbows*).
- Parois mobiles : translation et rotation de la forme A0 + A1 sin(ωt + φ).
- Parois regroupées en un solide maître qui bouge d'un bloc (option `-fusion`).
- Conditions périodiques sur les plans.

**Contacts**
- Force normale : ressort linéaire amorti, réglé par la raideur k et le coefficient de restitution e.
- Deux modèles tangentiels :
  - modèle **dynamique** : frottement de Coulomb ;
  - modèle **statique** : ressort tangentiel avec mémoire du contact, coefficients μs et μd. Il permet
    d'obtenir des empilements réellement au repos.
- Résistance au roulement optionnelle (`-mur`).

**Modes de simulation**
- **Évolution** simple sur une durée donnée (mode par défaut).
- **Compaction** par une série de secousses sinusoïdales d'accélération réduite Γ et de fréquence f,
  chacune suivie d'une relaxation (`-mc`).
- **Une seule secousse**, pour en étudier la réponse (`-ot`).
- **Mode PowderPaQ** : chute libre d'une hauteur donnée puis remontée à vitesse imposée (`-mpq`).
- **Reprise** d'une simulation depuis son dernier état sauvegardé (`-r`).

**Sorties**
- Positions, orientations et vitesses de tous les grains et des parois à intervalle régulier.
- État complet pour une reprise (`Start_stop/`).
- Export optionnel des contacts (`-oc`, `-ocv`).

**Calcul**
- Recherche des voisins par cellules liées (*linked cells*).
- Parallélisation OpenMP de la détection des contacts entre grains et du calcul des forces.

## Compilation

Prérequis : un compilateur C++20 (GCC ou Clang), CMake ≥ 3.5 et OpenMP. Le code est développé et
utilisé sous Linux et macOS.

```bash
git clone https://github.com/francoisludewig/SandPanda.git
cd SandPanda
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=OpenMP ..    # version parallèle (recommandée)
make -j
make install                          # installe SandPanda dans ~/.local/bin
```

Trois types de compilation sont disponibles :

| `CMAKE_BUILD_TYPE` | Usage |
|---|---|
| `OpenMP` | version parallèle, optimisée (`-O3 -march=native`) |
| `Release` | version séquentielle optimisée |
| `Debug` | version séquentielle de mise au point, avec profilage `gprof` |

## Démarrage rapide

Une simulation est un **dossier** qui contient un sous-dossier `Export/` avec les fichiers de départ.
On les prépare en général avec [SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign)
(trois fichiers sont à compléter après l'export, voir l'[annexe](docs/TECHNIQUE.md#fichiers-dentrée-export)).

```bash
# Évolution simple (durée et intervalle d'enregistrement définis dans Export/data.txt)
OMP_NUM_THREADS=8 SandPanda -d /chemin/vers/simulation/

# Compaction : secousses 1 à 1000, Γ = 4, f = 25 Hz
SandPanda -d /chemin/vers/simulation/ -mc 1 1000 4 25

# Reprise depuis le dernier état sauvegardé
SandPanda -d /chemin/vers/simulation/ -r
```

SandPanda crée `Out/` (un fichier par enregistrement) et `Start_stop/` (dernier état complet) dans
le dossier de la simulation. Le nombre de threads se règle avec la variable d'environnement
`OMP_NUM_THREADS`. La liste complète des options est dans l'[annexe technique](docs/TECHNIQUE.md#options-de-la-ligne-de-commande).

## Tests

`IntegrationTests/` contient des cas de référence : sphères, bodies et mélanges en boîte et en cône,
solide maître. `tests.sh` relance chaque cas et compare l'état final (`Start_stop/`) à la référence :

```bash
cd IntegrationTests
sh tests.sh /chemin/absolu/vers/SandPanda /chemin/absolu/vers/IntegrationTests
```

## L'écosystème SandPanda

```mermaid
flowchart LR
    D["SandPandaDesign<br/>conception du dispositif"] -->|"Export/"| S["SandPanda<br/>simulation DEM"]
    Q["SandPandaScheduler<br/>file d'attente"] -->|lance| S
    S -->|"Out/"| V["SandPandaViewer<br/>visualisation"]
    S -->|"Out/"| A["SandPandaAnalytics<br/>post-traitement"]
    S -->|"Start_stop/"| D
```

| Logiciel | Rôle |
|---|---|
| [SandPandaDesign](https://github.com/francoisludewig/SandPandaDesign) | Interface graphique (Qt) : construction du container, des grains et choix des paramètres ; écrit `Export/` |
| **SandPanda** | Moteur de simulation |
| [SandPandaScheduler](https://github.com/francoisludewig/SandPandaScheduler) | File d'attente de simulations sur un serveur de calcul |
| [SandPandaViewer](https://github.com/francoisludewig/SandPandaViewer) | Visualisation 3D (Qt/OpenGL) des simulations terminées, export d'images et de vidéos |
| [SandPandaAnalytics](https://github.com/francoisludewig/SandPandaAnalytics) | Post-traitement : compacité, énergie, convection |

## Développements en cours

- Export des contacts corrigé : forces réelles, contacts de tous les threads OpenMP, nouveau format
  binaire compact — [PR #5](https://github.com/francoisludewig/SandPanda/pull/5).

## Auteur

François Ludewig.

## Licence

Aucune licence n'est encore définie pour ce dépôt. En l'absence de licence, le code peut être consulté,
mais tous les droits restent réservés à l'auteur.
