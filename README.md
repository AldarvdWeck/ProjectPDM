# ProjectPDM: Quadrotor package delivery with RRT* and MPC
 
Team project for RO47005 Planning & Decision Making (TU Delft).
 
A quadrotor delivers a package from a distribution centre to a company building. It leaves the first building through a delivery hatch and enters the second through another hatch, while avoiding moving obstacles (workers, a forklift, pedestrians).
 
The planner is hierarchical:
 
- **Global planner:** RRT / RRT* (implemented from scratch) computes a collision-free path through the known static map.
- **Local planner:** a linear MPC tracks the global path and avoids moving obstacles, using a constant-velocity prediction of their motion and convex constraints around the static obstacles near the hatch.
- **Low-level control:** the built-in `DSLPIDControl` of gym-pybullet-drones handles attitude and motor commands.
 
**Team:** Aldar van der Weck, Ramez Karius, Martijn Blotwijk, Sietse Zijlstra
 
---
 
## Installation
 
Tested on Ubuntu with Python 3.12.
 
### 1. Folder layout
 
Clone gym-pybullet-drones **next to** this repository, not inside it:
 
```
PDM_project/
├── gym-pybullet-drones/   # simulator (not part of this repo)
└── ProjectPDM/            # this repository
```
 
### 2. Create the environment
 
gym-pybullet-drones requires **Python ≥ 3.12 and < 3.15**. Python 3.10/3.11 will not work.
 
```bash
conda create -n pdm python=3.12
conda activate pdm
```
 
### 3. Install CPU-only PyTorch first
 
gym-pybullet-drones depends on stable-baselines3, which pulls in PyTorch. By default pip installs the CUDA version (several GB of `nvidia-*` packages), which can fill up your disk. We do not need a GPU, so install the CPU version first:
 
```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
```
 
### 4. Install gym-pybullet-drones (pinned version)
 
We use the maintained version from **learnsyslab**, not the older `utiasDSL` repository.
 
```bash
cd PDM_project
git clone https://github.com/learnsyslab/gym-pybullet-drones.git
cd gym-pybullet-drones
git checkout <d647e1b67d7504efd186896ecce9e99574dbd916>     # pinned version, see below
pip install -e .
```
 
Pinned commit: `<d647e1b67d7504efd186896ecce9e99574dbd916>`
 
If pip fails while building PyBullet, install a compiler first and retry:
 
```bash
sudo apt install build-essential
```
 
Do **not** edit the gym-pybullet-drones code. Our own code lives in this repo and only imports from it.
 
### 5. Check the installation
 
```bash
python -c "import torch; print(torch.__version__)"           # should end in +cpu
python -c "import pybullet, gym_pybullet_drones; print('ok')"
cd gym-pybullet-drones/gym_pybullet_drones/examples
python3 pid.py                                                # opens a PyBullet window
```
 
### 6. VS Code
 
`Ctrl+Shift+P` → **Python: Select Interpreter** → `pdm` (Python 3.12). If VS Code offers to create a virtual environment, decline: we use the conda environment.
 
---
 
## Workflow
 
- Work on a branch per component (e.g. `world`, `rrt`, `mpc`). One person per branch; do not commit directly to `main`.
- Merge through a pull request reviewed by one teammate. Keep pull requests small.
- Keep configs and seeds in files, not hard-coded, so every result in the report can be reproduced with one command.
 
### Every time you start working
 
```bash
conda activate pdm
cd PDM_project/ProjectPDM
git checkout main
git pull                          # get the merged work of the others
git checkout <your-branch>
git merge main                    # bring main's changes into your branch
```
 
First time on a new task, create a branch from an up-to-date `main` instead:
 
```bash
git checkout main && git pull
git checkout -b <new-branch>
git push -u origin <new-branch>   # first push only; afterwards just git push
```
 
### While working
 
```bash
git add <files>
git commit -m "Say what changed"
git push
```
 
When a piece is finished, open a pull request on GitHub (`base: main` ← `compare: <your-branch>`). After it is merged, run the "every time you start working" steps again. VS Code will then show "Sync Changes" for your branch: that is the merge commit, just push it.
 
### Rules
 
- **New packages:** add them to `requirements.txt` in the same commit. After pulling, everyone runs `pip install -r requirements.txt`.
- **Running code:** always from the repo root, as a module, e.g. `python -m scripts.fly_through_hatch`, so imports like `from env.world import hall_boxes` work. Every code folder has an (empty) `__init__.py`.
- **Do not commit** results, videos or other large files (`results/` is in `.gitignore`). Commit the configs and seeds instead.
- **Shared code** (the box list, the interfaces under Conventions) only changes after agreeing with the team.
- **Never commit in `gym-pybullet-drones`.** It also shows up in VS Code's Source Control panel; always check you are in `ProjectPDM`.
- **Merge conflict:** VS Code shows "Accept Current / Incoming / Both". If unsure, ask the person who wrote the other part.
 
---