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