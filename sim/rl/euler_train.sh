#!/bin/bash
# Train on ETH's Euler cluster (CPU nodes are ideal: the work is the physics sim, not the network).
#
# One-time setup on Euler (login node):
#   git clone https://github.com/jona-droid/wheel-legged-biped.git && cd wheel-legged-biped/sim/rl
#   module load stack/2024-06 python/3.11.6        # check `module avail python` if this name changed
#   python -m venv ~/venvs/biped && source ~/venvs/biped/bin/activate
#   pip install -r requirements.txt
# Submit:    sbatch euler_train.sh            (or: sbatch euler_train.sh --steps 1e7 --name big)
# Watch:     squeue -u $USER      tail -f logs/train-<jobid>.out
# Fetch:     scp -r <you>@euler.ethz.ch:wheel-legged-biped/sim/rl/runs/ppo .   (from your PC)
#SBATCH --job-name=biped-ppo
#SBATCH --cpus-per-task=32
#SBATCH --mem-per-cpu=1G
#SBATCH --time=04:00:00
#SBATCH --output=logs/train-%j.out

mkdir -p logs
module load stack/2024-06 python/3.11.6 2>/dev/null
source ~/venvs/biped/bin/activate
export OMP_NUM_THREADS=1
python train_ppo.py --envs "$SLURM_CPUS_PER_TASK" --steps 5e6 "$@"
# evaluate the best policy of this run (default name: ppo)
NAME=ppo; for a in "$@"; do [ "$prev" = "--name" ] && NAME=$a; prev=$a; done
python evaluate.py runs/$NAME/best.zip
