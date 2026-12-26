# Source only on Orin, in the independent reach570 deployment.
ROOT570=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$ROOT570/../wbc_22701ff/env.sh"
export PYTHONPATH="$ROOT570/../wbc_22701ff/mj317_dry:$ROOT570/wbc_alg:$ROOT570/scripts/tcp_ik:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export DAQP_ARCHIVE="$ROOT570/../wbc_22701ff/native/daqp-wbc.tar.gz"
