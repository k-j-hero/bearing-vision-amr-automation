_base="$HOME/part-a-20261212"
source "$_base/.venv-vision/bin/activate"
export CUDA_HOME=/usr/local/cuda
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$_base/setup/vision/libcusparse_lt-linux-sbsa-0.6.3.2-archive/lib:$CUDA_HOME/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export YOLO_CONFIG_DIR="$_base/.yolo" YOLO_OFFLINE=true YOLO_AUTOINSTALL=false
export PYTHONNOUSERSITE=1
unset _base
