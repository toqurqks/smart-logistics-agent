# 각 터미널에서 source로 불러옵니다. 전역 Python과 ROS 설정은 바꾸지 않습니다.
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 PYTHONNOUSERSITE=1
export FACTORY_DEPS="$HOME/.local/share/factory_voice"
export PYTHONPATH="$FACTORY_DEPS/python:/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$FACTORY_DEPS/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export HF_HUB_DISABLE_XET=1
_factory_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ -f "$_factory_root/install/local_setup.bash" ]]; then
    source "$_factory_root/install/local_setup.bash"
fi
unset _factory_root
