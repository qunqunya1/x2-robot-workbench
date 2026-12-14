# Source this inside the xlq development container.
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/container/dds-xlq.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/humble/setup.bash
if [[ -f /workspace/sdk/install/local_setup.bash ]]; then
    source /workspace/sdk/install/local_setup.bash
fi
