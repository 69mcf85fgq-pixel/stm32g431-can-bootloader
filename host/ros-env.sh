# Source from bash. Local to this shell, limited to the K8C.
_k8c_rt="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)/build/ros-jazzy/runtime"
_k8c_ros="$_k8c_rt/opt/ros/jazzy"
export ROS_VERSION=2 ROS_DISTRO=jazzy ROS_PYTHON_VERSION=3
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-34}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export AMENT_PREFIX_PATH="$_k8c_ros" PATH="$_k8c_ros/bin:$PATH"
export LD_LIBRARY_PATH="$_k8c_ros/lib:$_k8c_ros/lib/aarch64-linux-gnu:$_k8c_rt/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$_k8c_ros/lib/python3.12/site-packages:$_k8c_rt/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
unset _k8c_ros _k8c_rt
_bag_rt="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)/build/rosbag-jazzy/runtime"
_bag_prefix="$_bag_rt/opt/ros/jazzy"
if [[ -d "$_bag_prefix" ]]; then
    export AMENT_PREFIX_PATH="$_bag_prefix:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$_bag_prefix/lib:$_bag_rt/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH"
    export PYTHONPATH="$_bag_prefix/lib/python3.12/site-packages:$PYTHONPATH"
fi
unset _bag_rt _bag_prefix
