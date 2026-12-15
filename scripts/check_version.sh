#!/bin/bash

echo "=== GCC Version ==="
gcc --version | head -n 1

echo "=== G++ Version ==="
g++ --version | head -n 1

echo "=== Eigen Version ==="

# Check if Eigen is installed
if dpkg -s libeigen3-dev &> /dev/null; then
    # Extract the version information from the dpkg output
    dpkg -s libeigen3-dev | grep 'Version'
else
    echo "Eigen is not installed or cannot be found."
fi

echo "=== PCL Version ==="
if dpkg -s libpcl-dev &> /dev/null; then
    dpkg -s libpcl-dev | grep 'Version'
else
    echo "PCL is not installed or cannot be found."
fi

echo "=== ROS2 Version ==="
if [ -n "${ROS_DISTRO:-}" ]; then
    echo "${ROS_DISTRO}"
else
    echo "ROS_DISTRO is not set, source /opt/ros/jazzy/setup.bash first."
fi

echo "=== colcon Version ==="
python3 -c "import colcon_core; print('colcon-core', colcon_core.__version__)" 2>/dev/null || echo "colcon is not installed."
