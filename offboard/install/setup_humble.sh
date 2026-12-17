set -e
export DEBIAN_FRONTEND=noninteractive
printf 'Acquire::Retries "3";\nAcquire::http::Timeout "25";\nAcquire::https::Timeout "25";\n' > /etc/apt/apt.conf.d/80trace-network
apt-get update
apt-get install -y --no-install-recommends ca-certificates curl gnupg locales python3 python3-pip openssh-client build-essential cmake
locale-gen en_US.UTF-8
curl -fL --retry 3 --max-time 90 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main' > /etc/apt/sources.list.d/ros2.list
apt-get update
apt-get install -y --no-install-recommends ros-humble-ros-base ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-rtabmap-odom ros-humble-cv-bridge ros-humble-message-filters python3-colcon-common-extensions python3-opencv python3-numpy python3-scipy python3-yaml
mkdir -p /home/ubuntu/ros2_ws/src
# Configure SSH authentication separately in your local WSL environment.
printf 'ROS_LOCAL_SETUP_COMPLETE\n'
