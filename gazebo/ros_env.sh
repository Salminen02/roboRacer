# Lataa asennetun ROS 2:n ympäristön. Käyttö: source ros_env.sh (ei ajeta suoraan).
# Tuetut: Humble (Ubuntu 22.04) ja Jazzy (Ubuntu 24.04), molemmissa Gazebo Harmonic.
# Jo ladattua ympäristöä (ROS_DISTRO ja ros2 polussa) ei vaihdeta. Paluuarvo 1, jos ROS 2 puuttuu.
# Huom: Jazzyssa gz-komento tulee ROS:n omista gz_*_vendor-paketeista ja on polussa vasta
# setup.bashin jälkeen. setup.bash ei siedä set -u:ta.
if [ -z "${ROS_DISTRO:-}" ] || ! command -v ros2 > /dev/null; then
    for _distro in jazzy humble; do
        if [ -f "/opt/ros/$_distro/setup.bash" ]; then
            source "/opt/ros/$_distro/setup.bash"
            break
        fi
    done
    unset _distro
fi
if ! command -v ros2 > /dev/null; then
    echo "ROS 2 puuttuu (/opt/ros/jazzy tai /opt/ros/humble)" >&2
    return 1
fi
