#!/bin/bash
# Starts the cleaning robot with no monitor: wheels, brush motor, brush timer,
# phone panel. Run by the smart-robot service at power-on.
# Logs: ~/robot_logs/

WS="$HOME/smart_cleaning_ws"
cd "$HOME"
export LG_WD=/tmp
LOG="$HOME/robot_logs"
mkdir -p "$LOG"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
if [ -f "$HOME/ros_env.sh" ]; then
    source "$HOME/ros_env.sh"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# Old copies (e.g. started by hand) would hold the GPIO pins.
pkill -f drive_controller
pkill -f gear_motor_controller
pkill -f cleaning_manager
pkill -f demo_panel.py
sleep 2

stop_all() {
    kill $(jobs -p) 2>/dev/null
    exit 0
}
trap stop_all SIGTERM SIGINT

echo "$(date) starting" >> "$LOG/start.log"

ros2 run robot_hardware drive_controller        > "$LOG/drive.log" 2>&1 &
sleep 3
ros2 run robot_hardware gear_motor_controller   > "$LOG/brush_motor.log" 2>&1 &
sleep 2
ros2 run cleaning_controller cleaning_manager   > "$LOG/cleaning.log" 2>&1 &
sleep 2
python3 "$WS/scripts/demo_panel.py"             > "$LOG/panel.log" 2>&1 &

# If any one of them stops, stop the rest; the service then restarts all.
wait -n
echo "$(date) a program stopped; restarting all" >> "$LOG/start.log"
kill $(jobs -p) 2>/dev/null
sleep 1
exit 1
