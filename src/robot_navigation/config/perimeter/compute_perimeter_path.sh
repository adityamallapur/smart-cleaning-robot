
#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source ~/smart_cleaning_ws/install/setup.bash

echo "Computing perimeter path: A -> B -> C -> D -> A"

ros2 action send_goal \
/compute_path_through_poses \
nav2_msgs/action/ComputePathThroughPoses \
"{
  goals: [
    {
      header: {frame_id: map},
      pose: {
        position: {x: -0.661, y: 0.564, z: 0.0},
        orientation: {x: 0.0, y: 0.0, z: 0.069189, w: 0.997604}
      }
    },
    {
      header: {frame_id: map},
      pose: {
        position: {x: 0.292, y: 0.696, z: 0.0},
        orientation: {x: 0.0, y: 0.0, z: 0.770101, w: 0.637922}
      }
    },
    {
      header: {frame_id: map},
      pose: {
        position: {x: 0.105, y: 1.681, z: 0.0},
        orientation: {x: 0.0, y: 0.0, z: -0.998111, w: 0.061431}
      }
    },
    {
      header: {frame_id: map},
      pose: {
        position: {x: -0.849, y: 1.563, z: 0.0},
        orientation: {x: 0.0, y: 0.0, z: -0.638258, w: 0.769823}
      }
    }
  ],
  start: {
    header: {frame_id: map},
    pose: {
      position: {x: -0.849, y: 1.563, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: -0.638258, w: 0.769823}
    }
  },
  planner_id: 'GridBased',
  use_start: true
}" --feedback
