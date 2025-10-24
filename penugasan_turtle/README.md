# Penugasan Turtle - Draw ICAD

This package contains a ROS2 node that makes a turtlesim turtle automatically draw the text "ICAD".

## Files

- `src/draw_icad.cpp`: Main C++ node that controls the turtle to draw "ICAD"
- `launch/draw_icad.launch.py`: Launch file to start both turtlesim and the drawing node
- `CMakeLists.txt`: Build configuration
- `package.xml`: Package dependencies

## How to Build

```bash
cd /home/icad/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select penugasan_turtle --symlink-install
source install/setup.bash
```

## How to Run

### Method 1: Using Two Terminals (Recommended)

**Terminal 1 - Start Turtlesim:**

```bash
source /opt/ros/humble/setup.bash
ros2 run turtlesim turtlesim_node
```

**Terminal 2 - Run Drawing Node:**

```bash
cd /home/icad/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run penugasan_turtle draw_icad
```

### Method 2: Using the Shell Script

```bash
cd /home/icad/ros2_ws
./run_draw_icad.sh
```

### Method 3: Using Launch File

```bash
cd /home/icad/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch penugasan_turtle draw_icad.launch.py
```

## What It Does

The `draw_icad` node will:

1. Connect to the turtlesim node
2. Clear the canvas
3. Draw each letter of "ICAD" in blue:
   - **I**: Vertical line with top and bottom bars
   - **C**: Semi-circle opening to the right
   - **A**: Triangle with horizontal crossbar
   - **D**: Vertical line with curved right side

The turtle uses:

- `cmd_vel` for smooth drawing movements
- `teleport_absolute` to reposition between letters (pen up)
- `set_pen` service to control pen on/off and color

## Features

- Smooth line drawing using velocity control
- Accurate letter formation
- Blue pen color with 3-pixel width
- Automatic shutdown after completion
- Comprehensive logging for debugging

## Troubleshooting

If you encounter issues:

1. **Services not available**: Make sure turtlesim is running first
2. **Drawing looks wrong**: Check the turtlesim window size is default (11x11 units)
3. **Node exits immediately**: Check ROS2 environment is sourced correctly

## Code Structure

- `DrawICAD` class: Main node implementation
- `draw_I()`, `draw_C()`, `draw_A()`, `draw_D()`: Individual letter drawing functions
- `polyline()`: Helper to draw connected line segments
- `go_to()`: Movement controller using proportional control
- `teleport()`: Jump to position without drawing
