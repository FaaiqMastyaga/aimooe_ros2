# Aimooe ROS 2 Hardware Driver (`aimooe_ros2`)

A high-performance, fault-tolerant, and multi-threaded ROS 2 hardware driver for Aimooe optical tracking cameras. 

This package bridges the closed-source Aimooe SDK with the ROS 2 ecosystem, providing real-time `tf2` transforms, custom hardware messages, and asynchronous Action Servers for on-the-fly surgical tool calibration.

## ✨ Core Features

* **Multi-threaded Architecture:** The high-speed tracking loop runs on an isolated, dedicated hardware thread (~95 Hz). Calibration tasks (Actions) spawn their own asynchronous threads to prevent UI blocking or frame drops.
* **Hardware Agnostic:** Seamlessly switch between `ETHERNET` and `USB` connection types via YAML parameters.
* **Zero-Copy & Memory Optimized:** Utilizes pre-allocated memory buffers and "lock-and-drop" mutex scopes to eliminate heap fragmentation and minimize ROS 2 publishing overhead.
* **Auto-Discovery:** Automatically scans a user-defined directory (`~/.aimooe/tools`) and loads all available `.aimtool` files upon startup. No hardcoded tool names required.
* **Fault-Tolerant:** Includes a smart ping-guard for Ethernet timeouts, SIGPIPE signal handling, and a supervised launch file with auto-respawn to recover instantly from physical cable unplugs.
* **Dynamic Calibration:** Fully exposes the Aimooe SDK calibration routines (Tool Creation, Tip Calibration, Self Calibration, Tip Pivot) as standard ROS 2 Actions with live progress feedback.

---

## 🛠️ Installation & Setup

### 1. Prerequisites
* **ROS 2:** Humble / Iron / Jazzy (Built using `rclcpp`)
* **Dependencies:** `tf2_ros`, `std_srvs`, `rclcpp_action`
* **Custom Messages:** Requires the `aimooe_msgs` and `aimooe_core` packages in the same workspace.

### 2. Clone the Package
```bash
cd ~/your_ros2_ws/src
git clone https://github.com/FaaiqMastyaga/aimooe_ros2.git
```

### 3. Build the Workspace
```bash
cd ~/your_ros2_ws
colcon build --packages-select aimooe_ros2
source install/setup.bash
```

### 4. USB Configuration (udev rules)
If you intend to connect the camera via USB, you must configure Linux to allow standard user access to the hardware to prevent segmentation faults.

Create a udev rule:
```bash
sudo nano /etc/udev/rules.d/99-aimooe-camera.rules
```

Paste the following line (Ensure the Vendor and Product IDs match your specific Aimooe camera model via lsusb. Example uses Vendor 0d7d and Product 0100):
```plaintext
SUBSYSTEM=="usb", ATTR{idVendor}=="0d7d", ATTR{idProduct}=="0100", MODE="0666", GROUP="plugdev"
```

Reload the rules and re-plug the camera:
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 5. Global Tools Directory
It is highly recommended to store your `.aimtool` files outside of the ROS 2 workspace so they are not deleted during `colcon build`.
```
mkdir -p ~/.aimooe/tools
```
Place all your `.aimtool` tracking files inside this folder.

---

## ⚙️ Configuration

All parameters are managed via `config/tracker_params.yaml`. You do not need to recompile the node to change IPs or directories.
```yaml
aimooe_tracker_node:
  ros__parameters:
    connection_type: "USB"                # Use "ETHERNET" or "USB"
    camera_ip: "192.168.31.10"            # Camera IP to connect to (factory default 192.168.31.10). Ignored if connection_type is USB
    tools_dir: "/home/user/.aimooe/tools" # Absolute path to your .aimtool files
    tracking_frame: "aimooe_camera_link"  # The base TF frame
    min_match_points: 3                   # Minimum markers to track a tool
    stall_warn_ms: 50.0                   # Warn about any single camera read slower than this
    no_frame_warn_ms: 250.0               # Warn (every 1 s) while a camera read has been blocked longer than this
    stats_period_s: 10.0                  # Log a stream statistics line this often; 0.0 disables it
```

### Stream Monitoring
The node logs the health of the camera stream so that drops are visible in the log, not only as jumpy tracking:

* **Stats line** every `stats_period_s` (INFO, or WARN if anything was wrong in that window):
  ```
  Stream 10s: 95.2 Hz published, 76.1 Hz new camera frames | duplicate 190, skipped 0, retried 0, slow (>50 ms) 0, errors 0 | read avg 10.5 ms (hardware 10.3 + matching 0.2), max 12.4 ms | 12.0 markers/frame
  ```
  *published* is how often `/aimooe/tool_info` and `/tf` go out; *new camera frames* counts distinct camera frame IDs. *duplicate* reads returned a frame that was already published, *skipped* frame IDs were never read.
* **Slow camera read** (WARN) for any read slower than `stall_warn_ms`, split into hardware read and tool matching time.
* **No frame from the camera** (WARN, every second) while a read is still blocked longer than `no_frame_warn_ms`, e.g. when the camera is switched off or the link stalls.

Only one process may use the camera through the Aimooe SDK at a time. A second client (for example another application connecting to the same camera) causes stalls of 0.2–1.5 s for both.

---

## 🚀 Usage
Launch the node using the supervised launch file. This guarantees that if the USB cable is yanked out, ROS 2 will automatically catch the crash and respawn the node to wait for the connection.
```
ros2 launch aimooe_ros2 aimooe_tracker.launch.py
```

---

## 📡 ROS 2 API Reference

### Published Topics
* `/aimooe/tool_info` (`aimooe_msgs/msg/ToolArray`)
    
    Broadcasts the raw hardware data (RMS errors, matrix transformation, marker constellation 3D points) for all currently visible tools.

* `/tf` (`tf2_msgs/msg/TFMessage`)

    Broadcasts standard ROS 2 coordinate frames for every tracked tool relative to the `aimooe_camera_link`.
    
### Services
* `/aimooe/connect` (`std_srvs/srv/Trigger`)

    Manually forces a connection attempt.

* `/aimooe/disconnect` (`std_srvs/srv/Trigger`)

    Safely releases the hardware API lock and puts the node into an IDLE state.

### Actions
All calibrations stream live progress rates via Action Feedback and permanently write the results to the respective `.aimtool` file in the `tools_dir`.
* `/aimooe/tool_create` (`aimooe_msgs/action/ToolCreation`)

    Registers a new rigid body constellation.

* `/aimooe/self_calib` (`aimooe_msgs/action/SelfCalibration`)

    Refines internal marker geometry of an existing tool.

* `/aimooe/tip_calib` (`aimooe_msgs/action/TipCalibration`)

    Calibrates a tool tip using a static calibration board divot.

* `/aimooe/tip_pivot` (`aimooe_msgs/action/TipPivot`)

    Dynamically calibrates a tool tip by pivoting it around a static point in space.

---

## 🎯 Command Line Calibration Examples
You can trigger any calibration directly from the terminal. (Cancel any action midway by pressing `Ctrl+C`. The node will safely abort and resume normal TF tracking).

### Tool Creation Example:
Hold a new tool perfectly still in full view of the camera.
```
ros2 action send_goal /aimooe/tool_create aimooe_msgs/action/ToolCreation "{tool_name: 'new_tool', marker_count: 4}" --feedback
```

### Self Calibration Example:
Place the existing tool in full view of the camera and keep it completely still. No camera or tool movement is required.
```
ros2 action send_goal /aimooe/self_calib aimooe_msgs/action/SelfCalibration "{tool_name: 'my_tool'}" --feedback
```

### Tip Calibration Example (Using a Board):
Place the tip of your tool exactly onto the specific divot/location on the calibration board. Hold both the tool and the board perfectly still without rotating or moving them. Both the board and the tool must remain visible to the camera.
```
ros2 action send_goal /aimooe/tip_calib aimooe_msgs/action/TipCalibration "{calibration_board_name: 'cal', tool_name: 'my_tool'}" --feedback
```

### Tip Pivot Example (Dynamic Registration):
Place the tip of the tool firmly into the cone/hole on the calibration board. Rotate the handle of the tool in a circular/cone motion, using the tip firmly seated in the hole as the fixed pivot point of the rotation.
```
ros2 action send_goal /aimooe/tip_pivot aimooe_msgs/action/TipPivot "{tool_name: 'my_tool', clear_tip_mid: true}" --feedback
```