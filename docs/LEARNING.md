# Learning notes: chase-it

Project 1 ("Go Chase It!") of the Udacity Robotics Software Engineer Nanodegree, built in 2020: design a two-wheeled robot in URDF, drop it in a Gazebo world, and write two ROS nodes that make it chase a white ball. After reading this you'll know how a camera frame becomes a wheel command in ROS 1, and why one wrong stride makes a robot chase the wrong thing.

## Concept map

```mermaid
flowchart LR
  CAM["Gazebo camera plugin<br/>libgazebo_ros_camera.so"] -- "/camera/rgb/image_raw<br/>sensor_msgs/Image (rgb8)" --> PI["process_image<br/>(service client)"]
  PI -- "/ball_chaser/command_robot<br/>DriveToTarget.srv" --> DB["drive_bot<br/>(service server)"]
  DB -- "/cmd_vel<br/>geometry_msgs/Twist" --> DD["Gazebo diff-drive plugin<br/>libgazebo_ros_diff_drive.so"]
  DD -- "wheel joint speeds" --> W(("left / right wheel"))
  DD -- "/odom, tf" --> RVIZ["RViz"]
  LIDAR["Hokuyo plugin"] -- "/scan (unused)" --> RVIZ
```

- **Nodes, topics, services**: two nodes, one topic in, one service between them, one topic out. [`process_image.cpp`](../ball_chaser/src/process_image.cpp#L74-L85), [`drive_bot.cpp`](../ball_chaser/src/drive_bot.cpp#L29-L39)
- **A custom service**: `DriveToTarget.srv`, request above `---`, response below. [`srv/DriveToTarget.srv`](../ball_chaser/srv/DriveToTarget.srv)
- **Image memory layout**: `rgb8`, `step` bytes per row, 3 bytes per pixel. [`ball_detection.h`](../ball_chaser/include/ball_chaser/ball_detection.h#L17-L45)
- **Steering policy**: left / middle / right third → turn left / drive / turn right; nothing → stop. [`ball_detection.h`](../ball_chaser/include/ball_chaser/ball_detection.h#L56-L95)
- **Differential drive**: one `Twist` (v, ω) → two wheel speeds. [`my_robot.gazebo`](../my_robot/urdf/my_robot.gazebo#L4-L26)
- **URDF / xacro**: links, joints, inertia; xacro includes the Gazebo extras. [`my_robot.xacro`](../my_robot/urdf/my_robot.xacro)
- **Gazebo plugins**: the camera, the lidar and the drive are all plugins attached in `my_robot.gazebo`. [`my_robot.gazebo`](../my_robot/urdf/my_robot.gazebo)
- **Launch files**: `world.launch` starts Gazebo, spawns the robot, opens RViz; `ball_chaser.launch` starts both nodes. [`my_robot/launch/`](../my_robot/launch), [`ball_chaser/launch/`](../ball_chaser/launch)

## Flashcards

<details>
<summary><b>Q:</b> Topic or service: what's the difference, and why is <code>command_robot</code> a service?</summary>

**A:** A topic is fire-and-forget, many-to-many, streaming. A service is one request, one response, and the caller blocks until it gets it. The course used a service so `process_image` gets confirmation (`msg_feedback`) that `drive_bot` took the command. The camera is a topic because frames stream at 30 Hz.
</details>

<details>
<summary><b>Q:</b> What does <code>DriveToTarget.srv</code> generate, and where does it come from in CMake?</summary>

**A:** `add_service_files` + `generate_messages` turn it into `ball_chaser/DriveToTarget.h` (with `::Request` and `::Response`). That header doesn't exist until the build runs, which is why the executables have `add_dependencies(... ${${PROJECT_NAME}_EXPORTED_TARGETS})`.
</details>

<details>
<summary><b>Q:</b> In an <code>rgb8</code> image, where is the red byte of pixel (row, col)?</summary>

**A:** `data[row * step + col * 3]`, then green at `+1`, blue at `+2`. `step` is the row length in **bytes**, not pixels. For this camera (800×800, `R8G8B8`) `step` is 2400.
</details>

<details>
<summary><b>Q:</b> Spot the bug (2020): <code>for (i = 0; i &lt; img.height * img.step; i++) if (img.data[i] == 255) ...</code></summary>

**A:** It tests single **bytes**, not pixels. A pure red pixel (255, 0, 0) or any saturated channel counts as "white". A white pixel needs all three bytes at 255. Fixed in `findWhite` (~line 31), pinned by the `OneSaturatedChannelIsNotWhite` test.
</details>

<details>
<summary><b>Q:</b> Why can't you loop over <code>width * 3 * height</code> bytes straight through?</summary>

**A:** Rows may be padded: `step` can be bigger than `width * 3` (alignment). Looping straight through reads padding as pixels and shifts every row after the first. Walk rows with `row * step`, then pixels with `col * 3`. Test: `RowPaddingIsIgnored`.
</details>

<details>
<summary><b>Q:</b> Why use the mean column of the white pixels and not the first one found?</summary>

**A:** The first white pixel in row-major order is the top of the ball, and one stray white pixel anywhere decides the whole command. The mean column is the ball's horizontal centre, so a ball half in the left third and half in the middle steers by its centre.
</details>

<details>
<summary><b>Q:</b> Positive <code>angular.z</code>: left or right? Why?</summary>

**A:** Left. REP 103: x forward, y left, z up, right-hand rule, so counter-clockwise seen from above is positive. A ball in the left third gives `+angular_speed` in `commandFor`.
</details>

<details>
<summary><b>Q:</b> Differential drive: what wheel speeds give (v, ω)?</summary>

**A:** v_left = v − ω·L/2, v_right = v + ω·L/2, then divide by wheel radius r for rad/s. Here L = 0.46 m and r = 0.1 m, so driving at 0.5 m/s spins both wheels at 5 rad/s. This is what `libgazebo_ros_diff_drive.so` computes from `/cmd_vel`.
</details>

<details>
<summary><b>Q:</b> Spot the bug (2020): <code>&lt;wheelDiameter&gt;0.1&lt;/wheelDiameter&gt;</code> with wheels of <code>radius="0.1"</code>.</summary>

**A:** Diameter is 2r = 0.2. The plugin turns v into wheel rad/s using the diameter you give it, so with 0.1 every wheel spun twice as fast as needed and the robot moved at about 2× the commanded speed (odometry off by the same factor). `wheelSeparation` was 0.45 while the joints sit at ±0.23 m (0.46). Both fixed.
</details>

<details>
<summary><b>Q:</b> What makes the robot stop when the ball leaves the frame?</summary>

**A:** `regionOf` returns `Region::None`, `commandFor(None)` returns (0, 0), and that is sent like any other command. The robot never "remembers" a last direction. A non-rgb8/bgr8 image or a malformed one also sends (0, 0).
</details>

<details>
<summary><b>Q:</b> Why does <code>process_image</code> subscribe with queue size 1?</summary>

**A:** For control, only the newest frame matters. A longer queue lets old frames pile up while the callback is busy, so the robot steers on the past.
</details>

<details>
<summary><b>Q:</b> URDF vs xacro vs SDF?</summary>

**A:** URDF is ROS's XML robot model (links + joints). xacro is a macro layer that outputs URDF (`xacro:include`, properties). SDF is Gazebo's native format and can also describe worlds. Gazebo converts the URDF on spawn; `<gazebo>` tags in `my_robot.gazebo` carry the SDF-only bits (sensors, plugins, materials).
</details>

<details>
<summary><b>Q:</b> Why does each link need an <code>&lt;inertial&gt;</code> block?</summary>

**A:** Gazebo simulates physics: a link without mass/inertia is dropped or behaves badly. RViz only needs `<visual>`; Gazebo needs `<collision>` and `<inertial>` too. Open question: the inertia values here (e.g. 0.1 on every axis for a 15 kg chassis) look like placeholders, not computed from the box.
</details>

<details>
<summary><b>Q:</b> Embedded/robotics interview: you get a frame as a raw byte buffer, 640×480, <code>bgr8</code>, step 1924. How big is the buffer, and how many padding bytes per row?</summary>

**A:** 1924 × 480 = 923,520 bytes. One row of pixels is 640 × 3 = 1920 bytes, so 4 bytes of padding per row. Never assume `step == width * channels`.
</details>

<details>
<summary><b>Q:</b> Robotics interview: why is a colour threshold a fragile detector, and what would you use instead?</summary>

**A:** "All channels = 255" only works because Gazebo renders a white ball under even light. Real cameras have noise, shading and white walls. The classic next step is HSV thresholding plus a minimum blob size (OpenCV via `cv_bridge`), or a circle detector (Hough).
</details>

<details>
<summary><b>Q:</b> The lidar publishes <code>/scan</code>. Who uses it?</summary>

**A:** Nobody in this project: it's for RViz and for later Nanodegree projects (localization, mapping). The chaser would drive into a wall that happens to be white.
</details>

<details>
<summary><b>Q:</b> Open question: where is the white ball?</summary>

**A:** `myenv.world` has the ground plane, the `guilyx_env` model and three `guilyx_wheeled` models, but no white ball model that we could find. The course had you build one in the Model Editor; it may never have been committed. See exercise 1.
</details>

## Try it yourself

1. **Add the ball.** Add a white sphere model to `myenv.world` (radius ~0.1 m) in front of the robot.
   <details><summary>Hint</summary>A <code>&lt;model&gt;</code> with one link, a <code>&lt;sphere&gt;</code> in both <code>&lt;collision&gt;</code> and <code>&lt;visual&gt;</code>, and <code>Gazebo/White</code> as material.</details>
2. **Proportional steering.** Replace the three thirds with ω = −k·(column − width/2)/(width/2).
   <details><summary>Hint</summary>Add a function next to <code>commandFor</code> and a gtest for the centre (ω = 0) and both edges.</details>
3. **Stop when close.** Stop when the ball fills more than X% of the image.
   <details><summary>Hint</summary><code>Detection::pixels</code> already counts the white pixels.</details>
4. **Search mode.** When the ball is lost, spin slowly for 5 s before stopping.
   <details><summary>Hint</summary>Keep the time of the last sighting (<code>ros::Time::now()</code>) in <code>process_image</code>; keep the pure functions pure.</details>
5. **Don't hit walls.** Subscribe to `/scan` and refuse to drive forward when anything is closer than 0.5 m in front.
   <details><summary>Hint</summary>The scan covers −90° to +90° with 720 samples; the middle samples are straight ahead.</details>

## Go deeper

- ROS Wiki tutorials: "Writing a Simple Publisher and Subscriber (C++)" and "Writing a Simple Service and Client (C++)".
- REP 103, "Standard Units of Measure and Coordinate Conventions" (ros.org/reps/rep-0103.html).
- `sensor_msgs/Image` message definition (`step` = full row length in bytes).
- Gazebo tutorial: "Using a URDF in Gazebo" and "Gazebo plugins in ROS" (classic.gazebosim.org).
- Siegwart, Nourbakhsh, Scaramuzza, *Introduction to Autonomous Mobile Robots* (2nd ed.), ch. 3: mobile robot kinematics.
- Lynch & Park, *Modern Robotics*, ch. 13: wheeled mobile robots.
