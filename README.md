# Juzu gripper: a two-finger bead-chain continuum gripper

Each finger is a chain of up to 18 rolling-joint beads driven by only **2 servos** (one feeds beads out, one bends each bead as it leaves).
From **one phone photo** of an object outline, the planner computes a joint angle for every bead, checks the grasp in simulation, and sends the plan to an ESP32 over WiFi.

<p align="center">
  <img src="media/demo.gif" width="300" alt="Forming the two fingers on the real gripper (2x speed)">
  <br><em>Forming both fingers on hardware, 2× speed (<a href="media/demo.mp4">MP4</a>)</em>
</p>

## How it works

1. **Vision.** Four ArUco markers on a Letter template give a homography to a top view at 4 px/mm (rectification error < 0.3 mm). The drawn outline is extracted and filled.
2. **Target path.** The outline is grown by half a bead, split into two halves of equal area, and dents tighter than the fingers can bend into are closed.
3. **Bead-by-bead search.** Each finger is a chain of rigid links. A beam search adds one bead at a time from 25 candidate angles (±30°) and keeps the best 150 chains.
4. **Checks in execution order.** Forming next to the opened finger, the closing sweep, tip clash, and a drop test. Each plan is graded Graspable, Marginal or Not graspable; if it fails, the planner tries other split lines and grasp heights.
5. **Execution.** An ESP32 drives four LX-16A bus servos, syncing each bend command with the feed of one bead.

## Results

**16 of 19** test outlines are Graspable in simulation, 2 are Marginal, and 1 (a box too big for 18 beads) is refused.
For some shapes (gourd, D shape, triangle) the planner asks for the gripper to be mounted lower.

| | | | |
|---|---|---|---|
| <img src="media/plans/1_gourd.jpg" width="220"><br>gourd: Graspable | <img src="media/plans/2_apple.jpg" width="220"><br>apple: Graspable | <img src="media/plans/3_two_lobes.jpg" width="220"><br>two lobes: Graspable | <img src="media/plans/4_d_shape.jpg" width="220"><br>d shape: Graspable |
| <img src="media/plans/5_square.jpg" width="220"><br>square: Graspable | <img src="media/plans/6_s_shape.jpg" width="220"><br>s shape: Graspable | <img src="media/plans/7_circle.jpg" width="220"><br>circle: Graspable | <img src="media/plans/8_egg.jpg" width="220"><br>egg: Graspable |
| <img src="media/plans/9_circle_offset.jpg" width="220"><br>circle offset: Graspable | <img src="media/plans/10_triangle.jpg" width="220"><br>triangle: Marginal | <img src="media/plans/11_bottle.jpg" width="220"><br>bottle: Graspable | <img src="media/plans/12_smiley.jpg" width="220"><br>smiley: Graspable |
| <img src="media/plans/13_pear.jpg" width="220"><br>pear: Graspable | <img src="media/plans/14_mouse.jpg" width="220"><br>mouse: Marginal | <img src="media/plans/15_stone.jpg" width="220"><br>stone: Graspable | <img src="media/plans/16_heart.jpg" width="220"><br>heart: Graspable |
| <img src="media/plans/17_tape_roll.jpg" width="220"><br>tape roll: Graspable | <img src="media/plans/18_banana.jpg" width="220"><br>banana: Graspable | <img src="media/plans/19_big_box.jpg" width="220"><br>big box: Not graspable |

## Hardware

<p align="center">
  <img src="media/bead_section.png" width="420" alt="Cross-section of three beads">
  <br><em>Three beads in section. Steel wires (green) run through every bead; adjacent beads roll on a spherical friction surface.</em>
</p>

## Load test

Three finger designs were formed into the same hook and loaded with 50–150 g at the hook bottom.
The 4-wire finger springs back about twice as much as the 2-wire one after unloading, but every design turns about 18–20° at the root under 50 g: friction alone cannot hold the shape under load.

<p align="center">
  <img src="media/load_photos.jpg" width="640" alt="Load test photos">
  <br>
  <img src="media/load_curves.png" width="640" alt="Sag and root angle versus load">
</p>

---

Course project, ME 555 Continuum Robotics, Duke University, Fall 2026. Source code and CAD files are not public.
