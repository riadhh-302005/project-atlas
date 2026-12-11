# Level 1 answers

**1. Language and routing.** JavaScript. The controller reads the scene from the tools and plans with lazy A* over a grid of gripper-down poses (angle, radius, height), checking each edge with `checkCollision` only when the search wants to use it. It tries 20 mm clearance first, then 10 mm and 0 mm, and falls back to a seeded RRT-Connect search if the grid has no route.

**2. Rule that mattered most.** Swept collision with the carried box: a path that is clear with an empty gripper can collide once the module is attached. Planning for the carry move therefore happens after the grasp, so the held box is included in every check.

**3. Faults and noise.** After each grasp I check both the result code and `inspectGripper()`. On failure the gripper opens, backs off, re-reads the pose and retries (3 attempts). Sensor noise only applies while the module is not held, so once it is gripped I measure the exact TCP-to-module offset and correct the release position.

**4. Custom scenario and verification.** `candidate/experiments/custom_two_walls.json`: two angled walls, a post, a rotated module, sensor noise and a slip. A layout where an obstacle blocks the arm in every posture at the pickup or destination cannot be solved. Something I verified myself: I ran `obstacle_barrier` in the 3D viewer and saw the arm and box get past the wall without touching it, with noCollisions showing PASS.
