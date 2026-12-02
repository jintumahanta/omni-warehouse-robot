# Interview notes

Short, honest answers you can say out loud. Replace anything that is not true for you.

## 1. Explain the inverse kinematics.
Each wheel's rim speed is the body velocity at that wheel's position, projected onto the wheel's
drive direction. With four 45-degree wheels in an X layout this gives plus or minus (vx and vy
combined, divided by root 2) for translation, plus a rotation term of D times omega, all divided
by the wheel radius. D is the distance from the centre to a wheel (valid as written because the
wheel layout is square: half-length equals half-width, 0.15 m). The forward kinematics is the
reverse, and I use it to find the motion the wheels can really deliver.

## 2. What happens when a wheel hits its speed limit?
I scale all four wheel speeds by the same factor, so the ratio between wheels, and therefore the
direction of travel, stays the same and the robot just goes slower. Clipping each wheel on its
own changes the ratio and sends the robot in a different direction than commanded.

## 3. Why omni wheels? What do they buy a warehouse robot?
It can move in any direction without turning first, which matters in 1.5 m aisles, and it can
shift sideways to line up with a shelf. In my tests it stopped about 10 times closer to the
marker (0.9 cm vs 9.3 cm) and turned about half as much as the same robot locked to car-like
motion. It was not faster, and I say so.

## 4. How did you validate the simulation?
I drove the same commands in the Python kinematics and in Gazebo and compared odometry. They
agreed to a few millimetres for forward motion, rotation and sideways motion.

## 5. What is simplified in your Gazebo model?
Gazebo has no omni wheel, so the base is moved by a velocity-control plugin and the wheels spin
visually. The wheel-level PID is only in my Python simulation. A next step would be roller-level
physics with anisotropic friction.

## 6. Why did you switch loop closure off in SLAM?
Odometry in simulation is drift-free, so there is nothing to correct, and the warehouse has
eight identical shelves, which invites false loop closures. With noisy odometry I would turn it
back on.

## 7. Tell me about a bug you found.
Missions kept failing with "unable to transform goal pose". It was a timing problem: Nav2's
default transform allowance is 0.1 s and my laptop was running Gazebo, SLAM, Nav2 and RViz at
once. I raised the allowances, then found the planner had a 20 ms limit to acknowledge a request
and the controller was missing its 20 Hz rate, so I lowered the control rate to 10 Hz and
relaxed the timeouts. Every trip then succeeded.

## 8. What did you have to change in Nav2 for an omni robot?
The default velocity smoother ships with sideways speed set to 0, so the robot could never slide.
I also used the MPPI controller in Omni mode, and fixed the frame name (base_link, not
base_footprint). I generate the parameter files from the installed defaults and list every change.

## 9. What would you do next?
Autonomous exploration (frontier-based), scored against a perfect map drawn from the world file;
then noisy odometry with loop closure, moving obstacles, and precise docking at shelves.

## 10. What are the weaknesses of your results?
Only 4 locked trips against 16 omni trips, one warehouse, simulation only, and total turning
counts every small heading correction, so about 170 degrees is not 170 degrees of spinning.
