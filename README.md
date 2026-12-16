# CPP Drone Simulator

A lightweight, real-time **rigid-body flight dynamics simulator** written in C++17. It was built as a hardware-safe test bench for the PID controllers of my own STM32 flight controllers, and its architecture is generic enough to simulate **any moving entity** (quadcopter today, rover, boat, fixed-wing, ... tomorrow).

![6-DOF showcase](docs/6dof_showcase.gif)

*Scripted open-loop inputs exercising all 6 degrees of freedom: climb/descend (Z), yaw, roll (which also drifts the drone in Y) and pitch (which also drifts it in X).*

---

## Why this project exists

Tuning a PID on real hardware means crashed props and broken frames. This simulator lets me:

* test attitude / altitude control laws on a physical model **before** flashing firmware,
* iterate on controller gains in seconds instead of flight-test sessions,
* reuse the same plant model for future projects by deriving a new entity from the base classes.

> **Status:** the physical model and the entity architecture are in place. The PID controllers are **not implemented yet**: the current demo drives the drone with scripted open-loop inputs. Closing the loop is the next step.

> **About the graphics:** the 3D viewer (Raylib) is only a development aid used to *see* what the algorithms do, not a product. It is deliberately minimal (boxes on a flat ground) with no effort put into the scenery. The GIF above is a recording of it, and the code that produced it is in [tests/drone/test_drone_showcase.cpp](tests/drone/test_drone_showcase.cpp).

---

## Features

* **Full 6-DOF rigid-body dynamics**: 3 translations (X, Y, Z) and 3 rotations (roll, pitch, yaw), with Newton's second law for the linear motion and Euler's rotation equations for the angular motion.
* **Rotor model** with first-order spin-up lag, quadratic thrust (`T = T_max * (w / w_max)^2`) and reaction torque with a configurable spin direction.
* **Motor mixing** for an X-configuration quadcopter (throttle / roll / pitch / yaw to 4 rotor throttles).
* **Inertia tensor computed from the rotor layout** (point masses at their offsets) and inverted once at construction.
* **Aerodynamic drag** (quadratic in speed), gravity and a ground plane at `z = 0`.
* **Fixed time-step integration** (explicit Euler), so a simulation step maps 1:1 to a controller loop period.
* **Extensible entity hierarchy** to model other vehicles.

---

## Architecture

### Class hierarchy

```text
Entity                 id, position, orientation (roll, pitch, yaw), rotation matrix
  |                    pure virtual: update(dt), draw()
  v
MovingEntity           velocity, acceleration, angular velocity/acceleration,
  |                    mass, drag coefficient, inertia tensor
  |                    pure virtual: computeInertiaTensor()
  v
Drone                  4 x Rotor, motor mixer, thrust/torque/drag/gravity integration
  ^
  |  owns
Rotor                  throttle -> angular velocity -> thrust + torque
```

Adding a new vehicle means deriving from `MovingEntity` and implementing `update(dt)` (forces and torques for that vehicle), `computeInertiaTensor()` and, if you want to see it, `draw()`. Everything else (state, getters, rotation matrix, id) is inherited.

| Class | File | Responsibility |
|---|---|---|
| `Entity` | [include/simulator/Entity.hpp](include/simulator/Entity.hpp) | Pose in 3D space, unique id, local-to-world rotation matrix |
| `MovingEntity` | [include/simulator/MovingEntity.hpp](include/simulator/MovingEntity.hpp) | Kinematic/dynamic state shared by every moving body |
| `Drone` | [include/simulator/Drone.hpp](include/simulator/Drone.hpp) | Quadcopter: mixer, force/torque summation, integration |
| `Rotor` | [include/simulator/Rotor.hpp](include/simulator/Rotor.hpp) | Motor + propeller: spin-up, thrust, reaction torque |

### Simulation loop

```text
 control inputs            motor mixer             rotor model
 (throttle, roll,   --->   4 rotor throttles --->  thrust_i, torque_i
  pitch, yaw)                                            |
        ^                                                v
        |                                   sum forces and torques
  controller (PID,                          (thrust, gravity, drag, reaction)
  to be added)                                           |
        ^                                                v
        |                                   integrate: acceleration -> velocity -> position
        +------------ state readout <-----  integrate: angular accel. -> angular vel. -> orientation
                  (pose, velocity, rates)
```

The controller plugs in at one place: it reads the state getters (`getPosition()`, `getOrientation()`, `getVelocity()`, `getAngularVelocity()`) and writes `Drone::setControlInputs(throttle, roll, pitch, yaw)` before each `update(dt)`.

---

## Physical model

### Conventions

* **World frame:** right-handed, **Z up**. Gravity is `(0, 0, -m * g)` with `g = 9.81 m/s^2`.
* **Orientation:** Euler angles stored as `(x = roll, y = pitch, z = yaw)` in radians.
* **Rotation matrix:** `R = Rz(yaw) * Ry(pitch) * Rx(roll)`.
* **Units:** SI (m, kg, N, rad, s).

### Rotor

For each rotor, every step:

```text
w_target = throttle * w_max
w       += (w_target - w) * spin_up_rate * dt        // first-order lag
thrust   = T_max * (w / w_max)^2                     // along the body Z axis
torque   = thrust * torque_coefficient * spin_dir    // around the body Z axis
```

### Drone

* **Total mass** = body mass + the mass of every rotor.
* **Linear motion:** `F = R * sum(thrust_i) + F_gravity + F_drag`, with `F_drag = -c_d * v * |v|`, then `a = F / m`.
* **Angular motion:** the roll/pitch torque is `sum(r_i x thrust_i)` (rotor offset cross thrust) plus the summed yaw reaction torque, then
  `alpha = I^-1 * (tau - w x (I * w))`.
* **Inertia tensor:** built from the rotor point masses and their local offsets.
* **Ground:** the drone cannot go below `z = 0`.

### Motor mixing (X-quad)

```text
Front-Left  = throttle + pitch + roll - yaw
Front-Right = throttle + pitch - roll + yaw
Rear-Left   = throttle - pitch + roll + yaw
Rear-Right  = throttle - pitch - roll - yaw
```

Each rotor throttle is clamped to `[0, 1]`. Rotor offsets are given in the body frame (X forward, Y right), and diagonal rotors spin in the same direction so the yaw torques cancel at equal throttle.

---

## Usage

```cpp
std::vector<Rotor> rotors;
//                  offset (m)                 mass  T_max  w_max   k_torque dir   spin-up
rotors.emplace_back(glm::vec3( 0.15f, -0.15f, 0), 0.04f, 18.6f, 3141.0f, 0.02f, -1.0f, 30.0f); // front-left
rotors.emplace_back(glm::vec3( 0.15f,  0.15f, 0), 0.04f, 18.6f, 3141.0f, 0.02f,  1.0f, 30.0f); // front-right
rotors.emplace_back(glm::vec3(-0.15f, -0.15f, 0), 0.04f, 18.6f, 3141.0f, 0.02f,  1.0f, 30.0f); // rear-left
rotors.emplace_back(glm::vec3(-0.15f,  0.15f, 0), 0.04f, 18.6f, 3141.0f, 0.02f, -1.0f, 30.0f); // rear-right

//          start position       start orientation   mass  drag  rotors
Drone drone(glm::vec3(0, 0, 15), glm::vec3(0),       0.5f, 0.5f, rotors);

const float dt = 1.0f / 60.0f;
while (running) {
    // controller output (open loop here, a PID will go here)
    drone.setControlInputs(/*throttle*/ 0.295f, /*roll*/ 0.0f, /*pitch*/ 0.0f, /*yaw*/ 0.0f);
    drone.update(dt);

    glm::vec3 pos = drone.getPosition();
    glm::vec3 rpy = drone.getOrientation();       // radians
    glm::vec3 rates = drone.getAngularVelocity(); // rad/s
}
```

For the drone above, the hover throttle is about `0.295`: `4 * T_max * t^2 = m_total * g`.

---

## Project layout

```text
include/
  simulator/     Entity, MovingEntity, Drone, Rotor (headers)
  utility/       small helpers (GLM <-> Raylib conversions)
src/             implementations of the classes above
tests/
  rotor/         rotor spin-up / thrust test
  drone/         drone tests, including the 6-DOF showcase sequence
docs/            README assets (6-DOF GIF)
CMakeLists.txt
```

### Open-loop 6-DOF showcase

[tests/drone/test_drone_showcase.cpp](tests/drone/test_drone_showcase.cpp) plays a scripted sequence of control inputs that excites every DOF in turn. The simulator has no damping, so each motion is a symmetric pulse train (`+, -, -, +`) that brings the drone back to rest. Run it with `--print` to get the pose after each phase without any window.

---

## Dependencies

* A C++17 compiler (GCC / Clang)
* [CMake](https://cmake.org/) 3.10+
* [GLM](https://github.com/g-truc/glm) for vector, matrix and rotation math
* [Raylib](https://www.raylib.com/) for the minimal development viewer (`Drone::draw()` and the showcase window)

---

## Roadmap

- [x] Rotor model (spin-up, thrust, reaction torque)
- [x] Quadcopter rigid-body dynamics (6 DOF, inertia tensor, drag, gravity)
- [x] Generic `Entity` / `MovingEntity` architecture
- [x] Open-loop 6-DOF showcase
- [ ] Attitude PID (roll / pitch / yaw)
- [ ] Altitude and position PID
- [ ] Sensor models (gyro / accelerometer noise) and actuator limits
- [ ] Logging of the state for plotting and gain tuning
- [ ] Other vehicles built on `MovingEntity`
