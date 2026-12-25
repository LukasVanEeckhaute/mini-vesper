# Blockwright

Blockwright turns a task in plain language into a robot program. Claude writes Python code
against a small robot API and a simulated Franka Panda arm runs it in PyBullet.

![Demo: the robot builds a tower of four cubes](docs/demo.gif)

**Task:**

> Stack green on red, purple on green, blue on purple.

**Code written by `claude-haiku-5-5`:**

```python
# Stack green on red, purple on green, then blue on purple
# 1. Green on red
robot.pick("green_cube")
robot.place_on("red_cube")
robot.open_gripper()
# 2. Purple on green (green is now on top of red)
robot.pick("purple_cube")
robot.place_on("green_cube")
robot.open_gripper()
# 3. Blue on purple (purple is now on top of green)
robot.pick("blue_cube")
robot.place_on("purple_cube")
robot.open_gripper()
robot.go_home()
```

## How it works

```mermaid
flowchart LR
    T["Task in plain language"] --> P
    S["Scene description<br/>(objects, positions, gripper)"] --> P
    A["Robot API documentation<br/>(generated from docstrings)"] --> P
    P["Prompt"] --> L["LLM (Claude)"]
    L --> C["Python code"]
    C --> R["Run in simulation<br/>(PyBullet)"]
    R -->|no error| O["Success"]
    R -->|"error, tries left"| F["Feedback<br/>(error + new scene)"]
    F --> L
    R -->|"error, no tries left"| X["Failed"]
```

1. **Describe the scene.** The program lists every object with its position and size, where the gripper is and what it holds.
2. **Describe the API.** The documentation of the robot API is generated automatically from the docstrings of the `Robot` class, so the prompt always matches the code.
3. **Ask the LLM.** The task, the scene and the API go to Claude, which answers with a single Python code block.
4. **Run the code.** The code is extracted from the answer and run with only a `robot` object available. Errors are caught.
5. **Try again after an error.** The error and the new scene are added to the conversation, and the LLM writes code that finishes the task from there. This repeats until the code runs without errors or the maximum number of tries is reached.

## Quickstart

Requires [uv](https://docs.astral.sh/uv/), a C++ compiler (for PyBullet) and an [Anthropic API key](https://platform.claude.com/). Tested on Linux (WSL Ubuntu).

```bash
git clone https://github.com/LukasVanEeckhaute/mini-vesper.git
cd mini-vesper
uv sync
cp .env.example .env   # then put your API key in .env
uv run blockwright "Stack the blue cube on the red cube."
```

Options:

```bash
uv run blockwright "Task" --nogui   # no window, faster
uv run blockwright "Task" --model claude-sonnet-5-5 # model to use, default = claude Haiku 5.5
uv run blockwright "Task" --maxtokens 3000  # determine max tokens the model can use per try, default = 5000
uv run blockwright "Task" --maxtries 5  # determine max tries the model can attempt, default = 3
uv run blockwright --help
```

Each run calls the Claude API once per try, which costs a small amount per task on your own API key.

## The robot API

The LLM can only use these methods of `robot`:

| Method | What it does |
|---|---|
| `pick(object_name)` | Moves above an object, grips it and lifts it 10 cm |
| `place_on(object_name)` | Puts the held object on top of another object |
| `place_at(coordinates)` | Puts the held object on the floor at a position |
| `move_to(coordinates)` | Moves the gripper to a point, in an arc around the base |
| `go_home()` | Returns to a neutral pose (only with an empty gripper) |
| `open_gripper()` / `close_gripper()` | Opens or closes the gripper |
| `get_position(object_name)` | Returns the center of an object |
| `get_gripper_position()` | Returns the point between the fingertips |
| `wait(seconds)` | Lets the simulation run |

`pick`, `place_on` and `place_at` raise a `RuntimeError` if something goes wrong. This stops the code, and the agent gets the error back in its next try. `move_to`, `go_home`, `open_gripper` and `close_gripper` return `True` or `False`. A target outside the safe workspace raises a `ValueError`.

## Design decisions

Making the robot reliable took most of the work. The main decisions:

- **Moves follow an arc around the base.** A straight line between two points on opposite sides of the robot passes too close to its base, where the arm cannot reach. `move_to` interpolates the angle around the base, the distance to the base and the height together, through small waypoints.
- **A safe workspace.** The arm is only reliable in front of itself, at 0.3–0.7 m from the base. Close to the base and directly behind it, inverse kinematics picks awkward poses and the arm moves jerkily. `move_to` refuses targets outside this zone, with an error that explains which spots are allowed.
- **Measure before placing.** A cube never sits exactly in the middle of the gripper. Before putting it down, the robot measures where the held cube really is and corrects its target, so cubes land within about a millimetre.
- **Coupled fingers.** A gear constraint makes both fingers move as mirror images, like on the real Panda gripper, so they don't push the cube aside when they open.
- **Iterative inverse kinematics.** The joint angles are recomputed while the arm moves, because a single IK solution is not always accurate.
- **Checks after every step.** `pick` checks that the object was really lifted, `place_on` checks that it ended up on the target, and `pick` refuses to start while the gripper is already holding something.
- **Errors instead of return values.** A failed `pick`, `place_on` or `place_at` raises an error, so the code always stops at the step that failed, even if the LLM forgot to check it.
- **Retry from the current scene.** The simulation is not reset after an error. The agent sees its earlier attempts, the errors and the new scene, and continues from there.

Every change made to stop the agent from making mistakes, with the cause and the result, is logged in [Agent_Log](docs/agent_log.md).

## Project structure

```
src/blockwright/
├── __main__.py   # command line entry point
├── agent.py      # prompt building, LLM call, code extraction and execution, feedback loop
├── robot.py      # the Robot class: the API the LLM uses
└── world.py      # the simulated scene and checks such as is_on
experiments/      # small scripts used while building the project
docs/             # agent log and images
```

## Status

- [x] Phase 1: a reliable robot API (pick, place, arc-shaped moves, safe workspace)
- [x] Phase 2: the LLM writes code for a task, and the code runs in simulation
- [x] Phase 3: a feedback loop, where the agent reads errors and the new scene and tries again
- [ ] Phase 4: a benchmark of tasks, comparing models, prompts and API levels
- [ ] Later: perceive the scene with a simulated camera instead of reading exact positions

## Limitations

- The code from the LLM runs with `exec`. Only `robot` is made available, but this is **not a sandbox**: the code could still import modules. Only run this on your own machine.
- The agent gets a limited number of tries per task (3 by default).
- Success means that the code ran without errors. Whether the task was really completed is not checked yet.
- The scene is not reset between tries, so a cube that ends up outside the safe workspace can't be picked up again.
- The robot only works inside its safe workspace, and only with the cubes in the scene.
- Object positions come straight from the simulator, not from a camera.