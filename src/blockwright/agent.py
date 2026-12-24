import inspect
import textwrap
import re
import traceback

import pybullet as p
from anthropic import Anthropic
from dotenv import load_dotenv

load_dotenv()
client = Anthropic()

SYSTEM_PROMPT = """\
You control a robotarm with Python-code.
The robot works reliably only in front of itself (x > 0),
at a distance between 0.3 and 0.7 meters from the base.
Place objects (including temporary spots) only inside this zone.

Answer with a single Python code block and nothing else
"""

def describe_api(cls):
    """Returns a text describing the public methods of cls, meant as documentation for an LLM"""
    lines = []
    for name, method in inspect.getmembers(cls, inspect.isfunction):
        if name.startswith("_"):
            continue

        signature = inspect.signature(method)
        params = list(signature.parameters.values())[1:]
        signature = signature.replace(parameters=params)

        doc = inspect.getdoc(method)
        if doc is None:
            doc = "No description"
        
        
        lines.append(f"robot.{name}{signature}\n{textwrap.indent(doc, '    ')}")
    return "\n\n".join(lines)

def describe_scene(robot):
    """Returns a text describing the current state of the scene, meant for an LLM."""
    lines = ["Objects (center position in meters):"]
    for name, obj_id in robot.objects.items():
        x,y,z = robot.get_position(name)
        object_bottom, object_top = p.getAABB(robot.objects[name])
        size = [object_top[i] - object_bottom[i] for i in range(3)]

        lines.append(f"- {name}: x={x:.3f}, y={y:.3f}, z={z:.3f}, size= {size[0]:.3f} x {size[1]:.3f} x {size[2]:.3f} m")
    lines.append("")
    gx, gy, gz = robot.get_gripper_position()
    holding = robot.gripper_object
    if holding is None:
        holding = "nothing"

    lines.append(f"Gripper position: x={gx:.3f}, y={gy:.3f}, z={gz:.3f}")
    lines.append(f"Gripper is holding: {holding}")

    return "\n".join(lines)

def generate_code(robot, task, model="claude-haiku-5-5", max_tokens=1500):
    """Asks the LLM to generate code that solves the task, returns the text of the answer and the token usage."""

    system = f"{SYSTEM_PROMPT}\nAvailable methods:\n\n{describe_api(type(robot))}"
    user = f"Scene:\n{describe_scene(robot)}\n\nTask: {task}"

    response = client.messages.create(
    model=model,
    max_tokens=max_tokens,
    system=system,
    messages=[
        {"role": "user", "content": user}
    ]
    )

    if response.stop_reason == "max_tokens":
        raise RuntimeError("The answer was cut off at max_tokens")

    return ("".join(block.text for block in response.content if block.type == "text"), response.usage)
    

def extract_code(text):
    """Returns the code inside the first ``` code block of text."""
    match = re.search(r"```(?:python)?\s*\n(.*?)```", text, re.DOTALL)
    if match is None:
        raise ValueError("No code block found in the response")
    return match.group(1).strip()
    

def run_code(code, robot):
    """Runs code with only `robot` available.

    Returns (True, None) if the code ran without errors,
    else (False, error_message).
    """
    try:
        exec(code, {"robot": robot})
        return True, None
    except Exception:
        return False, traceback.format_exc()
    

