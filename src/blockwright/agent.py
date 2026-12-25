import inspect
import textwrap
import re
import traceback
import sys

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

def generate_code(robot, messages, model, max_tokens):
    """Asks the LLM to generate code that solves the task, returns the text of the answer and the token usage."""

    system = f"{SYSTEM_PROMPT}\nAvailable methods:\n\n{describe_api(type(robot))}"

    response = client.messages.create(
    model=model,
    max_tokens=max_tokens,
    system=system,
    messages=messages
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
    

def run_code(robot, code):
    """Runs code with only `robot` available.

    Returns (True, None) if the code ran without errors,
    else (False, error_message).
    """
    try:
        exec(code, {"robot": robot})
        return True, None
    except Exception:
        return False, traceback.format_exc()
    
def solve(robot, task, model="claude-haiku-5-5", max_tokens=5000, max_tries = 3):
    """Asks the LLM to generate code for a given task, if the code doesn't run
    because of an error, the LLM is given his old code with the error message
    and the new scene and tries again until max_tries.

    Returns a list of tuples containing code attempts and token usages, a list of errors
    and a Boolean that's True if the code worked.
    """
    outputs = []
    errors = []
    content = f"Scene:\n{describe_scene(robot)}\n\nTask: {task}"
    chat_context = [{"role": "user", "content": content}]

    for _ in range(max_tries):
        try:
            output, usage = generate_code(robot, chat_context, model, max_tokens)
        except RuntimeError as e:
            outputs.append((None, 0))
            errors.append(str(e))
            chat_context.append({"role": "user", "content": "Your answer was too long and got cut off. Give a shorter solution."})
            continue

        try:
            code = extract_code(output)
        except ValueError as e:
            outputs.append(output, usage.input_tokens + usage.output_tokens)
            errors.append(str(e))
            chat_context.append({"role": "assistant", "content": output})
            chat_context.append({"role": "user", "content": "No code block was found in your answer. Answer with exactly one Python code block."})
            continue

        outputs.append((output, usage.input_tokens + usage.output_tokens))
        success, error = run_code(robot, code)
        errors.append(error)

        if success:
            return outputs, errors, True

        chat_context.append({"role": "assistant", "content": output})
        chat_context.append({"role": "user", "content": f"The error of your code was: {error}, the scene after this code is now: {describe_scene(robot)}. Finish the task starting from this scene"})

    return outputs, errors, False
