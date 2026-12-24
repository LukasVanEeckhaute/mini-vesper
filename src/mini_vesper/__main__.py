import argparse
import sys

from mini_vesper.agent import generate_code, extract_code, run_code, describe_scene
from mini_vesper.robot import Robot
from mini_vesper.world import create_world

def main():
    parser = argparse.ArgumentParser(
        description="Let an LLM write and run a robot program for a task"
    )

    parser.add_argument("task", type=str, help="the task in plain language")
    parser.add_argument("--nogui", action="store_true", help="run without a window")
    parser.add_argument("--model", default="claude-haiku-5-5", help="the Claude model to use")
    parser.add_argument("--maxtokens", default=1500, help="max tokens the agent is allowed to use")

    args = parser.parse_args()

    robot_id, objects = create_world() if not(args.nogui) else create_world(gui=False)
    robot = Robot(robot_id, objects) if not(args.nogui) else Robot(robot_id, objects, realtime=False)

    try:
        output,usage = generate_code(robot, args.task, model=args.model, max_tokens=int(args.maxtokens))
        print("====RESPONSE====")
        print(output)
        print("Input tokens:", usage.input_tokens)
        print("Output tokens:", usage.output_tokens)

        code = extract_code(output)
    except (RuntimeError, ValueError) as e:
        print(f"Could not get code from the LLM: {e}")
        sys.exit(1)

    succes, error = run_code(code, robot)

    if succes:
        print("====SUCCES====")
    else:
        print("====FAILED====")
        print(error)

    print("====SCENE AFTER====")
    print(describe_scene(robot))

    if not(args.nogui):
        input("Press Enter to close the window...")

    sys.exit(0 if succes else 1)

if __name__ == "__main__":
    main()

