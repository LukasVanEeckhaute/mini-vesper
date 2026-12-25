import argparse
import sys

from blockwright.agent import solve
from blockwright.robot import Robot
from blockwright.world import create_world

def main():
    parser = argparse.ArgumentParser(
        description="Let an LLM write and run a robot program for a task"
    )

    parser.add_argument("task", type=str, help="the task in plain language")
    parser.add_argument("--nogui", action="store_true", help="run without a window")
    parser.add_argument("--model", default="claude-haiku-5-5", help="the Claude model to use")
    parser.add_argument("--maxtokens", default=5000, help="max tokens the agent is allowed to use per try")
    parser.add_argument("--maxtries", default=3, help="max tries the agent attempts")

    args = parser.parse_args()

    robot_id, objects = create_world() if not(args.nogui) else create_world(gui=False)
    robot = Robot(robot_id, objects) if not(args.nogui) else Robot(robot_id, objects, realtime=False)

    outputs, errors, success = solve(robot, args.task, args.model, int(args.maxtokens), int(args.maxtries))
    

    if success:
        print("====SUCCES====")
    else:
        print("====FAILED====")
        count = 0
        for (output, tokens), error in zip(outputs, errors):
            print("Output:")
            print(output)
            print("Tokens:", tokens)
            print("Error:")
            print(error)
            
        

    if not(args.nogui):
        input("Press Enter to close the window...")

    sys.exit(0 if success else 1)

if __name__ == "__main__":
    main()

