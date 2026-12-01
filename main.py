#!/usr/bin/env python3
"""Run the SemanticSpot baseline in a terminal (no ROS installation required)."""
from pathlib import Path
from semantic_spot.resolver import GoalResolver


def main() -> None:
    resolver = GoalResolver(Path(__file__).parent / "config" / "factory_map.json")
    print("SemanticSpot | Semantic grounding baseline (simulation not connected)")
    print("Try: 'Go to the inspection station' or 'Go to the inspection station near the red machine'")
    print("Type 'quit' to exit.\n")
    while True:
        try:
            instruction = input("Command > ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nBye!")
            return
        if instruction.lower() in ("quit", "exit"):
            print("Bye!")
            return
        result = resolver.resolve(instruction)
        print(f"[{result.status}] {result.message}")
        if result.goal:
            goal = result.goal
            print(f"Navigation target (NOT sent): frame={goal['frame_id']}, "
                  f"x={goal['x']:.2f}, y={goal['y']:.2f}, yaw={goal['yaw_deg']}°")
        print()


if __name__ == "__main__":
    main()
