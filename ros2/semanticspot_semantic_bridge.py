#!/usr/bin/env python3
"""SemanticSpot: language -> resolved station ID -> ROS 2 message.

This is a SAFE semantic grounding milestone, not autonomous navigation.
The original factory_map.json contains illustrative poses, not calibrated
Webots/odom goals; never sends motion or unverified (x,y) coordinates.

From a ROS 2 shell, run python3 ros2/semanticspot_semantic_bridge.py.
"""

from pathlib import Path
import json
import sys
import time


PROJECT = Path(__file__).resolve().parents[1]
MAP = PROJECT / "config" / "factory_map.json"


def main():
    if not MAP.is_file():
        raise SystemExit(f"Map not found: {MAP}")
    if not (PROJECT / "semantic_spot" / "resolver.py").is_file():
        raise SystemExit(f"Resolver not found in {PROJECT}")

    sys.path.insert(0, str(PROJECT))
    from semantic_spot.resolver import GoalResolver

    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        raise SystemExit(
            "ROS 2 Python packages unavailable. Run: "
            "source /opt/ros/lyrical/setup.bash"
        ) from exc

    rclpy.init()
    node = rclpy.create_node("semanticspot_grounding_bridge")
    pub = node.create_publisher(String, "/spot/semantic_goal", 10)
    resolver = GoalResolver(MAP)

    print("\n=== SemanticSpot: Language -> ROS 2 Goal ID ===")
    print("This stage publishes station IDENTIFIERS only, not movement.")
    print("Original map coordinates are examples, NOT calibrated Webots locations.")
    print("Try: Go to the inspection station")
    print("Then: near the red machine")
    print("Or: Go to the charging dock")
    print("Type 'quit' to exit.\n")

    try:
        while rclpy.ok():
            try:
                command = input("SemanticSpot > ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if command.lower() in {"quit", "exit"}:
                break
            result = resolver.resolve(command)
            print(f"[{result.status}] {result.message}")
            if result.status != "resolved" or not result.goal:
                continue
            station_id = result.goal["station_id"]
            station = resolver.by_id[station_id]
            payload = {
                "station_id": station_id,
                "station_name": station["name"],
                "calibrated": False,
            }
            count = pub.get_subscription_count()
            if count == 0:
                print("[INFO] No listener detected. Start 'ros2 topic echo /spot/semantic_goal' in another terminal for verification.")
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=True)
            pub.publish(msg)
            # Keep the publisher alive long enough to transmit the message.
            time.sleep(0.2)
            print(f"[ROS 2] Published /spot/semantic_goal: {msg.data}")
            print("[SAFETY] No /cmd_vel published; no robot motion requested.\n")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("Bye!")


if __name__ == "__main__":
    main()
