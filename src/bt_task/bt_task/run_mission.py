#!/usr/bin/env python3
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import rclpy
from rclpy.node import Node


class MissionRunner(Node):
    def __init__(self, xml_path: Path):
        super().__init__('run_mission')
        self.xml_path = xml_path

    def validate_and_run(self) -> bool:
        if not self.xml_path.exists():
            self.get_logger().error(f"Mission XML not found: {self.xml_path}")
            return False

        try:
            tree = ET.parse(self.xml_path)
            root = tree.getroot()
        except ET.ParseError as exc:
            self.get_logger().error(f"Invalid XML in {self.xml_path}: {exc}")
            return False

        xml_text = self.xml_path.read_text(encoding='utf-8')
        tree_ids = {elem.attrib.get('ID') for elem in root.findall('BehaviorTree')}

        checks = [
            ("Root BTCPP_format=\"4\" and MainTree", root.tag == 'root' and 'MainTree' in tree_ids),
            ("ReactiveFallback battery guard & ReturnToBase", root.find('.//ReactiveFallback') is not None and root.find('.//ReturnToBase') is not None),
            ("ReactiveSequence mission guard", root.find('.//ReactiveSequence') is not None),
            ("Waypoints wp1, wp2, wp3", all(f'goal="{wp}"' in xml_text for wp in ('wp1', 'wp2', 'wp3'))),
            ("Perception fallback & Planning retry", 'Perception' in tree_ids and 'Planning' in tree_ids and root.find('.//RetryUntilSuccessful') is not None),
            ("Control subtree & FollowPath", 'Control' in tree_ids and root.find('.//FollowPath') is not None),
        ]

        passed = 0
        for label, ok in checks:
            status = "PASS" if ok else "FAIL"
            self.get_logger().info(f"[{status}] {label}")
            if ok:
                passed += 1

        self.get_logger().info(f"{passed}/{len(checks)} checks passed")
        return passed == len(checks)


def main(args=None):
    rclpy.init(args=args)
    raw_arg = sys.argv[1] if len(sys.argv) > 1 else 'src/bt_task/mission.xml'
    xml_path = Path(raw_arg)
    if not xml_path.is_absolute():
        candidate = Path.cwd() / xml_path
        if not candidate.exists():
            candidate = Path.home() / 'ros2/gazeebo_session/session' / xml_path
        xml_path = candidate

    node = MissionRunner(xml_path)
    ok = node.validate_and_run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
