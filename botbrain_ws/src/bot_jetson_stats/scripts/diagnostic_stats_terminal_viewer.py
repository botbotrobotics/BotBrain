#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class DiagnosticStatsPrinter(Node):
    def __init__(self):
        super().__init__('diagnostic_stats_printer')
        self.subscription = self.create_subscription(
            String,
            'diagnostic_stats',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        # This decodes literal \n into real newlines, and removes extra quotes
        clean_text = msg.data.encode('utf-8').decode('unicode_escape').strip('"')
        print(clean_text)
        print("=" * 80)  # Separator between messages

def main(args=None):
    rclpy.init(args=args)
    node = DiagnosticStatsPrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()