"""Keyboard teleoperation with release-to-stop and a separate bridge timeout."""
import curses
import time

from geometry_msgs.msg import Twist
import rclpy

KEYS = {'w': (.25, 0.), 's': (-.20, 0.), 'a': (0., .48), 'd': (0., -.48),
        'q': (.18, .35), 'e': (.18, -.35), ' ': (0., 0.)}


def main(screen):
    rclpy.init()
    node = rclpy.create_node('s1_keyboard')
    publisher = node.create_publisher(Twist, '/s1/control/cmd_vel', 1)
    screen.nodelay(True)
    screen.addstr(0, 0, 'W/S forward/reverse, A/D turn, Q/E arc, SPACE stop, X exit')
    screen.refresh()
    last_key = 0.0
    velocity = (0., 0.)
    try:
        while rclpy.ok():
            key = screen.getch()
            now = time.monotonic()
            if 0 <= key <= 255:
                char = chr(key).lower()
                if char == 'x':
                    break
                if char in KEYS:
                    velocity = KEYS[char]
                    last_key = now
            command = Twist()
            if now-last_key < .33:
                command.linear.x, command.angular.z = velocity
            publisher.publish(command)
            time.sleep(.04)
    finally:
        publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    curses.wrapper(main)
