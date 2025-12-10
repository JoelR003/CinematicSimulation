import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import sys
import termios
import tty
import os
import select
import time

class TeleopCommander(Node):
    def __init__(self):
        super().__init__('teleop_commander')
        self.publisher = self.create_publisher(Float64MultiArray, '/wheel_velocities', 10)
        self.linear_speed = 1.0
        self.angular_speed = 0.5

        print("""
Controla el robot con:
  ↑ : avanzar
  ↓ : retroceder
  ← : girar izquierda
  → : girar derecha
  w/x : aumentar/disminuir velocidad lineal
  e/c : aumentar/disminuir velocidad angular
  q : salir
""")

        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        self.run_loop()

    def run_loop(self):
        try:
            while rclpy.ok():
                if select.select([sys.stdin], [], [], 0.05)[0]:
                    c = sys.stdin.read(1)
                    if c == '\x1b':  # start of arrow key sequence
                        seq = sys.stdin.read(2)
                        msg = Float64MultiArray()
                        if seq == '[A':  # Up
                            msg.data = [self.linear_speed, self.linear_speed]
                        elif seq == '[B':  # Down
                            msg.data = [-self.linear_speed, -self.linear_speed]
                        elif seq == '[C':  # Right
                            msg.data = [self.angular_speed, -self.angular_speed]
                        elif seq == '[D':  # Left
                            msg.data = [-self.angular_speed, self.angular_speed]
                        else:
                            continue
                        self.publisher.publish(msg)
                        #self.get_logger().info(f'Comando: {msg.data}')
                    elif c == 'w':
                        self.linear_speed *= 1.1
                        #print(f"Velocidad lineal: {self.linear_speed:.2f}")
                    elif c == 'x':
                        self.linear_speed *= 0.9
                        #print(f"Velocidad lineal: {self.linear_speed:.2f}")
                    elif c == 'e':
                        self.angular_speed *= 1.1
                        #print(f"Velocidad angular: {self.angular_speed:.2f}")
                    elif c == 'c':
                        self.angular_speed *= 0.9
                        #print(f"Velocidad angular: {self.angular_speed:.2f}")
                    elif c == 'q':
                        print("Saliendo...")
                        break
                else:
                    time.sleep(0.05)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    TeleopCommander()

if __name__ == '__main__':
    main()

