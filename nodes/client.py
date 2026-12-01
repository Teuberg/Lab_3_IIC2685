#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose, PoseArray
from time import sleep
from threading import Thread
from nav_msgs.msg import OccupancyGrid

# Client que dispara /explore paso a paso.
#  - use_filter=False (por defecto): igual que antes, el siguiente /explore se habilita con /displacement.
#  - use_filter=True  (localization.xml): el siguiente /explore se habilita cuando el localizador
#    termino de actualizar el filtro (/particles), y se deja de explorar al recibir /localized.

EXPLORER_CHECK_RATE = 2.0

class Client(Node):
    def __init__(self, name):
        super().__init__(name)
        self.name = name

        self.declare_parameter('use_filter', False)
        self.use_filter = bool(self.get_parameter('use_filter').value)

        self.ready_to_explore = True
        self.displacement_received = False
        self.localized = False
        self.world_ready = 0
        self.displacement_list = []

        # /world_map se publica una sola vez (TRANSIENT_LOCAL): con QoS por defecto podia perderse
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.explorer_pub = self.create_publisher(Empty, "/explore", 1)
        self.displacement_sub = self.create_subscription(Pose, "/displacement", self.displacement_cb, 1)
        self.world_sub = self.create_subscription(OccupancyGrid, "/world_map", self.world_cb, map_qos)
        self.particles_sub = self.create_subscription(PoseArray, "/particles", self.particles_cb, 1)
        self.localized_sub = self.create_subscription(Empty, "/localized", self.localized_cb, 1)

    def check_connections(self):
        while rclpy.ok():
            self.get_logger().info(f"Esperando sub de {self.name}")

            if (self.explorer_pub.get_subscription_count() > 0):
                break
            sleep(0.1)

        self.get_logger().info(f"[{self.name}] Inicializando Client explorador :p (use_filter={self.use_filter})")

    #===========================
    #Callbacks
    def world_cb(self, msg):
        self.world_ready += 1

    def displacement_cb(self, msg):
        self.displacement_list.append(msg)
        self.displacement_received = True
        if not self.use_filter:
            self.ready_to_explore = True

    def particles_cb(self, msg):
        # Solo cuenta la actualizacion del filtro que viene DESPUES del desplazamiento del paso actual
        if self.use_filter and self.displacement_received:
            self.ready_to_explore = True

    def localized_cb(self, msg):
        self.localized = True

    #===========================
    #Funciones

    def auto_explorer(self):
        while rclpy.ok():
            sleep(EXPLORER_CHECK_RATE)
            if self.localized:
                self.get_logger().info(f"[{self.name}] Robot localizado: detengo la exploracion")
                break
            if(not(self.ready_to_explore)):
                continue

            self.displacement_received = False
            self.ready_to_explore = False
            self.explorer_pub.publish(Empty())
            self.get_logger().info(f"[{self.name}] Publicando /explore :p")



def main():
    rclpy.init()
    client = Client("Don_client")
    client.check_connections()

    while(client.world_ready < 1):
        client.get_logger().info("Esperando mapa...")
        rclpy.spin_once(client, timeout_sec=1.0)
    Thread(target=client.auto_explorer, daemon=True).start()

    try:
       rclpy.spin(client)
    except KeyboardInterrupt:
        pass
    finally:
        client.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()