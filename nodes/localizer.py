#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from std_msgs.msg import Empty, Float64MultiArray

# PROFE AVISO QUE CAMBIE UN PAR DE COSAS PARA QUE PARE CUANDO LLEGA A UN NIVEL DE CERTEZA

SENSOR_DELAY = 0.3          # s: espera pa repetir el ciclo


SIGMA_TRANS_BASE = 0.01     # f
SIGMA_TRANS_REL = 0.05      # fraccion de la distancia avanzada
SIGMA_ROT_BASE = 0.02       # rad
SIGMA_ROT_REL = 0.05        # fraccion del giro
SIGMA_DRIFT = 0.02          # rad: deriva angular al avanzar

# Jitter post-resampleo
JITTER_XY = 0.005
JITTER_TH = 0.01

# Criterio de localizacion
CLUSTER_RADIUS = 0.15       # Este es criterio radial para definir cluster
CLUSTER_ANGLE = 0.35        # Y acá el angulo
CLUSTER_FRACTION = 0.9  # YA ACA LO AGREGUE PROFE AHORA PARARA CUANDO LLEGUE A ESTE
MIN_UPDATES = 0 # NO ME PEGUE POR CAMBIAR CODIGO NO SE LEER PERDOOON 

FRAME = "world_map"


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))
    # Ahorra harto tiempo eto


class Localizer(Node):
    def __init__(self):
        super().__init__("Localizer")
        self.declare_parameter("n_particles", 3000) #esto es de base nomas 
        self.declare_parameter("temper", 0.5) # despues se cambia abajo por el launchfile
        self.n = int(self.get_parameter("n_particles").value)
        self.temper = float(self.get_parameter("temper").value)
        self.rng = np.random.default_rng()

        self.grid = None
        self.particles = None
        self.waiting = False
        self.localized = False
        self.updates = 0
        self.timer = None

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/world_map", self.map_cb, map_qos)
        self.create_subscription(Pose, "/displacement", self.displacement_cb, 5)
        self.create_subscription(Float64MultiArray, "/probabilidad_poses", self.probs_cb, 5)

        self.particles_pub = self.create_publisher(PoseArray, "/particles", 5)
        self.hyp_pub = self.create_publisher(PoseArray, "/poses_hipotesis", 5)
        self.estimate_pub = self.create_publisher(PoseStamped, "/estimated_pose", 5)
        self.localized_pub = self.create_publisher(Empty, "/localized", 1)

    # ===========================
    # Callbacks
    # ==========================

    def map_cb(self, msg): # Recibo lo de la parte 2
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y
        self.w = msg.info.width
        self.h = msg.info.height
        self.grid = np.array(msg.data, dtype=np.int8).reshape((self.h, self.w))
        self.free_cells = np.argwhere(self.grid == 0) 
        if len(self.free_cells) == 0:
            self.get_logger().error("El mapa no tiene celdas libres (grid == 0)")
            return
        self.init_particles()
        self.get_logger().info(
            f'{self.n} particulas iniciales, temper={self.temper}, frame_mapa="{msg.header.frame_id}"')

    def displacement_cb(self, msg): 
        if self.particles is None or self.localized or self.waiting:
            return # Acá le digo que pare si llega al requerimiento se quede quietito
        d = msg.position.x
        yaw = 2.0 * math.atan2(msg.orientation.z, msg.orientation.w)
        p, N = self.particles, self.n 
        # Esto es la inserción de ruido, en caso que se quiera bajar el error se podria
        # Disminuir acá pero con disreciom
        if abs(yaw) > 1e-6:
            sigma = SIGMA_ROT_BASE + SIGMA_ROT_REL * abs(yaw)
            p[:, 2] = wrap(p[:, 2] + yaw + self.rng.normal(0, sigma, N))
        if abs(d) > 1e-6:
            sigma = SIGMA_TRANS_BASE + SIGMA_TRANS_REL * abs(d)
            dd = d + self.rng.normal(0, sigma, N)
            p[:, 2] = wrap(p[:, 2] + self.rng.normal(0, SIGMA_DRIFT, N))
            p[:, 0] += dd * np.cos(p[:, 2])
            p[:, 1] += dd * np.sin(p[:, 2])

        self.waiting = True
        self.timer = self.create_timer(SENSOR_DELAY, self.send_hypotheses)

    def send_hypotheses(self): # Esto ve lo de publicar lo que cree por probabilidad
        self.timer.cancel()
        self.destroy_timer(self.timer)
        self.hyp_pub.publish(self.to_pose_array())

    def probs_cb(self, msg): # CB principal, pondera, remuestrea con ruido
        # y publica las particulas
        if not self.waiting:
            return
        logq = np.array(msg.data, dtype=float)
        if len(logq) != self.n:
            return
        self.waiting = False

        valid = self.valid_mask()
        logw = self.temper * logq
        logw[~valid] = -np.inf
        finite = np.isfinite(logw)
        if not finite.any():
            self.get_logger().warn("Sin particulas validas, salto esta correccion")
            self.particles_pub.publish(self.to_pose_array())
            return
        logw[finite] -= logw[finite].max()
        w = np.exp(logw)
        w /= w.sum()

        idx = self.low_variance_resample(w)
        self.particles = self.particles[idx]
        self.particles[:, 0] += self.rng.normal(0, JITTER_XY, self.n)
        self.particles[:, 1] += self.rng.normal(0, JITTER_XY, self.n)
        self.particles[:, 2] = wrap(self.particles[:, 2] + self.rng.normal(0, JITTER_TH, self.n))
        self.updates += 1
        mx, my = np.median(self.particles[:, 0]), np.median(self.particles[:, 1])
        frac = np.mean(np.hypot(self.particles[:, 0] - mx, self.particles[:, 1] - my) < CLUSTER_RADIUS)
        self.get_logger().info(
            f"upd {self.updates}: mediana=({mx:.2f}, {my:.2f}) "
            f"en_cluster={frac*100:.0f}% validas={valid.mean()*100:.0f}% max_logq={logq.max():.1f}")
        self.publish_estimate(mx, my)

        pose = self.check_localized() if self.updates >= MIN_UPDATES else None
        if pose is not None:
            self.localized = True
            self.localized_pub.publish(Empty())
            x, y, th = pose
            self.publish_estimate(x, y, th)
            self.get_logger().info(f"LOCALIZADO en {self.updates} pasos")
            print(f"Pose localizada: x={x:.3f} m, y={y:.3f} m, theta={th:.3f} rad "
                  f"({math.degrees(th):.1f} deg)", flush=True)
        self.particles_pub.publish(self.to_pose_array())

    # ===========================
    # Funciones (Como apoyo mas q nada pa q no quede gigante el codigo, lo dejo aca nomas)
    # ===========================

    def init_particles(self): #Para darle aleatoriedad alas particulas 
        idx = self.rng.integers(0, len(self.free_cells), self.n)
        rc = self.free_cells[idx]
        x = self.ox + (rc[:, 1] + self.rng.random(self.n) - 0.5) * self.res
        y = self.oy + (rc[:, 0] + self.rng.random(self.n) - 0.5) * self.res
        th = self.rng.uniform(-np.pi, np.pi, self.n)
        self.particles = np.column_stack((x, y, th))
        self.particles_pub.publish(self.to_pose_array())

    def valid_mask(self): # Este watea al principio pero despues es solido
        col = np.round((self.particles[:, 0] - self.ox) / self.res).astype(int)
        row = np.round((self.particles[:, 1] - self.oy) / self.res).astype(int)
        inb = (row >= 0) & (row < self.h) & (col >= 0) & (col < self.w)
        ok = np.zeros(self.n, dtype=bool)
        ok[inb] = self.grid[row[inb], col[inb]] == 0
        return ok

    def low_variance_resample(self, w): # suma de los pesos (jaja cumsum)
        positions = (self.rng.random() + np.arange(self.n)) / self.n
        cumsum = np.cumsum(w)
        cumsum[-1] = 1.0
        return np.searchsorted(cumsum, positions)

    def check_localized(self): #re ponderazión
        x, y, th = self.particles.T
        near = np.hypot(x - np.median(x), y - np.median(y)) < CLUSTER_RADIUS
        if near.sum() < CLUSTER_FRACTION * self.n:
            return None
        mth = math.atan2(np.sin(th[near]).mean(), np.cos(th[near]).mean())
        ok = near & (np.abs(wrap(th - mth)) < CLUSTER_ANGLE)
        if ok.sum() < CLUSTER_FRACTION * self.n:
            return None
        mth = math.atan2(np.sin(th[ok]).mean(), np.cos(th[ok]).mean())
        return float(x[ok].mean()), float(y[ok].mean()), mth

    def publish_estimate(self, x, y, th=None): #publish para el angulo en cuaterniones
        if th is None:
            near = np.hypot(self.particles[:, 0] - x, self.particles[:, 1] - y) < CLUSTER_RADIUS
            t = self.particles[near, 2] if near.any() else self.particles[:, 2]
            th = math.atan2(np.sin(t).mean(), np.cos(t).mean())
        msg = PoseStamped()
        msg.header.frame_id = FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.orientation.w = math.cos(th / 2.0)
        self.estimate_pub.publish(msg)

    def to_pose_array(self): # De array a pose
        msg = PoseArray()
        msg.header.frame_id = FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py, pth in self.particles:
            p = Pose()
            p.position.x, p.position.y = float(px), float(py)
            p.orientation.z = math.sin(pth / 2.0)
            p.orientation.w = math.cos(pth / 2.0)
            msg.poses.append(p)
        return msg


def main():
    rclpy.init()
    node = Localizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()