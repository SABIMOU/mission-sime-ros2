#!/usr/bin/env python3
"""
Nœud R2-D2 Master.

- Écrit « MASTER SIME » au centre de l'écran
- Change la couleur du stylo à chaque lettre
- Publie sa position réelle sur /r2d2_pose
"""

import math
import random

import rclpy
from mission_sime_interfaces.msg import RobotPose
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from turtlesim.msg import Pose
from turtlesim.srv import SetPen, TeleportAbsolute

from mission_sime.geometrie import avancer, tracer_texte

PERIODE = 0.05  # secondes

COULEURS = {
    'red': (255, 0, 0),
    'green': (0, 255, 0),
    'blue': (0, 0, 255),
    'yellow': (255, 255, 0),
    'purple': (255, 0, 255),
    'orange': (255, 165, 0),
    'pink': (255, 192, 203),
}


class R2D2Master(Node):
    def __init__(self):
        super().__init__('r2d2_master')

        self.declare_parameter('texte', 'MASTER SIME')
        self.declare_parameter('speed', 4.0)
        self.declare_parameter('pen_colors', ['red', 'green', 'blue', 'yellow', 'purple'])
        self.vitesse = self.get_parameter('speed').value
        self.couleurs = [
            c for c in self.get_parameter('pen_colors').value if c in COULEURS] or ['red']

        self.etapes = tracer_texte(self.get_parameter('texte').value)
        self.position = 0          # index de l'étape en cours
        self.lettre_index = None   # lettre en cours, pour changer de couleur
        self.stylo_pose = None     # état du stylo déjà envoyé à turtlesim
        self.pose = None           # dernière pose reçue de turtlesim
        self.statut = 'waiting'
        self.occupe = False        # vrai pendant un appel de service

        self.publisher = self.create_publisher(RobotPose, '/r2d2_pose', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)
        # Groupe à part : sinon la réponse d'un service attendrait la fin du
        # callback qui l'attend lui-même, et le nœud se bloquerait.
        groupe = ReentrantCallbackGroup()
        self.set_pen = self.create_client(SetPen, '/turtle1/set_pen', callback_group=groupe)
        self.teleport = self.create_client(
            TeleportAbsolute, '/turtle1/teleport_absolute', callback_group=groupe)
        self.clear = self.create_client(Empty, '/clear', callback_group=groupe)

        self.create_timer(PERIODE, self.boucle)
        self.create_timer(0.1, self.publier_pose)
        self.get_logger().info('R2-D2 prêt, en attente de turtlesim')

    def pose_callback(self, msg):
        self.pose = msg

    async def boucle(self):
        """
        Exécute un petit déplacement.

        Les appels de service sont attendus avec `await` : l'exécuteur continue de
        tourner, alors que `spin_until_future_complete` dans un callback le bloque.
        """
        if self.occupe or self.pose is None or self.statut == 'mission_complete':
            return
        if not all(c.service_is_ready() for c in (self.set_pen, self.teleport, self.clear)):
            return
        self.occupe = True
        try:
            await self.avancer_dans_le_trace()
        finally:
            self.occupe = False

    async def avancer_dans_le_trace(self):
        if self.statut == 'waiting':
            await self.regler_stylo(False)
            await self.clear.call_async(Empty.Request())
            self.statut = 'starting'

        if self.position >= len(self.etapes):
            await self.regler_stylo(False)
            self.statut = 'mission_complete'
            self.get_logger().info('Écriture terminée')
            return

        etape = self.etapes[self.position]
        if etape.index != self.lettre_index:
            self.lettre_index = etape.index
            self.couleur = random.choice(self.couleurs)
            self.stylo_pose = None
            self.statut = f'writing_{etape.index}_{etape.lettre}'
            self.get_logger().info(f'Lettre {etape.lettre} en {self.couleur}')
        await self.regler_stylo(etape.stylo)

        x, y = avancer(
            self.pose.x, self.pose.y, etape.x, etape.y, self.vitesse * PERIODE)
        requete = TeleportAbsolute.Request()
        requete.x, requete.y = float(x), float(y)
        requete.theta = float(math.atan2(etape.y - self.pose.y, etape.x - self.pose.x))
        await self.teleport.call_async(requete)
        self.pose.x, self.pose.y, self.pose.theta = requete.x, requete.y, requete.theta
        if (x, y) == (etape.x, etape.y):
            self.position += 1

    async def regler_stylo(self, pose):
        if pose == self.stylo_pose:
            return
        r, g, b = COULEURS[getattr(self, 'couleur', 'red')]
        requete = SetPen.Request(r=r, g=g, b=b, width=3, off=0 if pose else 1)
        await self.set_pen.call_async(requete)
        self.stylo_pose = pose

    def publier_pose(self):
        if self.pose is None:
            return
        self.publisher.publish(RobotPose(
            name='r2d2', x=self.pose.x, y=self.pose.y,
            theta=self.pose.theta, status=self.statut))


def main(args=None):
    rclpy.init(args=args)
    noeud = R2D2Master()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
