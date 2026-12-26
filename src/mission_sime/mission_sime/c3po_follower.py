#!/usr/bin/env python3
"""
Nœud C-3PO Follower.

- Suit R2-D2 à une distance configurable
- Interrompt le suivi pour éliminer un ennemi à portée
"""

import math

import rclpy
from mission_sime_interfaces.msg import EnemyStatus, RobotPose
from mission_sime_interfaces.srv import RemoveRobot
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim.srv import SetPen, Spawn, TeleportAbsolute

from mission_sime.geometrie import plus_proche, position_de_suivi

PERIODE = 0.1  # secondes


class C3POFollower(Node):
    def __init__(self):
        super().__init__('c3po_follower')

        self.declare_parameter('spawn_x', 8.0)
        self.declare_parameter('spawn_y', 2.0)
        self.declare_parameter('speed', 3.0)
        self.declare_parameter('follow_distance', 2.0)
        self.declare_parameter('elimination_range', 1.5)
        self.vitesse = self.get_parameter('speed').value
        self.distance_voulue = self.get_parameter('follow_distance').value
        self.portee = self.get_parameter('elimination_range').value

        self.pose = RobotPose(
            name='c3po',
            x=self.get_parameter('spawn_x').value,
            y=self.get_parameter('spawn_y').value,
            status='initializing')
        self.r2d2 = None
        self.ennemis = {}     # nom -> (x, y)
        self.apparu = False
        self.occupe = False   # vrai pendant un appel de service

        self.publisher = self.create_publisher(RobotPose, '/c3po_pose', 10)
        self.create_subscription(RobotPose, '/r2d2_pose', self.r2d2_callback, 10)
        self.create_subscription(EnemyStatus, '/enemy_status', self.ennemi_callback, 10)
        # Groupe à part : sinon la réponse d'un service attendrait la fin du
        # callback qui l'attend lui-même, et le nœud se bloquerait.
        groupe = ReentrantCallbackGroup()
        self.spawn = self.create_client(Spawn, '/spawn', callback_group=groupe)
        self.set_pen = self.create_client(SetPen, '/turtle2/set_pen', callback_group=groupe)
        self.teleport = self.create_client(
            TeleportAbsolute, '/turtle2/teleport_absolute', callback_group=groupe)
        self.remove = self.create_client(RemoveRobot, '/remove_robot', callback_group=groupe)

        self.create_timer(PERIODE, self.boucle)
        self.get_logger().info('C-3PO prêt, en attente de turtlesim')

    def r2d2_callback(self, msg):
        self.r2d2 = msg

    def ennemi_callback(self, msg):
        if msg.state == 'alive':
            self.ennemis[msg.name] = (msg.x, msg.y)
        else:
            self.ennemis.pop(msg.name, None)

    async def boucle(self):
        if not self.occupe:
            self.occupe = True
            try:
                await self.agir()
            finally:
                self.occupe = False
        self.publisher.publish(self.pose)

    async def agir(self):
        if not self.apparu:
            await self.apparaitre()
            return

        cible = plus_proche((self.pose.x, self.pose.y), self.ennemis, self.portee)
        if cible is not None and self.remove.service_is_ready():
            self.pose.status = 'fighting'
            self.publisher.publish(self.pose)
            await self.eliminer(cible)
            return

        if self.r2d2 is None or not self.teleport.service_is_ready():
            self.pose.status = 'waiting'
            return
        self.pose.status = 'following'
        suivante = position_de_suivi(
            (self.pose.x, self.pose.y), (self.r2d2.x, self.r2d2.y),
            self.distance_voulue, self.vitesse * PERIODE)
        if suivante is not None:
            await self.deplacer(*suivante)

    async def apparaitre(self):
        """Crée turtle2 : ses services n'existent qu'après cet appel."""
        if not self.spawn.service_is_ready():
            return
        reponse = await self.spawn.call_async(Spawn.Request(
            x=self.pose.x, y=self.pose.y, theta=0.0, name='turtle2'))
        if reponse is None or not reponse.name:
            self.get_logger().warning(
                'turtle2 existe déjà, C-3PO la reprend', once=True)
        if not self.set_pen.service_is_ready():
            self.pose.status = 'waiting'
            self.apparu = self.set_pen.wait_for_service(timeout_sec=2.0)
            if not self.apparu:
                return
        # Stylo levé : C-3PO ne doit pas barrer le texte de R2-D2.
        await self.set_pen.call_async(SetPen.Request(off=1))
        self.apparu = True
        self.get_logger().info('C-3PO est apparu')

    async def eliminer(self, nom):
        self.get_logger().info(f'Élimination de {nom}')
        reponse = await self.remove.call_async(RemoveRobot.Request(name=nom))
        # Même en cas de refus, on oublie l'ennemi : s'il est encore vivant,
        # le prochain /enemy_status le fera réapparaître dans la liste.
        self.ennemis.pop(nom, None)
        if not reponse.success:
            self.get_logger().warning(f'Échec : {reponse.message}')

    async def deplacer(self, x, y):
        theta = math.atan2(self.r2d2.y - y, self.r2d2.x - x)
        await self.teleport.call_async(
            TeleportAbsolute.Request(x=float(x), y=float(y), theta=float(theta)))
        self.pose.x, self.pose.y, self.pose.theta = float(x), float(y), float(theta)


def main(args=None):
    rclpy.init(args=args)
    noeud = C3POFollower()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
