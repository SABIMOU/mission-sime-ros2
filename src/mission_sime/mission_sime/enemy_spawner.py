#!/usr/bin/env python3
"""
Nœud Enemy Spawner.

- Fait apparaître des ennemis à intervalle régulier
- Répond aux demandes /spawn_robot et /remove_robot
- Publie l'état des ennemis sur /enemy_status
"""

import math
import random

import rclpy
from mission_sime_interfaces.msg import EnemyStatus
from mission_sime_interfaces.srv import RemoveRobot, SpawnRobot
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim.srv import Kill, Spawn


class EnemySpawner(Node):
    def __init__(self):
        super().__init__('enemy_spawner')

        self.declare_parameter('spawn_rate', 5.0)
        self.declare_parameter('max_enemies', 5)
        self.max_ennemis = self.get_parameter('max_enemies').value

        self.ennemis = {}  # nom -> EnemyStatus
        self.compteur = 0

        self.publisher = self.create_publisher(EnemyStatus, '/enemy_status', 10)
        self.create_service(SpawnRobot, '/spawn_robot', self.spawn_callback)
        self.create_service(RemoveRobot, '/remove_robot', self.remove_callback)
        # Groupe à part : sinon la réponse d'un service attendrait la fin du
        # callback qui l'attend lui-même, et le nœud se bloquerait.
        groupe = ReentrantCallbackGroup()
        self.spawn = self.create_client(Spawn, '/spawn', callback_group=groupe)
        self.kill = self.create_client(Kill, '/kill', callback_group=groupe)

        self.create_timer(self.get_parameter('spawn_rate').value, self.apparition_auto)
        self.create_timer(1.0, self.publier_etats)
        self.get_logger().info('Générateur d\'ennemis prêt')

    async def apparition_auto(self):
        if len(self.ennemis) < self.max_ennemis:
            await self.creer(self.nouveau_nom(), *self.position_aleatoire())

    def nouveau_nom(self):
        self.compteur += 1
        return f'enemy_{self.compteur}'

    @staticmethod
    def position_aleatoire():
        return random.uniform(1.0, 10.0), random.uniform(1.0, 10.0)

    async def creer(self, nom, x, y):
        """Fait apparaître une tortue ennemie. Renvoie False en cas d'échec."""
        if not self.spawn.service_is_ready():
            return False
        ennemi = EnemyStatus(name=nom, x=float(x), y=float(y), state='spawning')
        self.publisher.publish(ennemi)
        reponse = await self.spawn.call_async(Spawn.Request(
            x=ennemi.x, y=ennemi.y, theta=random.uniform(0, 2 * math.pi), name=nom))
        # turtlesim renvoie un nom vide si le nom est déjà pris.
        if not reponse.name:
            ennemi.state = 'failed'
            self.publisher.publish(ennemi)
            return False
        ennemi.state = 'alive'
        self.ennemis[nom] = ennemi
        self.publisher.publish(ennemi)
        self.get_logger().info(f'{nom} apparu en ({x:.1f}, {y:.1f})')
        return True

    async def spawn_callback(self, request, response):
        nom = request.name or self.nouveau_nom()
        x, y = request.x, request.y
        if x == 0.0 and y == 0.0:  # position non précisée
            x, y = self.position_aleatoire()
        response.success = nom not in self.ennemis and await self.creer(nom, x, y)
        response.message = (
            f'{nom} apparu en ({x:.1f}, {y:.1f})' if response.success
            else f'Impossible de créer {nom} : nom déjà pris ou turtlesim absent')
        return response

    async def remove_callback(self, request, response):
        ennemi = self.ennemis.pop(request.name, None)
        if ennemi is None:
            response.success = False
            response.message = f'{request.name} est inconnu'
            return response
        await self.kill.call_async(Kill.Request(name=request.name))
        ennemi.state = 'eliminated'
        self.publisher.publish(ennemi)
        response.success = True
        response.message = f'{request.name} éliminé'
        self.get_logger().info(response.message)
        return response

    def publier_etats(self):
        for ennemi in self.ennemis.values():
            self.publisher.publish(ennemi)


def main(args=None):
    rclpy.init(args=args)
    noeud = EnemySpawner()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
