#!/usr/bin/env python3
"""
Nœud Mission Supervisor.

- Surveille les autres nœuds et détecte ceux qui ne répondent plus
- Compte les lettres écrites et les ennemis éliminés
- Publie un rapport sur /mission_status
"""

import time

import rclpy
from mission_sime_interfaces.msg import EnemyStatus, RobotPose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class MissionSupervisor(Node):
    def __init__(self):
        super().__init__('mission_supervisor')

        self.declare_parameter('mission_timeout', 300.0)
        self.declare_parameter('communication_timeout', 10.0)
        self.delai_mission = self.get_parameter('mission_timeout').value
        self.delai_silence = self.get_parameter('communication_timeout').value

        self.debut = time.monotonic()
        self.duree_finale = None
        self.statut = 'running'
        self.vus = {}         # robot -> (dernier message, statut)
        self.silencieux = set()
        self.lettres = set()  # index des lettres commencées
        self.apparus = set()
        self.elimines = set()

        self.create_subscription(RobotPose, '/r2d2_pose', self.r2d2_callback, 10)
        self.create_subscription(RobotPose, '/c3po_pose', self.c3po_callback, 10)
        self.create_subscription(EnemyStatus, '/enemy_status', self.ennemi_callback, 10)
        self.publisher = self.create_publisher(String, '/mission_status', 10)
        self.create_timer(1.0, self.surveiller)
        self.create_timer(5.0, self.publier_rapport)

    def r2d2_callback(self, msg):
        self.vus['r2d2'] = (time.monotonic(), msg.status)
        if msg.status.startswith('writing_'):
            self.lettres.add(msg.status)
        elif msg.status == 'mission_complete' and self.statut == 'running':
            self.terminer('completed')

    def c3po_callback(self, msg):
        self.vus['c3po'] = (time.monotonic(), msg.status)

    def ennemi_callback(self, msg):
        self.vus['enemy_spawner'] = (time.monotonic(), 'active')
        if msg.state == 'alive':
            self.apparus.add(msg.name)
        elif msg.state == 'eliminated':
            self.elimines.add(msg.name)

    def terminer(self, statut):
        self.statut = statut
        self.duree_finale = time.monotonic() - self.debut
        self.get_logger().info(self.rapport())
        self.publier_rapport()

    def surveiller(self):
        maintenant = time.monotonic()
        muets = {nom for nom, (vu, _) in self.vus.items()
                 if maintenant - vu > self.delai_silence}
        for nom in muets - self.silencieux:
            self.get_logger().warning(f'{nom} ne répond plus')
        for nom in self.silencieux - muets:
            self.get_logger().info(f'{nom} répond de nouveau')
        self.silencieux = muets

        if self.statut == 'running' and maintenant - self.debut > self.delai_mission:
            self.terminer('timeout')

    def rapport(self):
        duree = self.duree_finale or time.monotonic() - self.debut
        lignes = [
            '=== RAPPORT MISSION SIME ===',
            f'Statut : {self.statut.upper()}',
            f'Durée : {duree:.1f} s',
            f'Lettres écrites : {len(self.lettres)}',
            f'Ennemis éliminés : {len(self.elimines)}/{len(self.apparus)}',
        ]
        for nom in ('r2d2', 'c3po', 'enemy_spawner'):
            if nom not in self.vus:
                etat = 'jamais vu'
            elif nom in self.silencieux:
                etat = 'ne répond plus'
            else:
                etat = self.vus[nom][1]
            lignes.append(f'{nom} : {etat}')
        return '\n'.join(lignes)

    def publier_rapport(self):
        self.publisher.publish(String(data=self.rapport()))


def main(args=None):
    rclpy.init(args=args)
    noeud = MissionSupervisor()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
