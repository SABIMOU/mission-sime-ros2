"""
Calculs de la mission, sans dépendance à ROS.

Les garder ici permet de les tester avec pytest, sans lancer de nœud.
"""

import math
from dataclasses import dataclass

TAILLE_FENETRE = 11.08  # côté de la fenêtre turtlesim
MARGE = 0.5

LARGEUR_LETTRE = 0.6
HAUTEUR_LETTRE = 1.4
AVANCE = 0.85  # distance entre le début de deux lettres

# Chaque lettre est une liste de traits. Le stylo est levé entre deux traits.
# Coordonnées dans un carré unité : x de 0 à 1, y de 0 (bas) à 1 (haut).
LETTRES = {
    'A': [[(0, 0), (0.5, 1), (1, 0)], [(0.25, 0.5), (0.75, 0.5)]],
    'E': [[(1, 0), (0, 0), (0, 1), (1, 1)], [(0, 0.5), (0.8, 0.5)]],
    'I': [[(0.5, 0), (0.5, 1)]],
    'M': [[(0, 0), (0, 1), (0.5, 0.5), (1, 1), (1, 0)]],
    'R': [[(0, 0), (0, 1), (1, 1), (1, 0.5), (0, 0.5), (1, 0)]],
    'S': [[(0, 0), (1, 0), (1, 0.5), (0, 0.5), (0, 1), (1, 1)]],
    'T': [[(0, 1), (1, 1)], [(0.5, 1), (0.5, 0)]],
}


@dataclass(frozen=True)
class Etape:
    """Un déplacement de R2-D2 : destination, stylo posé ou levé, lettre en cours."""

    x: float
    y: float
    stylo: bool
    lettre: str
    index: int


def largeur_texte(texte):
    """Largeur occupée par le texte, en unités turtlesim."""
    return (len(texte) - 1) * AVANCE + LARGEUR_LETTRE


def tracer_texte(texte):
    """Renvoie les étapes qui écrivent le texte, centré dans la fenêtre."""
    inconnues = set(texte) - set(LETTRES) - {' '}
    if inconnues:
        raise ValueError(f'Lettres non définies : {sorted(inconnues)}')
    if largeur_texte(texte) > TAILLE_FENETRE - 2 * MARGE:
        raise ValueError(f'Texte trop long pour la fenêtre : {texte!r}')

    depart_x = (TAILLE_FENETRE - largeur_texte(texte)) / 2
    depart_y = (TAILLE_FENETRE - HAUTEUR_LETTRE) / 2

    etapes = []
    for i, lettre in enumerate(texte):
        for trait in LETTRES.get(lettre, []):
            for j, (u, v) in enumerate(trait):
                etapes.append(Etape(
                    x=depart_x + i * AVANCE + u * LARGEUR_LETTRE,
                    y=depart_y + v * HAUTEUR_LETTRE,
                    stylo=j > 0,
                    lettre=lettre,
                    index=i,
                ))
    return etapes


def avancer(x, y, cible_x, cible_y, pas):
    """Avance d'au plus `pas` vers la cible, sans jamais la dépasser."""
    distance = math.hypot(cible_x - x, cible_y - y)
    if distance <= pas:
        return cible_x, cible_y
    ratio = pas / distance
    return x + (cible_x - x) * ratio, y + (cible_y - y) * ratio


def borner(valeur):
    """Garde une coordonnée à l'intérieur de la fenêtre."""
    return min(max(valeur, MARGE), TAILLE_FENETRE - MARGE)


def position_de_suivi(suiveur, meneur, distance_voulue, pas, tolerance=0.1):
    """
    Prochaine position (x, y) du suiveur, ou None s'il est à la bonne distance.

    Il s'approche s'il est trop loin et recule s'il est trop près.
    """
    dx, dy = meneur[0] - suiveur[0], meneur[1] - suiveur[1]
    distance = math.hypot(dx, dy)
    if distance == 0 or abs(distance - distance_voulue) <= tolerance:
        return None
    ratio = (distance - distance_voulue) / distance
    x, y = avancer(
        suiveur[0], suiveur[1],
        suiveur[0] + dx * ratio, suiveur[1] + dy * ratio, pas)
    return borner(x), borner(y)


def plus_proche(position, ennemis, portee):
    """Nom de l'ennemi le plus proche à portée, ou None. `ennemis` : {nom: (x, y)}."""
    if not ennemis:
        return None
    nom = min(ennemis, key=lambda n: math.dist(position, ennemis[n]))
    return nom if math.dist(position, ennemis[nom]) <= portee else None
