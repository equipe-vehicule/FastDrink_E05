"""Vérification géométrique vue de dessus : la voiture (rectangle) touche-t-elle un obstacle (rectangle) ?"""
from . import godot as gd
from .godot import Vec2


class GeometrieVoiture:
    @staticmethod
    def touche(essieu, cap, avant_mm, arriere_mm, demi_largeur_mm, obs_min, obs_max):
        """essieu : milieu de l'essieu arrière (mm) ; obs_min / obs_max : coins de l'obstacle, marges comprises."""
        avant = Vec2(gd.sin(cap), gd.cos(cap))
        droite = Vec2(gd.cos(cap), -gd.sin(cap))
        for a in [avant_mm, -arriere_mm]:
            for b in [demi_largeur_mm, -demi_largeur_mm]:
                c = essieu + avant * a + droite * b
                if c.x >= obs_min.x and c.x <= obs_max.x and c.y >= obs_min.y and c.y <= obs_max.y:
                    return True
        for o in [obs_min, Vec2(obs_max.x, obs_min.y), obs_max, Vec2(obs_min.x, obs_max.y)]:
            rel = o - essieu
            long = rel.dot(avant)
            lat = rel.dot(droite)
            if long >= -arriere_mm and long <= avant_mm and gd.absf(lat) <= demi_largeur_mm:
                return True
        return False
