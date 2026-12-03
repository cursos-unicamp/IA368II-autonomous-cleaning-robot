"""place_navigator de la Fase 3 (pepper_visitors) para SAM: el mismo nodo, pero las etiquetas de los lugares en RViz
muestran el nombre en portugués de config/places.yaml sin artículo («cozinha», «sala de jantar», «quarto»…) en vez
de la clave interna (comedor, dormitorio, bano…). Las claves no cambian: las usan las órdenes, la app y sam_fetch.

    ros2 run sam_coppelia place_navigator --ros-args -p places_file:=.../places.yaml

O texto do RViz (fonte Ogre) não tem acentos e desenha cada espaço como um buraco enorme: «balcão da cozinha»
saía «balc o   da   cozinha». Por isso `rviz_text` tira os acentos e põe uma palavra por linha.
"""
import unicodedata

import rclpy
from visualization_msgs.msg import Marker

from pepper_visitors import place_navigator as base


def label(name):
    for art in ("os ", "as ", "o ", "a "):
        if name.startswith(art):
            return name[len(art):]
    return name


def rviz_text(text):
    """«balcão da cozinha» -> "balcao\nda\ncozinha": sem acentos e uma palavra por linha (ver o docstring)."""
    ascii_ = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    return "\n".join(ascii_.split())


class SamPlaceNavigator(base.PlaceNavigator):
    def _markers(self):
        arr = super()._markers()
        names = [label(str(p.get("name", key))) for key, p in self.places.items()]
        for m in arr.markers:
            if m.type == Marker.TEXT_VIEW_FACING and m.ns == "places" and m.id // 2 < len(names):
                m.text = rviz_text(names[m.id // 2])
        return arr


def main():
    rclpy.init()
    node = SamPlaceNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
