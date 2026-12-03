#!/usr/bin/env python3
"""rviz/sam_cleaning.rviz = rviz/sam.rviz + las capas de la limpieza (como pepper_cleaning/tools/make_rviz.py).

    python3 sam_coppelia/tools/make_rviz_cleaning.py
"""
import os

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
cfg = yaml.safe_load(open(os.path.join(PKG, "rviz", "sam.rviz")))
displays = cfg["Visualization Manager"]["Displays"]
qos = {"Depth": 5, "Durability Policy": "Transient Local", "History Policy": "Keep Last",
       "Reliability Policy": "Reliable"}
names = {d.get("Name") for d in displays}
extra = [
    {"Class": "rviz_default_plugins/Map", "Name": "Piso sucio", "Enabled": True, "Alpha": 0.6,
     "Color Scheme": "costmap", "Draw Behind": False, "Topic": {**qos, "Value": "/pepper/dirt/grid"},
     "Update Topic": {**qos, "Durability Policy": "Volatile", "Value": "/pepper/dirt/grid_updates"},
     "Use Timestamp": False, "Value": True},
    {"Class": "rviz_default_plugins/MarkerArray", "Name": "Base de carga", "Enabled": True,
     "Namespaces": {}, "Topic": {**qos, "Value": "/pepper/dock/markers"}, "Value": True},
    {"Class": "rviz_default_plugins/MarkerArray", "Name": "Lugares", "Enabled": True,
     "Namespaces": {}, "Topic": {**qos, "Value": "/pepper/places/markers"}, "Value": True},
    {"Class": "rviz_default_plugins/Path", "Name": "Plan de limpieza", "Enabled": True,
     "Color": "25; 255; 140", "Alpha": 0.8, "Line Style": "Lines", "Line Width": 0.03,
     "Buffer Length": 1, "Head Diameter": 0.3, "Head Length": 0.2, "Length": 0.3, "Radius": 0.03,
     "Shaft Diameter": 0.1, "Shaft Length": 0.1, "Pose Style": "None", "Offset": {"X": 0, "Y": 0, "Z": 0.02},
     "Pose Color": "255; 85; 255", "Topic": {**qos, "Value": "/pepper/clean_plan"}, "Value": True},
]
displays += [d for d in extra if d["Name"] not in names]
out = os.path.join(PKG, "rviz", "sam_cleaning.rviz")
with open(out, "w") as f:
    f.write("# Generado por tools/make_rviz_cleaning.py: sam.rviz + capas de la limpieza\n")
    yaml.safe_dump(cfg, f, sort_keys=False, allow_unicode=True)
print(out, len(displays), "capas")
