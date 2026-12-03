"""Árbol de navegación de Nav2 (bt_navigator) en vivo.

Se lee el mismo XML que usa bt_navigator (BehaviorTree.CPP 4) y se pinta cada nodo con los cambios de estado que
publica en /behavior_tree_log (nav2_msgs/BehaviorTreeLog: node_name, previous/current_status). El nombre de un nodo
en el log es su atributo `name` o, si no tiene, el ID de la clase (BT.CPP).
"""
import itertools
import xml.etree.ElementTree as ET

DEFAULT_XML = {
    "navigate_to_pose": "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml",
    "navigate_through_poses":
        "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml",
}
SEQ = {"Sequence", "PipelineSequence", "ReactiveSequence", "SequenceWithMemory", "SequenceStar"}
FB = {"Fallback", "ReactiveFallback", "RoundRobin"}
DEC = {"RateController", "DistanceController", "SpeedController", "GoalUpdater", "PathLongerOnApproach",
       "Inverter", "KeepRunningUntilFailure", "Repeat", "Timeout", "SingleTrigger", "GoalUpdatedController"}
CONTROL = SEQ | FB | {"RecoveryNode", "Parallel"}
SELECTORS = {"ControllerSelector", "PlannerSelector", "SmootherSelector", "GoalCheckerSelector", "ProgressCheckerSelector"}
CONDITIONS = {"GoalUpdated", "GlobalUpdatedGoal", "GoalReached", "IsStuck", "TransformAvailable", "InitialPoseReceived",
              "IsBatteryLow", "IsBatteryCharging", "TimeExpired", "DistanceTraveled", "IsPathValid", "PathExpiringTimer",
              "AreErrorCodesPresent", "WouldAControllerRecoveryHelp", "WouldAPlannerRecoveryHelp",
              "WouldASmootherRecoveryHelp", "WouldARouteRecoveryHelp", "ArePosesNear", "IsGoalNearby"}
_ids = itertools.count()


def kind(tag):
    """Categoría como en los diagramas de la guía de Nav2: control (verde), decorador (naranja), acción (azul),
    condición (gris; GoalUpdated amarillo) y selector (gris)."""
    if tag in CONTROL:
        return "control"
    if tag in DEC:
        return "decorator"
    if tag in SELECTORS:
        return "selector"
    if tag in CONDITIONS or tag.startswith(("Would", "Is", "Are")):
        return "condition"
    return "action"


def _ty(tag, name):
    if tag in SEQ:
        return "seq"
    if tag in FB:
        return "fb"
    if tag == "RecoveryNode":
        return "retry"
    if tag in DEC:
        return "dec"
    if tag.startswith(("Would", "Is", "Goal", "Are", "Initial", "Transform", "DistanceTraveled", "Time", "Path")) \
            and tag not in ("GoalUpdater",):
        return "cond"
    return "act"


def load(path: str, which: str):
    """→ (árbol para el panel, índice nombre→[ids], nombre de la raíz) o (None, {}, None) si no se puede leer.
    El índice tiene by_name (nombre→[ids]) y order (preorden, para resolver nombres repetidos con el uid del log)."""
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return None, {}, None
    main = root.get("main_tree_to_execute")
    bts = {bt.get("ID"): bt for bt in root.iter("BehaviorTree")}
    bt = bts.get(main) or next(iter(bts.values()), None)
    if bt is None or not len(bt):
        return None, {}, None
    index, order = {}, []          # order = nodos en preorden (así numera BT.CPP los uid)

    def conv(el):
        tag = el.tag
        if tag == "SubTree" and el.get("ID") in bts:                 # se despliega el sub-árbol
            n = {"id": f"nv{next(_ids)}", "label": el.get("ID"), "ty": "sub", "ref": None, "kids": []}
            order.append((el.get("ID"), n["id"]))
            n["kids"] = [conv(k) for k in bts[el.get("ID")]]
            return n
        name = el.get("name") or tag
        ports = {k: v for k, v in el.attrib.items() if not k.startswith("_")}
        n = {"id": f"nv{next(_ids)}", "label": name, "ty": _ty(tag, name), "ref": None, "kids": [],
             "cls": tag, "name": el.get("name") or "", "ports": ports, "kind": kind(tag)}
        index.setdefault(name, []).append(n["id"])
        order.append((name, n["id"]))
        n["kids"] = [conv(k) for k in el]
        return n

    tree = conv(bt[0])
    if tree["cls"] == "RecoveryNode" and len(tree["kids"]) == 2:      # como la guía: los 2 subárboles
        tree["kids"][0]["group"], tree["kids"][1]["group"] = "nav", "rec"
    tree = {"id": f"nv{next(_ids)}", "label": "NavigateToPose" if which == "navigate_to_pose" else "NavigateThroughPoses",
            "ty": "sub", "ref": None, "kids": [tree], "cls": bt.get("ID") or "MainTree", "name": "", "ports": {},
            "kind": "main"}
    return tree, {"by_name": index, "order": order}, bt[0].get("name") or bt[0].tag
