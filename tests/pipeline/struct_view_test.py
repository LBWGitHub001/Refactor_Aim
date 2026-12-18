"""检查每个应用的独立装配根和实际导出的端口连线。"""

import json
from pathlib import Path
import sys


def descendants(node):
    yield node
    for child in node["children"]:
        yield from descendants(child)


path = Path(sys.argv[1])
app = path.stem
root = json.loads(path.read_text(encoding="utf-8"))
assert root["name"] == f"{app}::Application"
nodes = {node["id"]: node for node in descendants(root)}
assert any(node["layer"] == "Process" for node in nodes.values())
assert any(node["name"].startswith("modules::CameraDevice<") for node in nodes.values())
for node in nodes.values():
    if node["layer"] in {"Initial", "Device", "Module", "Process"}:
        assert node["name"].startswith("modules::"), node["name"]
if app in {"auto_aim_debug_mpc", "waggle"}:
    processes = {node["name"].split("<")[0] for node in nodes.values()
                 if node["layer"] == "Process"}
    assert processes == {"modules::DetectProcess", "modules::TrackingProcess",
                         "modules::MpcPlanProcess"}, processes

topics = []
for link in root["links"]:
    if link["kind"] == "port":
        topics.append(link["topic"])
        for endpoint, direction in [("from", "out"), ("to", "in")]:
            ports = nodes[link[endpoint]]["ports"]
            assert any(p["topic"] == link["topic"] and p["dir"] == direction for p in ports)

expected = ["modules::CamToDet"]
if app == "mt_auto_aim_debug":
    expected.append("modules::async_aim::Submitted")
elif app != "auto_buff_debug_mpc":
    expected.append("modules::DetToTrack")
    if app == "mpc_debug":
        expected.extend(["modules::TrackToPlan", "modules::PlanToDraw", "modules::PlanToUart"])
    elif app in ("waggle", "auto_aim_debug_mpc"):
        expected.extend(["modules::TrackingOutput", "modules::ProjectionOutput"])
assert sorted(topics) == sorted(expected), topics
