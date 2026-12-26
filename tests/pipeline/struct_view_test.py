"""检查每个应用的独立装配根和实际导出的端口连线。"""

import json
import sys
from pathlib import Path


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
assert any(node["name"].startswith("modules::CameraDevice") for node in nodes.values())
assert all("Exiter" not in node["name"] for node in nodes.values())
for node in nodes.values():
    if node["layer"] in {"Initial", "Device", "Module", "Process"}:
        assert node["name"].startswith("modules::") or node["name"].startswith(
            "tact::Parameter"
        ), node["name"]
# 检测的两个过程必须同属检测模块，跟踪模块不接收模型张量。
kind = "Buff" if app == "auto_buff" else "Armor"
(detector,) = [
    n
    for n in root["children"]
    if n["name"].split("<")[0].endswith("::" + kind + "Detector")
]
assert detector["layer"] == "Module"
assert [
    n["name"].split("<")[0].split("::")[-1]
    for n in detector["children"]
    if n["layer"] == "Process"
] == [kind + "YOLOProcess", kind + "PostProcess"]
if app in {"auto_aim", "waggle"}:
    processes = {
        node["name"].split("<")[0]
        for node in nodes.values()
        if node["layer"] == "Process"
    }
    expected_processes = {
        "modules::ArmorYOLOProcess",
        "modules::ArmorPostProcess",
        "modules::SelectProcess",
        "modules::ArmorTrackingProcess",
        "modules::PlanProcess",
        "modules::SendProcess",
    }
    if app == "auto_aim":
        expected_processes.add("modules::RenderProcess")
    assert processes == expected_processes, processes

topics = []
for link in root["links"]:
    if link["kind"] == "port":
        topics.append(link["topic"])
        for endpoint, direction in [("from", "out"), ("to", "in")]:
            ports = nodes[link[endpoint]]["ports"]
            assert any(
                p["topic"] == link["topic"] and p["dir"] == direction for p in ports
            )

# 串口收写应用级状态，串口发只等 AimCommand。跟踪和规划只读 GSM。
(uart_rx,) = [n for n in nodes.values() if n["name"].startswith("modules::UartRxDevice")]
(uart_tx,) = [n for n in nodes.values() if n["name"].startswith("modules::UartTxModule")]
assert any(n["name"].startswith("modules::SendProcess") for n in uart_tx["children"])
buses = {link["topic"]: link for link in root["links"] if link["kind"] == "bus"}
# YAML 只在启动时建一张键值表。Parameter 发布并在运行期改值。
(server,) = [
    n
    for n in root["children"]
    if n.get("role") == "Parameter" or n["name"].startswith("modules::Parameters")
]
bus = buses['tact::Topic<"ParamTopic">']
assert server["id"] in bus["clients"], app
assert len(bus["clients"]) >= 3, (app, bus["clients"])

for name in ("GimbalPose", "ChassisState", "RefereeState"):
    bus = buses[f'tact::Topic<"{name}">']
    assert bus["host"] == root["id"] and uart_rx["id"] in bus["clients"]
    if name == "GimbalPose" or app == "waggle":
        assert len(bus["clients"]) > 1, (app, name)

expected = ['tact::Topic<"RawImage">', 'tact::Topic<"AimCommand">']
if app == "auto_buff":
    expected.append('tact::Topic<"BuffObservations">')
else:
    expected.append('tact::Topic<"ArmorObservations">')
    if app in {"auto_aim", "waggle"}:
        siblings = {n["name"].split("<")[0]: n for n in root["children"]}
        assert "modules::TargetModule" not in siblings
        tracker = siblings["modules::ArmorTracker"]
        selectors = [
            n for n in nodes.values() if n["name"].startswith("modules::SelectProcess")
        ]
        assert len(selectors) == 1 and selectors[0] in tracker["children"]
        expected.append('tact::Topic<"TrackedTarget">')
        if app == "auto_aim":
            debug_viz = siblings["modules::DebugVizModule"]
            assert debug_viz["ports"] == [], debug_viz["ports"]
            (render,) = [
                n for n in debug_viz["children"] if n["name"].startswith("modules::RenderProcess")
            ]
            (tracker_node,) = [
                n for n in root["children"] if n["name"].startswith("modules::ArmorTracker")
            ]
            (planner_node,) = [
                n for n in root["children"] if n["name"].startswith("modules::PlannerModule")
            ]
            (cam_node,) = [
                n for n in root["children"] if n["name"].startswith("modules::CameraDevice")
            ]
            for topic, writer in (
                ('tact::Topic<"ImageFrame">', cam_node),
                ('tact::Topic<"TrackViz">', tracker_node),
                ('tact::Topic<"PlanViz">', planner_node),
            ):
                assert topic in buses, (app, topic, buses.keys())
                assert render["id"] in buses[topic]["clients"], (app, topic, buses[topic]["clients"])
                assert writer["id"] in buses[topic]["clients"], (app, topic, buses[topic]["clients"])
assert sorted(topics) == sorted(expected), topics
