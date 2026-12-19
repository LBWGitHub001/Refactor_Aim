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
assert any(node["name"].startswith("modules::CameraDevice<") for node in nodes.values())
assert all("Exiter" not in node["name"] for node in nodes.values())
for node in nodes.values():
    if node["layer"] in {"Initial", "Device", "Module", "Process"}:
        assert node["name"].startswith("modules::"), node["name"]
# 检测的两个过程必须同属检测模块，跟踪模块不接收模型张量。
kind = "Buff" if app == "auto_buff_debug_mpc" else "Armor"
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
if app in {"auto_aim_debug_mpc", "waggle"}:
    processes = {
        node["name"].split("<")[0]
        for node in nodes.values()
        if node["layer"] == "Process"
    }
    assert processes == {
        "modules::ArmorYOLOProcess",
        "modules::ArmorPostProcess",
        "modules::SelectProcess",
        "modules::TrackingProcess",
        "modules::MpcPlanProcess",
        "modules::SendProcess",
    }, processes

topics = []
for link in root["links"]:
    if link["kind"] == "port":
        topics.append(link["topic"])
        for endpoint, direction in [("from", "out"), ("to", "in")]:
            ports = nodes[link[endpoint]]["ports"]
            assert any(
                p["topic"] == link["topic"] and p["dir"] == direction for p in ports
            )

# 所有应用都必须通过同一 UART 模块写应用级状态，跟踪和规划只读 GSM。
(uart,) = [n for n in nodes.values() if n["name"].startswith("modules::UartModule<")]
assert any(n["name"].startswith("modules::SendProcess<") for n in uart["children"])
buses = {link["topic"]: link for link in root["links"] if link["kind"] == "bus"}
# 运行入口无需逐个传配置。所有参数消费者都与同一个参数服务器连接。
(server,) = [
    n for n in root["children"] if n["name"].startswith("modules::ParamsInitial<")
]
params = ["CameraParams", "UartParams"]
if kind == "Buff":
    params.extend(["BuffParams", "Calibration", "BuffModel"])
else:
    params.extend(["DetectParams", "TrackParams"])
    if app != "sentry_multithread":
        params.append("TargetParams")
    if app in {"mt_auto_aim_debug", "sentry_multithread"}:
        params.append("AimParams")
    else:
        params.append("PlannerParams")
    if app == "sentry_multithread":
        params.append("SentryParams")
for name in params:
    bus = buses[f"modules::{name}Topic"]
    assert server["id"] in bus["clients"] and len(bus["clients"]) >= 2, (app, name)

for state in ("GimbalState", "ChassisState", "ReferenceState"):
    bus = buses[f"modules::{state}Topic"]
    assert bus["host"] == root["id"] and uart["id"] in bus["clients"]
    if state == "GimbalState" or app == "waggle":
        assert len(bus["clients"]) > 1, (app, state)

expected = ["modules::CamToDet", "modules::PlanToUart"]
if app == "mt_auto_aim_debug":
    expected.extend(["modules::async_aim::Submitted", "modules::DetToTarget"])
elif app == "auto_buff_debug_mpc":
    expected.append("modules::BuffToTrack")
else:
    expected.append("modules::DetToTarget")
    if app in {"mpc_debug", "waggle", "auto_aim_debug_mpc"}:
        expected.append("modules::TargetToTrack")
        siblings = {n["name"].split("<")[0]: n for n in root["children"]}
        target = siblings["modules::TargetModule"]
        tracker = siblings[
            "modules::TrackerModule" if app == "mpc_debug" else "modules::MpcTracking"
        ]
        selectors = [
            n for n in nodes.values() if n["name"].startswith("modules::SelectProcess<")
        ]
        assert len(selectors) == 1 and selectors[0] in target["children"]
        assert selectors[0] not in list(descendants(tracker))
    if app == "mpc_debug":
        expected.extend(["modules::TrackToPlan", "modules::PlanToDraw"])
    elif app in ("waggle", "auto_aim_debug_mpc"):
        expected.extend(["modules::TrackingOutput", "modules::ProjectionOutput"])
assert sorted(topics) == sorted(expected), topics
