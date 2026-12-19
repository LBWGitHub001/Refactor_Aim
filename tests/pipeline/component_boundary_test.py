"""检查驱动依赖方向和 TacT 组件的目录约定。"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "Driver"
VENDORS = (DRIVER / "serial_bus/serialPro", DRIVER / "hikCamera/hikrobot/include")


def check_drivers():
    """驱动可以自行管理线程和协议，但不得反向依赖框架或业务组件。"""
    forbidden = re.compile(
        r"\btact\s*::|\bCREATE_GLOBAL_BUS\b|"
        r'^\s*#\s*include\s*[<"](?:\.\./)*(?:library/TacT|tact|apps|modules|devices|shared)/',
        re.MULTILINE,
    )
    for path in DRIVER.rglob("*"):
        if any(vendor in path.parents for vendor in VENDORS):
            continue
        if (
            path.suffix not in {".cpp", ".cc", ".h", ".hpp", ".cxx", ".hh"}
            and path.name != "CMakeLists.txt"
        ):
            continue
        match = forbidden.search(path.read_text(encoding="utf-8"))
        if match:
            raise AssertionError(f"{path} 引入上层依赖 {match.group()}")


def check_modules():
    """每个模块和过程都应有对应的 TacT 基类。"""
    for module in (ROOT / "modules").iterdir():
        if module.name == "CMakeLists.txt":
            continue
        assert module.is_dir(), module
        files = {p.name for p in module.iterdir() if p.is_file()}
        assert files == {f"{module.name}.h", f"{module.name}.cpp"}, module
        declaration = (module / f"{module.name}.h").read_text(encoding="utf-8")
        assert (
            len(re.findall(r":\s*(?:public\s+)?tact::Module\s*<", declaration)) == 1
        ), module
        processes = [p for p in module.iterdir() if p.is_dir()]
        assert processes, module
        for process in processes:
            source = (process / "process.hpp").read_text(encoding="utf-8")
            assert re.search(r":\s*(?:public\s+)?tact::Process\s*<", source), process


if __name__ == "__main__":
    check_drivers()
    check_modules()
