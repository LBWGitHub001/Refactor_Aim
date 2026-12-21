"""检查驱动依赖方向和 TacT 组件的目录约定。"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "Driver"
VENDORS = (DRIVER / "serial_bus/serialPro", DRIVER / "hikCamera/hikrobot/include")
SOURCE_SUFFIXES = {".cpp", ".cc", ".c", ".h", ".hpp", ".cxx", ".hh"}


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def check_drivers():
    """驱动可以自行管理线程和协议，但不得反向依赖框架或业务组件。"""
    forbidden = re.compile(
        r"\btact\s*::|\bCREATE_GLOBAL_BUS\b|\bInitBus\b|"
        r'^\s*#\s*include\s*[<"](?:\.\./)*(?:library/TacT|tact|apps|modules|devices|methods)/',
        re.MULTILINE,
    )
    for path in DRIVER.rglob("*"):
        if any(vendor in path.parents for vendor in VENDORS):
            continue
        if path.suffix not in SOURCE_SUFFIXES and path.name != "CMakeLists.txt":
            continue
        match = forbidden.search(_read(path))
        if match:
            raise AssertionError(f"{path} 引入上层依赖 {match.group()}")


def check_methods():
    """Methods 只放算法，不得出现 TacT、Topic 管线或反向依赖 Modules。"""
    forbidden = re.compile(
        r"\btact\s*::|\bCREATE_GLOBAL_BUS\b|\bInitBus\b|"
        r'^\s*#\s*include\s*[<"](?:\.\./)*(?:modules/|library/TacT|tact/)',
        re.MULTILINE,
    )
    methods = ROOT / "methods"
    for path in methods.rglob("*"):
        if path.suffix not in SOURCE_SUFFIXES:
            continue
        match = forbidden.search(_read(path))
        if match:
            raise AssertionError(f"{path} 引入 TacT 或 Modules {match.group()}")


def check_applications():
    """Application 只装配 Modules / Device / Initial，不直接调用 Methods。"""
    forbidden = re.compile(r'^\s*#\s*include\s*["<].*methods/', re.MULTILINE)
    for path in (ROOT / "apps").glob("*/application.hpp"):
        match = forbidden.search(_read(path))
        if match:
            raise AssertionError(f"{path} 直接包含 Methods {match.group()}")


def check_modules():
    """每个 TacT 模块目录都有与目录同名的 Module 声明，并至少挂一个 Process。"""
    for module in sorted((ROOT / "modules").iterdir()):
        if module.name == "CMakeLists.txt" or module.suffix in SOURCE_SUFFIXES:
            continue
        if not module.is_dir():
            continue
        header = module / f"{module.name}.h"
        if not header.exists():
            continue
        source = module / f"{module.name}.cpp"
        assert source.exists(), module
        declaration = header.read_text(encoding="utf-8")
        assert (
            len(re.findall(r":\s*(?:public\s+)?tact::Module\s*<", declaration)) == 1
        ), module
        processes = [p for p in module.iterdir() if p.is_dir()]
        assert processes, module
        for process in processes:
            source_hpp = process / "process.hpp"
            assert source_hpp.exists(), process
            text = source_hpp.read_text(encoding="utf-8")
            assert re.search(r":\s*(?:public\s+)?tact::Process\s*<", text), process


if __name__ == "__main__":
    check_drivers()
    check_methods()
    check_applications()
    check_modules()
