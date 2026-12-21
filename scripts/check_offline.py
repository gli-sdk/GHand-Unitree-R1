"""Run from a Git checkout with Python 3.10+, PyYAML and Bash."""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
files = set(subprocess.check_output(
    ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"]
).decode().split("\0")) - {""}


def check_path(path, source):
    name = path.resolve().relative_to(ROOT).as_posix()
    if name not in files and not any(f.startswith(name + "/") for f in files):
        raise ValueError(f"{source}: missing or ignored path {name}")


for name in sorted(files):
    path = Path(name)
    if not path.is_file():
        raise FileNotFoundError(name)
    if path.suffix not in {".py", ".sh", ".yaml", ".json", ".md", ".urdf", ".xml", ".mjcf"}:
        continue
    text = path.read_text(encoding="utf-8")
    if re.search(r"/home/[\w.-]+/", text):
        raise ValueError(f"{name}: personal home directory")
    if path.suffix == ".py":
        compile(text, name, "exec")
    elif path.suffix == ".sh":
        subprocess.run([shutil.which("bash") or "bash", "-n", name], check=True)
    elif path.suffix == ".yaml":
        yaml.safe_load(text)
    elif path.suffix == ".json":
        json.loads(text)
    elif path.suffix == ".md":
        for link in re.findall(r"\]\(([^)]+)\)", text):
            target = link.split("#")[0]
            if target and ":" not in target:
                check_path(path.parent / target, name)
    else:
        root = ET.fromstring(text)
        compiler = root.find("compiler")
        directory = compiler.get("meshdir", "") if compiler is not None else ""
        for mesh in root.iter("mesh"):
            filename = mesh.get("filename") or mesh.get("file")
            if filename:
                check_path(path.parent / directory / filename, name)

print("Offline checks passed.")
