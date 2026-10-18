#!/usr/bin/env python3
"""Add the Bend full-lap menu entry, preserving the working launcher."""
from datetime import datetime, timezone
from pathlib import Path
import re
import subprocess
import sys

MARKER = "# Bend full-lap option v1"


def patch(text):
    if MARKER in text:
        return text
    def once(old, new):
        nonlocal text
        if text.count(old) != 1:
            raise ValueError(f"Launcher differs from the expected version: {old!r}. Nothing changed.")
        text = text.replace(old, new, 1)

    once("        route)\n", '''        lap)
            setup_ros
            cd "$WORKSPACE"
            exec /usr/bin/python3 scripts/px4_bend_lap.py \\
                --ros-args -p use_sim_time:=true
            ;;
        route)
''')
    once("printf '  0. Exit\\n\\n'", "printf '  3. Bend complete clockwise lap (automatic flight)\\n'\nprintf '  0. Exit\\n\\n'")
    anchor = 'case "$choice" in\n'
    start = text.index(anchor) + len(anchor)
    end = text.index("\nesac", start)
    choices = text[start:end]
    if len(re.findall(r"(?m)^\s*2\)", choices)) != 1:
        raise ValueError("Cannot identify scenario 2. Nothing changed.")
    text = text[:start] + re.sub(r"(?m)^(\s*)2\)", r"\g<1>2|3)", choices) + text[end:]
    end = text.index("\nesac", start) + len("\nesac")
    addition = '''

# Bend full-lap option v1
route_worker=route
if [[ "$choice" == 3 ]]; then
    route_worker=lap
    for file in "$WORKSPACE/scripts/px4_bend_lap.py" \\
        "$WORKSPACE/scripts/bend_lap_geometry.py" \\
        "$WORKSPACE/simulation/routes/bend_lap_path_raw.csv" \\
        "$WORKSPACE/simulation/routes/bend_lap_surface_summary.json"; do
        [[ -f "$file" ]] || { printf 'Missing file: %s\\n' "$file" >&2; exit 1; }
    done
fi'''
    text = text[:end] + addition + text[end:]
    condition = 'if [[ "$choice" == 2 ]]; then'
    if text.count(condition) not in (1, 2):
        raise ValueError("Cannot identify automatic-flight window selection. Nothing changed.")
    text = text.replace(condition, 'if [[ "$choice" == 2 || "$choice" == 3 ]]; then')
    once('bash "$SCRIPT" --worker route', 'bash "$SCRIPT" --worker "$route_worker"')
    return text


def main():
    launcher = Path(__file__).resolve().parents[1]/"run_px4_scenarios.sh"
    original = launcher.read_text(encoding="utf-8-sig")
    updated = patch(original)
    if updated == original:
        print("Full-lap option is already installed.")
        return
    subprocess.run(["bash", "-n"], input=updated, text=True, check=True)
    suffix = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = launcher.with_name(launcher.name+".before_bend_lap_"+suffix)
    with backup.open("x", encoding="utf-8", newline="\n") as f:
        f.write(original)
    with launcher.open("w", encoding="utf-8", newline="\n") as f:
        f.write(updated)
    print(f"Added scenario 3. Backup: {backup}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
