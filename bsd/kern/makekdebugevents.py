#!/usr/bin/env python3
import re, sys
if len(sys.argv) != 2:
    sys.exit(1)
pat = re.compile(r"0x([0-9a-fA-F]+)\s+([^\s]*)")
print("static const kd_event_t kd_events[] = {")
with open(sys.argv[1], "r", errors="replace") as f:
    for line in f:
        m = pat.match(line)
        if m:
            print(f"    {{ 0x{m.group(1)}, \"{m.group(2)}\" }},")
print("};")
