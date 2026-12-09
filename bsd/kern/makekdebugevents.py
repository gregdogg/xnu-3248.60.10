#!/usr/bin/env python3
#
# Generate bsd/sys/kdebugevents.h from bsd/kern/trace.codes.
#
# kdebug.c looks events up with binary_search(), so the table must be sorted
# by id with no duplicates.  It also stores pointers to entries in the
# non-const last_hit[] cache, so the table itself is not const.
#
import re
import sys


def c_string(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"') + '"'


def main(argv):
    if len(argv) != 2:
        sys.stderr.write("usage: %s trace.codes\n" % argv[0])
        return 1

    pat = re.compile(r"^\s*0x([0-9a-fA-F]+)\s+(\S+)")
    events = {}
    with open(argv[1], "r", errors="replace") as f:
        for line in f:
            m = pat.match(line)
            if m:
                code = int(m.group(1), 16)
                # First definition wins, matching the original generator.
                events.setdefault(code, m.group(2))

    out = ["typedef struct {",
           "\tuint32_t\tid;",
           "\tconst char\t*name;",
           "} kd_event_t;",
           "",
           "kd_event_t kd_events[] = {"]
    for code in sorted(events):
        out.append("\t{ 0x%x, %s }," % (code, c_string(events[code])))
    out.append("};")
    sys.stdout.write("\n".join(out) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
