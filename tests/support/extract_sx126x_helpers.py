"""Compile the actual driver helpers without a Zephyr/kernel substitute."""
import re
import sys
from pathlib import Path


HELTEC = ("sx126x_zc_retention_debug_check", "sx126x_zc_apply_heltec_rx_patch",
           "sx126x_zc_install_retention_list")


def extract(source, names=HELTEC):
    functions = []
    for name in names:
        start = re.search(r"^static (?:inline )?(?:void|int|bool|uint32_t) " + name + r"\(",
                          source, re.M)
        if start is None:
            raise ValueError("Driver helper missing: " + name)
        opening = source.index("{", start.start())
        depth = 0
        for end in range(opening, len(source)):
            depth += (source[end] == "{") - (source[end] == "}")
            if depth == 0:
                functions.append(source[start.start():end + 1])
                break
        else:
            raise ValueError("Incomplete driver helper: " + name)
    return "\n\n".join(functions) + "\n"


if __name__ == "__main__":
    names = tuple(sys.argv[3:]) or HELTEC
    Path(sys.argv[2]).write_text(extract(Path(sys.argv[1]).read_text(), names),
                                 encoding="utf-8")
