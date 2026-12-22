"""Write the takeover run into docs/takeover.html (interactive) and docs/takeover.svg (README).

    python examples/takeover_export.py

Both show the waveforms and results of examples/takeover.py. Nothing is drawn by hand.
"""

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from examples.takeover import STORY, Board, run

BLUE, ORANGE, INK, MUTED, LINE, EMPTY = "#257de0", "#f47230", "#191919", "#666666", "#dcdcdc", "#efefef"


def collect():
    board, known = Board(), []

    def follow(chip):
        rank = chip.affine.status >> 28
        known.append([len(chip.host_rx_fifo), rank])

    run(board, STORY, each_slot=follow)
    size = board.safety.SLOT * board.safety.bit
    slots = []
    for i, (request, got) in enumerate(board.safety.log):
        wave, last = [], None
        for t, now in enumerate(board.trace[i * size:(i + 1) * size]):
            if now != last:
                wave.append([t, *now])
                last = now
        slots.append({"q": request, "a": got, "want": board.safety.answer(request),
                      "phase": known[i][0], "rank": known[i][1], "wave": wave})
    alone = Board()
    run(alone, STORY, with_chip=False)
    return {"bit": board.safety.bit, "heard": board.heard, "resetAlone": len(alone.safety.log),
            "slots": slots, "verdict": board.verdict()}


def svg(data):
    """Static summary: the wires around the removal, then the 64 answers."""
    out, heard, bit = [], data["heard"], data["bit"]

    def text(x, y, body, size=13, fill=INK, weight=400, anchor="start", mono=False):
        family = "ui-monospace,Consolas,monospace" if mono else "system-ui,Segoe UI,sans-serif"
        out.append(f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" fill="{fill}" '
                   f'font-weight="{weight}" text-anchor="{anchor}">{body}</text>')

    text(32, 40, "Camaleón learns a part from its wires, then replaces it", 21, weight=600)
    text(32, 63, "A safety chip asks, the microcontroller answers. When it is pulled out, "
                 "Camaleón answers instead, with no host.", 13.5, MUTED)
    # Waveforms: the first 26 bit times of six consecutive slots.
    left, width, shown = 112, 136, 26 * bit
    text(32, 137, "Request", 13)
    text(32, 191, "Answer", 13)
    for k, i in enumerate(range(heard - 2, heard + 4)):
        slot, x0 = data["slots"][i], left + k * (width + 4)
        who = "Original" if i < heard else "No answer" if slot["a"] is None else "Camaleón"
        text(x0 + width / 2, 101, who, 13, weight=600, anchor="middle")
        points = [e for e in slot["wave"] if e[0] < shown] + [[shown, *slot["wave"][-1][1:]]]
        for lane, top, color in ((1, 122, MUTED), (2, 176, BLUE if i < heard else ORANGE)):
            if lane == 2 and slot["a"] is None:
                color = "#b0b0b0"
            path, level = "", None
            for e in points:
                x, y = x0 + e[0] / shown * width, top + (0 if e[lane] else 20)
                path += f"M{x:.1f} {y}" if level is None else f"H{x:.1f}V{y}"
                level = y
            out.append(f'<path d="{path}" fill="none" stroke="{color}" stroke-width="2"/>')
        text(x0 + 27, 160, f'{slot["q"]:02X}', 12, MUTED, anchor="middle", mono=True)
        if slot["a"] is not None:
            text(x0 + 92, 214, f'{slot["a"]:02X}', 12, anchor="middle", mono=True)
    cut = left + 2 * (width + 4) - 2
    out.append(f'<path d="M{cut} 84V222" stroke="{MUTED}" stroke-width="1.5" stroke-dasharray="6 4"/>')
    text(cut, 238, "microcontroller removed", 12.5, MUTED, anchor="middle")
    # The answer table, coloured by whether the chip had heard each request.
    known = {s["q"] for s in data["slots"][:heard]}
    text(32, 284, "All 64 answers Camaleón gave after the removal", 15, weight=600)
    for q in range(16):
        text(130 + q * 37, 309, f"{q:X}", 12, MUTED, anchor="middle", mono=True)
        for row in range(4):
            request = (3 - row) << 4 | q
            answer = next(s["a"] for s in data["slots"][heard:] if s["q"] == request and s["a"] is not None)
            new = request not in known
            x, y = 113 + q * 37, 317 + row * 29
            out.append(f'<rect x="{x}" y="{y}" width="35" height="27" rx="3" fill="{ORANGE if new else EMPTY}"/>')
            text(x + 17.5, y + 18, f"{answer:02X}", 12.5, INK, anchor="middle", mono=True)
    for row in range(4):
        text(32, 335 + row * 29, f"Answer {3 - row}", 12.5, MUTED)
    text(32, 309, "Question", 12.5, MUTED)
    v = data["verdict"]
    for y, fill, a, b in ((335, ORANGE, f'{v["never_heard"]} never heard', "worked out from the rule"),
                          (383, EMPTY, f'{v["distinct"] - v["never_heard"]} heard before', "while the original answered")):
        out.append(f'<rect x="738" y="{y - 12}" width="15" height="15" rx="3" fill="{fill}"/>')
        text(761, y, a, 14, weight=600)
        text(761, y + 18, b, 12.5, MUTED)
    text(32, 463, f'{v["right"]} right, {v["wrong"]} wrong, {v["missed"]} unanswered at the removal. '
                  "Checked against the Q&amp;A watchdog table in the TI TPS6593-Q1 datasheet.", 13)
    text(32, 482, "Simulation of the chip. The link is simplified to 8N1 frames; the real part uses SPI or I²C.",
         12.5, MUTED)
    label = f'{v["right"]} right answers, {v["never_heard"]} of them never heard, after two unanswered requests'
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 980 504" role="img" aria-label="{label}">'
            f'<rect width="980" height="504" rx="8" fill="#ffffff" stroke="{LINE}"/>{"".join(out)}</svg>\n')


def main():
    data = collect()
    (ROOT / "docs" / "takeover.svg").write_text(svg(data), encoding="utf-8", newline="\n")
    page = ROOT / "docs" / "takeover.html"
    html, count = re.subn(r'(<script id="run" type="application/json">).*?(</script>)',
                          lambda m: m[1] + json.dumps(data, separators=(",", ":")) + m[2],
                          page.read_text(encoding="utf-8"), flags=re.S)
    assert count == 1
    page.write_text(html, encoding="utf-8", newline="\n")
    print("docs/takeover.svg and docs/takeover.html updated", data["verdict"])


if __name__ == "__main__":
    main()
