# Written by chip: lets the model of the whole chip run on random inputs and
# writes down what the outputs have to be. The test bench next to this file
# gives the same inputs to the design.
import json
import sys
import traceback

plan = json.load(open(sys.argv[1], encoding="utf-8"))
ins, outs, rounds, cycles = plan["inputs"], plan["outputs"], plan["rounds"], plan["cycles"]
# Rounds that once showed a difference are always tried again.
seeds = list(range(1, rounds + 1)) + plan.get("again", [])
if len(sys.argv) > 2:
    seeds = list(range(int(sys.argv[2]), int(sys.argv[2]) + int(sys.argv[3])))


def bad(text):
    print("FAIL model: " + text)
    sys.exit(1)


try:
    from model import Model, inputs
except Exception as e:
    bad(f"sw/model.py cannot be used: {type(e).__name__}: {e}")

rows, judged = [], {n: 0 for n, _ in outs}
for seed in seeds:
    try:
        m = Model()
        m.reset()
        drive = list(inputs(seed, cycles))[:cycles]
    except Exception:
        bad("it stops with an error at the start of round %d:\n%s" % (seed, traceback.format_exc(limit=-3)))
    if not drive:
        bad(f"inputs({seed}, {cycles}) gives nothing")
    for at, given in enumerate(drive):
        unknown = set(given) - {n for n, _ in ins}
        if unknown:
            bad(f"inputs() sets {', '.join(sorted(unknown))}, which are no inputs of the design. They are {', '.join(n for n, _ in ins)}")
        given = {n: int(given.get(n, 0)) & ((1 << w) - 1) for n, w in ins}
        try:
            said = m.step(dict(given))
        except Exception:
            bad("step() stops with an error in round %d, cycle %d, with %s:\n%s" % (seed, at, given, traceback.format_exc(limit=-3)))
        word = 1 if at == 0 else 0
        for n, w in ins:
            word = word << w | given[n]
        for n, w in outs:
            if n not in said:
                bad(f"step() says nothing about the output {n}. Give None where the specification leaves it open")
            v = said[n]
            if v is not None and not 0 <= int(v) < 1 << w:
                bad(f"step() gives {v} for {n}, which has {w} bits")
            judged[n] += v is not None
            word = word << w | (0 if v is None else int(v))
            word = word << w | (0 if v is None else (1 << w) - 1)
        rows.append(word)
digits = (1 + sum(w for _, w in ins) + 2 * sum(w for _, w in outs) + 3) // 4
rows += [0] * (len(seeds) * cycles - len(rows))
with open("drive.hex", "w", newline="\n") as f:
    f.writelines(f"{r:0{digits}x}\n" for r in rows)
never = [n for n, k in judged.items() if k == 0]
if never and len(sys.argv) < 3:
    bad(f"it never says what {', '.join(never)} should be, so nothing about that is compared")
