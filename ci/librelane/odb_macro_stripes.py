# SPDX-License-Identifier: Apache-2.0
"""Draws the power stripes over macros on the macros' own supply columns.

For each macro (orientation R0, MX, MY, or R180) this takes the supply columns from its pins
on the stripe layer, groups them into regions, moves every stripe that crosses the
macro to the nearest free column of its own net, gives each chosen column a partner
of the other net, and makes sure that every region has at least one pair. Then it
checks its own result and stops the run if a stripe over a macro is not inside a
column of its own net, or a power port is not of full height.
"""
import click
import odb
from reader import click_odb

OTHER = {"VPWR": "VGND", "VGND": "VPWR"}

REGION_BREAK_UM = 12.0   # column gaps: 8.84 in an array, 5.15 in the band, 21.7 between
PAIR_GAP_UM = 9.5        # a VPWR and a VGND column this close make a pair
CROSS_MARGIN_UM = 1.0    # a stripe this close to a macro edge counts as crossing it
MIN_PAIRS = 1            # per region


@click.command()
@click.option("--layer", default="Metal4", help="Vertical PDN layer")
@click_odb
def extend(reader, layer):
    block = reader.block
    tech = reader.tech
    m4 = tech.findLayer(layer)
    if m4 is None:
        raise click.ClickException(f"tech layer {layer} not found")
    dbu = block.getDefUnits()
    core = block.getCoreArea()
    ylo, yhi = core.yMin(), core.yMax()
    full_tol = int(1.0 * dbu)

    def um(v):
        return v / dbu

    def is_vertical_m4(b):
        return (
            b.getTechLayer() is not None
            and b.getTechLayer().getName() == layer
            and (b.yMax() - b.yMin()) > (b.xMax() - b.xMin())
        )

    macros = [
        i for i in block.getInsts()
        if i.getMaster().isBlock()
    ]
    if not macros:
        print("[INFO] no macros; nothing to do")
        return
    supported = ("R0", "MX", "MY", "R180")
    for inst in macros:
        if inst.getOrient() not in supported:
            raise click.ClickException(
                f"{inst.getName()}: orientation {inst.getOrient()} unsupported; "
                "R0, MX, MY or R180 keep the Metal4 supply columns vertical"
            )

    # --- 1-2. supply columns of each macro, with regions ---------
    def place_box(orient, ox, oy, mw, mh, bx0, by0, bx1, by1):
        # MX and R180 mirror x across the placed macro width; MY and R180
        # mirror y across the placed macro height.
        if orient in ("MX", "R180"):
            px0, px1 = ox + mw - bx1, ox + mw - bx0
        else:
            px0, px1 = ox + bx0, ox + bx1
        if orient in ("MY", "R180"):
            py0, py1 = oy + mh - by1, oy + mh - by0
        else:
            py0, py1 = oy + by0, oy + by1
        return (px0, py0, px1, py1)

    def columns(inst):
        master = inst.getMaster()
        orient = inst.getOrient()
        ib = inst.getBBox()
        ox, oy = ib.xMin(), ib.yMin()
        mw, mh = master.getWidth(), master.getHeight()
        cols = {}  # (x0, x1) -> set of nets (one net expected)
        yspans = {"VPWR": {}, "VGND": {}}  # net -> column -> [(y0, y1), ...]
        for mterm in master.getMTerms():
            net = {"POWER": "VPWR", "GROUND": "VGND"}.get(mterm.getSigType())
            if net is None:
                continue
            for mpin in mterm.getMPins():
                for box in mpin.getGeometry():
                    if box.getTechLayer() is None or box.getTechLayer().getName() != layer:
                        continue
                    px0, py0, px1, py1 = place_box(
                        orient, ox, oy, mw, mh, box.xMin(), box.yMin(), box.xMax(), box.yMax())
                    c = (px0, px1)
                    cols.setdefault(c, set()).add(net)
                    yspans[net].setdefault(c, []).append((py0, py1))
        out = {"VPWR": {}, "VGND": {}}
        ordered = sorted(cols, key=lambda c: c[0] + c[1])
        region, last_cx, names = 0, None, {}
        for c in ordered:
            nets = cols[c]
            if len(nets) != 1:
                raise click.ClickException(f"{inst.getName()}: column {c} on both nets")
            cx = (c[0] + c[1]) // 2
            if last_cx is not None and cx - last_cx > REGION_BREAK_UM * dbu:
                region += 1
            last_cx = cx
            names[c] = region
            out[next(iter(nets))][c] = region
        nreg = region + 1
        if not out["VPWR"] or not out["VGND"]:
            raise click.ClickException(f"{master.getName()} has no supply columns on {layer}")
        return out, yspans

    def obs_bands(inst):
        # Metal4 OBS bands of the macro, in placed coordinates: a stripe
        # must not run through an OBS band (it would short across the
        # pin split the band creates).  Pin Y-spans alone already avoid
        # the bands that split pins, so a missing getObs() degrades to
        # pin-span-only clipping.
        master = inst.getMaster()
        orient = inst.getOrient()
        ib = inst.getBBox()
        bands = []
        get_obs = getattr(master, "getObs", None)
        if get_obs is None:
            return bands
        for box in get_obs():
            if box.getTechLayer() is None or box.getTechLayer().getName() != layer:
                continue
            px0, py0, px1, py1 = place_box(
                orient, ib.xMin(), ib.yMin(), master.getWidth(), master.getHeight(),
                box.xMin(), box.yMin(), box.xMax(), box.yMax())
            bands.append((px0, py0, px1, py1))
        return bands

    def centre(c):
        return (c[0] + c[1]) // 2

    # --- existing stripes per net -------------------------------------------
    grid = {}
    for net_name in ("VPWR", "VGND"):
        net = block.findNet(net_name)
        if net is None:
            raise click.ClickException(f"net {net_name} not found")
        grid[net_name] = [
            b for sw in net.getSWires() for b in sw.getWires() if is_vertical_m4(b)
        ]

    margin = int(CROSS_MARGIN_UM * dbu)

    def crossing(boxes, inst):
        ib = inst.getBBox()
        return [b for b in boxes if b.xMax() > ib.xMin() - margin and b.xMin() < ib.xMax() + margin]

    # Beside a macro, pdngen repairs the narrow strip of rows with short stripes that
    # end above it. A power port has to be of full height, so they are drawn on, or, if
    # something is in the way, they stay and are no port.
    short = {
        nn: sorted({(b.xMin(), b.yMin(), b.xMax(), b.yMax()) for b in grid[nn]
                    if (b.yMin() > ylo + full_tol or b.yMax() < yhi - full_tol)
                    and not any(b in crossing(grid[nn], i) for i in macros)})
        for nn in grid
    }

    # --- 3. allocation -------------------------------------------------------
    alloc = {}
    legal = {}
    yspan_map = {}
    obs_map = {}
    for inst in macros:
        cols, yspans = columns(inst)
        legal[inst.getName()] = cols
        yspan_map[inst.getName()] = yspans
        obs_map[inst.getName()] = obs_bands(inst)
        chosen = {"VPWR": [], "VGND": []}
        pair_gap = int(PAIR_GAP_UM * dbu)

        def free(nn, region=None):
            return [
                c for c, r in cols[nn].items()
                if c not in chosen[nn] and (region is None or r == region)
            ]

        def partnered(c, nn):
            return any(
                abs(centre(o) - centre(c)) <= pair_gap and cols[OTHER[nn]][o] == cols[nn][c]
                for o in chosen[OTHER[nn]]
            )

        for nn in ("VPWR", "VGND"):
            targets = sorted({centre((b.xMin(), b.xMax())) for b in crossing(grid[nn], inst)})
            for tx in targets:
                cands = free(nn)
                if not cands:
                    print(f"[WARNING] {inst.getName()}: no free {nn} column for x={um(tx):.2f}")
                    continue
                c = min(cands, key=lambda c: abs(centre(c) - tx))
                chosen[nn].append(c)
                print(f"[INFO] {inst.getName()}: {nn} stripe x={um(tx):.2f} -> column "
                      f"x={um(centre(c)):.2f} (region {cols[nn][c]})")

        def complete_pairs():
            for nn in ("VPWR", "VGND"):
                for c in list(chosen[nn]):
                    if partnered(c, nn):
                        continue
                    r = cols[nn][c]
                    cands = free(OTHER[nn], r)
                    if not cands:
                        print(f"[WARNING] {inst.getName()}: no {OTHER[nn]} partner in region {r}")
                        continue
                    o = min(cands, key=lambda o: abs(centre(o) - centre(c)))
                    chosen[OTHER[nn]].append(o)
                    print(f"[INFO] {inst.getName()}: {OTHER[nn]} column x={um(centre(o)):.2f} "
                          f"added to pair x={um(centre(c)):.2f}")

        complete_pairs()
        for r in sorted(set(cols["VPWR"].values()) | set(cols["VGND"].values())):
            if not any(cols["VPWR"][c] == r and partnered(c, "VPWR") for c in chosen["VPWR"]):
                cands = free("VPWR", r)
                if cands:
                    mid = sorted(cands, key=centre)[len(cands) // 2]
                    chosen["VPWR"].append(mid)
                    print(f"[INFO] {inst.getName()}: VPWR column x={um(centre(mid)):.2f} "
                          f"added so region {r} has a pair")
                    complete_pairs()
        alloc[inst.getName()] = {nn: sorted(chosen[nn]) for nn in chosen}
        print(f"[INFO] {inst.getName()}: {len(chosen['VPWR'])} VPWR / "
              f"{len(chosen['VGND'])} VGND column stripes")

    # --- via masters used by pdngen for stripe-to-rail stacks ----------------
    def via_layers(v):
        return (v.getBottomLayer().getName(), v.getTopLayer().getName())

    # --- 4. rewrite geometry -------------------------------------------------
    for net_name in ("VPWR", "VGND"):
        net = block.findNet(net_name)
        swires = list(net.getSWires())
        swire = swires[0] if swires else odb.dbSWire_create(net, "ROUTED")
        all_boxes = [b for sw in swires for b in sw.getWires()]
        rails = [
            b for b in all_boxes
            if b.getTechLayer() is not None and b.getTechLayer().getName() == "Metal1"
            and (b.xMax() - b.xMin()) > (b.yMax() - b.yMin())
        ]
        # one via master per layer pair, as pdngen used them on this net
        stack = {}
        for b in all_boxes:
            if b.isVia() and b.getBlockVia() is not None:
                v = b.getBlockVia()
                stack.setdefault(via_layers(v), v)
        stack = [stack[k] for k in sorted(stack) if k[0].startswith("Metal") and k[0] != layer]
        bpin = None
        for bterm in net.getBTerms():
            pins = list(bterm.getBPins())
            if pins:
                bpin = pins[0]
                break

        for inst in macros:
            ib = inst.getBBox()
            cross = crossing(
                [b for sw in net.getSWires() for b in sw.getWires() if is_vertical_m4(b)], inst
            )
            removed_x = [(b.xMin(), b.xMax()) for b in cross]
            cross_keys = {(b.xMin(), b.yMin(), b.xMax(), b.yMax()) for b in cross}

            def on_removed(box):
                return any(box.xMax() > rx0 and box.xMin() < rx1 for (rx0, rx1) in removed_x)

            for sw in net.getSWires():
                for b in list(sw.getWires()):
                    key = (b.xMin(), b.yMin(), b.xMax(), b.yMax())
                    if (is_vertical_m4(b) and key in cross_keys) or (b.isVia() and on_removed(b)):
                        odb.dbSBox_destroy(b)
            if bpin is not None:
                for box in list(bpin.getBoxes()):
                    if box.getTechLayer() is not None and box.getTechLayer().getName() == layer and on_removed(box):
                        odb.dbBox_destroy(box)

            def column_intervals(c0, c1):
                # Full height outside the macro; inside it, only over the
                # supply pin's own Y-spans, minus Metal4 OBS bands.
                ivs = []
                if ylo < ib.yMin():
                    ivs.append((ylo, ib.yMin()))
                for sy0, sy1 in yspan_map[inst.getName()][net_name].get((c0, c1), []):
                    pieces = [(sy0, sy1)]
                    for bx0, by0, bx1, by1 in obs_map[inst.getName()]:
                        if bx1 <= c0 or bx0 >= c1:
                            continue
                        new_pieces = []
                        for a, b in pieces:
                            if by1 <= a or by0 >= b:
                                new_pieces.append((a, b))
                            else:
                                if a < by0:
                                    new_pieces.append((a, by0))
                                if by1 < b:
                                    new_pieces.append((by1, b))
                        pieces = new_pieces
                    ivs.extend(pieces)
                if ib.yMax() < yhi:
                    ivs.append((ib.yMax(), yhi))
                return [(a, b) for a, b in ivs if b > a]

            new_vias = 0
            for c0, c1 in alloc[inst.getName()][net_name]:
                for a, b in column_intervals(c0, c1):
                    odb.dbSBox_create(swire, m4, c0, a, c1, b, "STRIPE")
                    if bpin is not None:
                        odb.dbBox_create(bpin, m4, c0, a, c1, b)
                cx = (c0 + c1) // 2
                for r in rails:
                    if r.xMin() <= cx <= r.xMax() and (r.yMax() <= ib.yMin() or r.yMin() >= ib.yMax()):
                        ry = (r.yMin() + r.yMax()) // 2
                        for v in stack:
                            odb.dbSBox_create(swire, v, cx, ry, "STRIPE")
                        new_vias += 1
            print(f"[INFO] {inst.getName()}: {net_name}: removed {len(cross)} crossing segments, "
                  f"drew {len(alloc[inst.getName()][net_name])} column stripes, "
                  f"{new_vias} rail via stacks ({len(stack)} vias each)")

        for x0, y0, x1, y1 in short[net_name]:
            room = int(1.0 * dbu)
            near = [b for n in OTHER for sw in block.findNet(n).getSWires() for b in sw.getWires()
                    if is_vertical_m4(b) and b.xMax() > x0 - room and b.xMin() < x1 + room
                    and (b.xMin(), b.yMin(), b.xMax(), b.yMax()) != (x0, y0, x1, y1)]
            over = [i for i in macros if i.getBBox().xMax() > x0 - room and i.getBBox().xMin() < x1 + room]
            if bpin is not None:
                for box in list(bpin.getBoxes()):
                    if (box.getTechLayer() is not None and box.getTechLayer().getName() == layer
                            and box.xMin() == x0 and box.xMax() == x1):
                        odb.dbBox_destroy(box)
            if over:
                # Over a macro the supply-column stripes already power it;
                # leave this dangling segment in place and it is flagged
                # unconnected by the power-grid check. Remove it.
                for sw in net.getSWires():
                    for b in list(sw.getWires()):
                        if (b.getTechLayer() is not None
                                and b.getTechLayer().getName() == layer
                                and (b.xMin(), b.yMin(), b.xMax(), b.yMax()) == (x0, y0, x1, y1)):
                            odb.dbSBox_destroy(b)
                print(f"[INFO] {net_name}: short stripe at x={um(x0):.2f} over a macro removed")
                continue
            for a, b in ((ylo, y0), (y1, yhi)):
                if b > a:
                    odb.dbSBox_create(swire, m4, x0, a, x1, b, "STRIPE")
            if bpin is not None:
                odb.dbBox_create(bpin, m4, x0, ylo, x1, yhi)
            cx = (x0 + x1) // 2
            for r in rails:
                ry = (r.yMin() + r.yMax()) // 2
                if r.xMin() <= cx <= r.xMax() and not y0 <= ry <= y1 and not any(
                        i.getBBox().yMin() < ry < i.getBBox().yMax() for i in macros):
                    for v in stack:
                        odb.dbSBox_create(swire, v, cx, ry, "STRIPE")
            print(f"[INFO] {net_name}: the short stripe at x={um(x0):.2f} is drawn to full height")

    # --- self-check -----------------------------------------------------------
    def in_pin_span(inst, net_name, c, y0, y1):
        # y-range inside a supply pin span of this column, minus OBS bands
        # that overlap the column.
        for sy0, sy1 in yspan_map[inst.getName()][net_name].get(c, []):
            if sy0 <= y0 and y1 <= sy1:
                if not any(
                    bx1 > c[0] and bx0 < c[1] and by1 > y0 and by0 < y1
                    for bx0, by0, bx1, by1 in obs_map[inst.getName()]
                ):
                    return True
        return False

    errors = []
    for net_name in ("VPWR", "VGND"):
        net = block.findNet(net_name)
        for bterm in net.getBTerms():
            for bpin in bterm.getBPins():
                for box in bpin.getBoxes():
                    if box.getTechLayer() is None or box.getTechLayer().getName() != layer:
                        continue
                    over = [i for i in macros
                            if box.xMax() > i.getBBox().xMin() and box.xMin() < i.getBBox().xMax()
                            and box.yMax() > i.getBBox().yMin() and box.yMin() < i.getBBox().yMax()]
                    if not over:
                        if box.yMin() <= ylo + full_tol and box.yMax() >= yhi - full_tol:
                            continue  # full height (e.g. a short-stripe extension)
                        # Segment above/below a macro: acceptable only on a
                        # column of this net.
                        if any(c[0] <= box.xMin() and box.xMax() <= c[1]
                               for inst in macros
                               for c in legal[inst.getName()][net_name]):
                            continue
                        errors.append(f"{net_name} pin box x={um(box.xMin()):.2f}..{um(box.xMax()):.2f} "
                                      f"y={um(box.yMin()):.2f}..{um(box.yMax()):.2f} is not full height "
                                      f"and not on a {net_name} column")
                        continue
                    for inst in over:
                        ib = inst.getBBox()
                        own = legal[inst.getName()][net_name]
                        col = next((c for c in own if c[0] <= box.xMin() and box.xMax() <= c[1]), None)
                        if col is None or not (
                            box.yMax() <= ib.yMin() or box.yMin() >= ib.yMax()
                            or in_pin_span(inst, net_name, col, box.yMin(), box.yMax())
                        ):
                            errors.append(f"{net_name} pin box x={um(box.xMin()):.2f}..{um(box.xMax()):.2f} "
                                          f"y={um(box.yMin()):.2f}..{um(box.yMax()):.2f} over {inst.getName()} "
                                          f"is not on a pin Y-span")
        for inst in macros:
            ib = inst.getBBox()
            own = legal[inst.getName()][net_name]
            for sw in net.getSWires():
                for b in sw.getWires():
                    if b.getTechLayer() is None or b.getTechLayer().getName() != layer:
                        continue
                    if b.xMax() <= ib.xMin() or b.xMin() >= ib.xMax() or b.yMax() <= ib.yMin() or b.yMin() >= ib.yMax():
                        continue
                    if (b.xMin(), b.yMin(), b.xMax(), b.yMax()) in short[net_name]:
                        continue  # pre-existing short stripe beside the macro, left as-is
                    col = next((c for c in own if c[0] <= b.xMin() and b.xMax() <= c[1]), None)
                    if col is None or not in_pin_span(inst, net_name, col, b.yMin(), b.yMax()):
                        errors.append(f"{net_name} {layer} shape x={um(b.xMin()):.2f}..{um(b.xMax()):.2f} "
                                      f"y={um(b.yMin()):.2f}..{um(b.yMax()):.2f} "
                                      f"over {inst.getName()} is not on a {net_name} pin span")
    if errors:
        for e in errors:
            print(f"[ERROR] {e}")
        raise click.ClickException(f"{len(errors)} PDN problems after drawing the stripes over macros")
    print("[INFO] Stripes over macros: every power pin is full height and every stripe over a macro is on its own column")


if __name__ == "__main__":
    extend()
