"""Read USB geometry from the native PCB. No dependency on an active EDA session."""
from collections import defaultdict
import argparse
import csv
import hashlib
import heapq
import json
from math import dist
from pathlib import Path
from epro import board_data, pads, transform

PORTS = {
    'USB_1_P': {'MCU': 'U26.33', 'A': 'USB2.A6', 'B': 'USB2.B6', 'TVS': 'U4.2'},
    'USB_1_N': {'MCU': 'U26.32', 'A': 'USB2.A7', 'B': 'USB2.B7', 'TVS': 'U30.2'},
}


def measure(name, items, pins):
    points, graph = defaultdict(set), defaultdict(list)
    lines, vias, total = [], [], 0.

    def connect(a, b, cost):
        graph[a].append((b, cost))
        graph[b].append((a, cost))

    for (kind, uid), record in items.items():
        if record.get('netName') != name:
            continue
        if kind == 'LINE':
            layer = record['layerId']
            if layer not in [1, 2]:
                raise ValueError(f'{name} uses inner signal layers; check via spans')
            a, b = [(record[end+'X'], record[end+'Y']) for end in ('start', 'end')]
            total += dist(a, b)
            lines.append((layer, a, b))
            points[layer].update((a, b))
        if kind == 'VIA':
            xy = record['centerX'], record['centerY']
            vias.append(xy)
            connect((1, *xy), (2, *xy), 0.)
            points[1].add(xy)
            points[2].add(xy)
        if kind in ('ARC','POLY','POUR','FILL'):
            raise ValueError(f'Unhandled USB geometry {kind} {uid} on {name}')
    endpoints, offsets = {}, {}
    for key, label in PORTS[name].items():
        net, layer, xy = pins[label]
        if net != name:
            raise ValueError(f'Wrong net on {label}: {net}')
        pt = min(points[layer], key=lambda p: dist(xy, p))
        if dist(pt, xy) > .05:
            raise ValueError(f'{name} {label} misses centreline by {dist(pt,xy)} mil')
        offsets[label] = round(dist(pt, xy), 6)
        endpoints[key] = (layer, *pt)

    # Split collinear records at a via or T-junction, preserving planar lengths.
    for layer, a, b in lines:
        length = dist(a, b)
        if not length:
            continue
        ux, uy = [(y-x)/length for x,y in zip(a,b)]
        cuts = []
        for point in points[layer]:
            dx, dy = point[0]-a[0], point[1]-a[1]
            t = dx*ux + dy*uy
            if -.0001 <= t <= length+.0001 and abs(dx*uy-dy*ux) <= .0001:
                cuts.append((t, (layer, *point)))
        cuts.sort()
        for (t, p), (u, q) in zip(cuts, cuts[1:]):
            connect(p, q, u-t)
    source = endpoints['MCU']
    paths, queue = {source: (0., 0)}, [(0., 0, source)]
    while queue:
        length, hops, here = heapq.heappop(queue)
        if paths[here] != (length, hops):
            continue
        for node, cost in graph[here]:
            candidate = (length+cost, hops+int(here[0] != node[0]))
            if candidate < paths.get(node, (float('inf'), 0)):
                paths[node] = candidate
                heapq.heappush(queue, (*candidate, node))
    if len(paths) != len(graph) or not all(p in paths for p in endpoints.values()):
        raise ValueError(f'{name}: disconnected centreline graph')
    measured = {key: dict(mil=paths[node][0], hops=paths[node][1])
                for key, node in endpoints.items() if key != 'MCU'}
    measured['total'] = dict(mil=total, hops=len(vias))
    return dict(ports=PORTS[name], paths=measured, snap_mil=offsets, segments=len(lines), vias=len(vias))


def check(project, folder):
    docs, board, attrs = board_data(project)
    pins = {label:(net, part['layerId'], transform(part, pad['centerX'], pad['centerY']))
            for label, net, part, pad in pads(docs, board, attrs) if net in PORTS}
    nets = {name:measure(name, board, pins) for name in PORTS}
    rows = []
    for route in ['total','A','B','TVS']:
        p, n = [result['paths'][route] for result in nets.values()]
        delta = abs(p['mil'] - n['mil'])
        rows.append(dict(route=route, plus_mm=round(p['mil']*.0254, 8),
                         minus_mm=round(n['mil']*.0254, 8), abs_delta_mm=round(delta*.0254, 8),
                         abs_delta_mil=round(delta, 8), plus_via_count=p['hops'], minus_via_count=n['hops']))
    result = dict(sha256=hashlib.sha256(project.read_bytes()).hexdigest(),
                  method='total 为整网 LINE 中心线合计和过孔总数。A、B、TVS 分别统计 MCU 至该焊盘的最短路径和跨层次数。未计孔壁、封装内走线和电气时延。',
                  nets=nets, lengths=rows)
    folder.mkdir(parents=True, exist_ok=True)
    (folder/'usb.json').write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
    with (folder/'usb.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return rows
