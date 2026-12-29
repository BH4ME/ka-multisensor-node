"""Read the active records of a local EasyEDA Pro project. Never edits the archive."""
from pathlib import Path
from zipfile import ZipFile
import json
import math


def read(path, kinds=('FOOTPRINT', 'PCB')):
    docs, rows = {}, None
    with ZipFile(path) as src:
        payload, = (name for name in src.namelist() if name.endswith('.epru'))
        with src.open(payload) as raw:
            for line in raw:
                if not line.strip():
                    continue
                header, sep, data = line.rstrip(b'\r\n').partition(b'||')
                if not sep:
                    raise ValueError('Invalid EPRU record')
                info = json.loads(header)
                data = data.removesuffix(b'|')
                if info['type'] == 'DOCHEAD':
                    body = json.loads(data)
                    rows = None
                    if body['docType'] in kinds:
                        rows = {}
                        docs[body['uuid']] = (body['docType'], rows)
                elif rows is not None:
                    key = (info['type'], info['id'])
                    ticket = info['ticket']
                    if key not in rows or rows[key][0] <= ticket:
                        rows[key] = (ticket, json.loads(data) if data else None)
    return {uid: (kind, {k: v for k, (_, v) in part.items() if v is not None})
            for uid, (kind, part) in docs.items()}


def board_data(path):
    docs = read(path, ('DEVICE', 'FOOTPRINT', 'PCB'))
    board, = [data for kind, data in docs.values() if kind == 'PCB']
    attrs = {}
    for (kind, uid), row in board.items():
        if kind == 'ATTR':
            attrs.setdefault(row.get('parentId'), {})[row['key']] = row['value']
    for meta in attrs.values():
        if not meta.get('Footprint') and meta.get('Device') in docs:
            device = docs[meta['Device']][1]['META', 'META']
            meta['Footprint'] = device['attributes']['Footprint']
    return docs, board, attrs


def transform(part, x, y):
    if part['layerId'] == 2:
        y = -y
    angle = math.radians(part['angle'])
    c, s = math.cos(angle), math.sin(angle)
    return (part['x'] + c*x - s*y, part['y'] + s*x + c*y)


def pads(docs, board, attrs):
    nets = {tuple(json.loads(key)[1:]): v.get('padNet', '') for (kind, key), v in board.items()
            if kind == 'PAD_NET'}
    for (kind, uid), part in board.items():
        if kind != 'COMPONENT':
            continue
        meta = attrs.get(uid, {})
        if not meta.get('Footprint'):
            raise KeyError('Footprint missing: ' + str(meta.get('Designator', uid)))
        for (element, padid), pad in docs[meta['Footprint']][1].items():
            if element == 'PAD':
                number = str(pad['num'])
                label = str(meta['Designator']) + '.' + number
                yield label, nets.get((uid, number, padid), ''), part, pad
