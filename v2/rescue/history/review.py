"""Read-only development evidence review. No controller loads or physics."""
import argparse
import csv
import gzip
import hashlib
import io
import json
import math
import subprocess
from collections import Counter, defaultdict
from pathlib import Path

from terrain.gate import require, validate
from v2 import check
from v2.regress import audit as reg

HERE = Path(__file__).resolve().parent
V2 = HERE.parents[1]
MAIN = V2 / 'evidence'
REV = '57c19ef329d3f82dac4702d306f969f4f15d32fb'
SOURCES = {'B45M': 'pre31', 'S29G': 'pre53', 'S29T': 'pre57', 'S29H': 'pre63'}
BANDS = ('le30', '30to50', '50to80', '80to100', 'gt100')
FIXED = ('seed', 'kind', 'task', 'stress', 'imu', 'lag', 'family', 'surface')
SLIDE = {'slide', 'walk_slide'}


def git(*args):
    return subprocess.check_output(['git', '-C', str(V2.parent), *args])


def index(name):
    raw = git('show', REV + ':v2/' + name)
    return list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig'))))


def scan():
    """Search by code SHA + all 12 gains, including runs under aliases."""
    ident = {}
    for actor, name in SOURCES.items():
        folder = MAIN / (name + '_main')
        sha = check.digest((folder / 'source.c').read_bytes())
        knobs = json.loads((folder / 'design.json').read_bytes())['variants'][actor]
        require(len(knobs) == 12 and sha not in ident, name)
        ident[sha] = actor, knobs
    # Component scripts may have the same gains but different source.
    a, b = index('a/index.csv'), index('b/index.csv')
    for row in a:
        require(row['candidate_source_sha256'] not in ident, row['batch'])
    for row in b:
        require(row['source_sha256'] not in ident, row['batch'])
        if not row['source_sha256']:
            text = (V2 / 'b' / row['path'] / 'design.json').read_text('utf8')
            require(not any(s in text for s in ident), row['batch'])
    registry = index('EXPERIMENT_REGISTRY.csv')
    selected = []
    for row in registry:
        folder = MAIN / row['batch']
        require(row['stage'].startswith('dev') and not row['batch'].startswith('final'), folder)
        raw = (folder / 'design.json').read_bytes()
        require(check.digest(raw) == row['design_sha256'], folder)
        d = json.loads(raw)
        sha = d.get('controller')
        if sha not in ident:
            continue
        actor, knobs = ident[sha]
        require(check.digest((folder / 'complete.json').read_bytes()) == row['complete_sha256'], folder)
        for alias, k in d['variants'].items():
            if k == knobs:
                selected.append((folder, actor, alias, d, sha, knobs))
    # Only the development snapshot's regression and spot manifests.
    files = git('ls-tree', '-r', REV, '--', 'v2/regress/evidence', 'v2/spot_checks')
    count = Counter()
    for line in files.decode().splitlines():
        info, path = line.split('\t')
        folder = V2.parent / path
        if not (folder.name == 'design.json' or '/spot_checks/' in path):
            continue
        raw = folder.read_bytes()
        blob = b'blob %d\0' % len(raw) + raw
        require(hashlib.sha1(blob).hexdigest() == info.split()[2], path)
        d = json.loads(raw)
        if folder.name == 'design.json':
            count['regress'] += 1
            require(d['stage'] == 'development', path)
            sha = d['controller']
            if sha in ident and ident[sha][1] == d['knobs']:
                selected.append((folder.parent, ident[sha][0], 'candidate', d, sha, d['knobs']))
        else:
            count['spot'] += 1
            for alias, result in d['results'].items():
                sha = result['source']
                if sha in ident and result['knobs'] == ident[sha][1]:
                    selected.append((folder, ident[sha][0], alias, d, sha, result['knobs']))
    print('Source scan:', len(registry), 'main,', len(a), 'A,', len(b), 'B,',
          dict(count), len(selected), 'matched batches/spot actors', flush=True)
    return selected


def cases(folder, alias, design, bank):
    if folder.suffix == '.json':
        key = tuple(design['key'])
        x, y = design['base'], design['results'][alias]['outcome']
        validate(x, key)
        validate(y, key)
        require(tuple(y[k] for k in check.KEY) == tuple(x[k] for k in check.KEY) == key, folder)
        yield x, y
    elif alias == 'candidate':
        reg.verify(folder)
        for _, _, (x, y), _ in reg.records(folder, design):
            yield x, y
    elif design['stage'] == 'development_replay':
        # Only changed/flagged trajectories were physically replayed.
        if not bank:
            _, groups, end = check.read(MAIN / 'bank_cross')
            bank.update(groups=groups, sha=end['sha256'])
        groups = bank['groups']
        complete = json.loads((folder / 'complete.json').read_bytes())
        require(design['banks'] == {'bank_cross': bank['sha']} and
                len(groups) == design['cases'] == 13440 and len(design['variants']) == 1, folder)
        require(check.digest((folder / 'source.c').read_bytes()) == design['controller'], folder)
        require(check.digest((folder / 'design.json').read_bytes()) == complete['design_sha256'], folder)
        raw = gzip.decompress((folder / 'stats.jsonl.gz').read_bytes())
        require(check.digest(raw) == complete['sha256'], folder)
        updates = {}
        for r in map(json.loads, raw.splitlines()):
            k = tuple(r[f] for f in check.KEY)
            require(k in groups and k not in updates and r['actor'] == alias, k)
            validate(r, k)
            updates[k] = r
        require(len(updates) == complete['n'], folder)
        for key, rec in groups.items():
            yield rec['code'], updates.get(key, rec['code'])
    else:
        require(design['stage'] == 'development', folder)
        _, groups, _ = check.read(folder)
        for rec in groups.values():
            yield rec['code'], rec[alias]


def slip(r):
    return r['walk_slip_mm'] if 'walk_slip_mm' in r else r['slip_mm']


def band(mm):
    require(math.isfinite(mm) and mm >= 0, 'invalid sliding')
    return BANDS[sum(mm > x for x in (30, 50, 80, 100))]


def flags(r):
    result = set(r['hard']) | set(r.get('audit_hard', []))
    if r['refused']:
        result.add('refused')
    if 'truncated' in r['errors'] and not result:
        result.add('unexplained_truncation')
    return result


def outcome(r):
    f = flags(r)
    mm = slip(r)
    require(('slide' in f or 'walk_slide' in f) == (mm > 50), 'slide flag mismatch')
    require(r['success'] == (not f and not r['errors']), 'original score mismatch')
    clear = not (f - SLIDE or r['errors'] or r['fall'] or r['refused'])
    return {'pass50': int(r['success']), 'pass100': int(clear and mm <= 100),
            'no_slide': int(clear), 'fall': int(r['fall']), 'hard': int(bool(f)),
            'cross': int(r.get('cross_complete', False)),
            **{k: int(k == band(mm)) for k in BANDS}}


def add_pair(x, y):
    require(9610000 <= x['seed'] < 9670000 and all(x[k] == y[k] for k in FIXED), 'unpaired')
    a, b = outcome(x), outcome(y)
    added = flags(y) - flags(x)
    if x.get('panel'):
        _, veto = reg.pair_summary((x, y))
        added.update(veto)
    else:
        if y['jump'] > .3900002 and y['jump'] > x['jump'] + 1e-7:
            added.add('jump')
    wood = x['kind'] == 'wood' and x['success']
    changed = x['trajectory'] != y['trajectory']
    if wood and changed:
        added.add('wood_changed')
    delta = dict(n=1, rescued=int(x['fall'] and not y['fall']),
                 new_fall=int(y['fall'] and not x['fall']),
                 rescued_pass=int(x['fall'] and y['success']),
                 rescued_pass100=int(x['fall'] and b['pass100']),
                 rescued_no_slide=int(x['fall'] and b['no_slide']),
                 gained=int(y['success'] and not x['success']),
                 lost=int(x['success'] and not y['success']),
                 new_slide=int(bool(added & SLIDE)),
                 veto=int(bool(added - SLIDE)), wood_protected=int(wood),
                 wood_changed=int(wood and changed), changed=int(changed))
    for k in a:
        delta['q09_' + k], delta[k] = a[k], b[k]
    return delta, added


def scopes(name):
    if name.startswith(('pre', 'broad')):
        prefix, panel = name.split('_')
        return (prefix, 'all'), (prefix, panel)
    return ((name, 'all'),)


def record_changes(x, y, actor, name, added):
    def fields(r, p):
        return {p + k: r.get(k) for k in ('fall', 'success', 'first_trigger', 'stop_mm',
                'yaw', 'drift_mm', 'dx', 'steps', 'vx_err', 'power_proxy', 'trajectory')} | {
                p + 'failures': ' '.join(sorted(flags(r) | set(r['errors']))),
                p + 'slip_mm': slip(r)}
    return dict(actor=actor, batch=name, panel=x.get('panel', ''),
                **{k: x[k] for k in FIXED[:-1]}, new_flags=' '.join(sorted(added)),
                **fields(x, 'q09_'), **fields(y, ''))


def as_csv(rows):
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue().encode()


def compute():
    summary, bygroup, versus = (defaultdict(Counter) for _ in range(3))
    bank, changes, reviews, sources, matched = {}, [], [], [], defaultdict(dict)
    for folder, actor, alias, d, sha, knobs in scan():
        name = folder.stem
        local = Counter()
        for x, y in cases(folder, alias, d, bank):
            delta, added = add_pair(x, y)
            local.update(delta)
            for prefix, panel in scopes(name):
                summary[actor, prefix, panel].update(delta)
            prefix, panel = scopes(name)[-1]
            for label, group in (('surface', x['kind']), ('family', x['family']),
                                 ('command', x['task']), ('surface_family', f"{x['kind']}/F{x['family']}")):
                bygroup[actor, prefix, panel, label, str(group)].update(delta)
            if delta['changed'] or added:
                changes.append(record_changes(x, y, actor, name, added))
            if max(slip(x), slip(y)) > 80:
                reviews.append(record_changes(x, y, actor, name, added))
            if name.startswith(('pre', 'broad')):
                label = 'first' if name.startswith('pre') else 'second'
                key = label, panel, x.get('panel'), *(x[k] for k in check.KEY)
                require(actor not in matched[key], key)
                matched[key][actor] = (x['trajectory'], y['trajectory'], y['fall'], y['success'])
        sources.append(dict(actor=actor, alias=alias, batch=name, source_sha256=sha,
                            knobs=json.dumps(knobs, separators=(',', ':')),
                            path=folder.relative_to(V2).as_posix(), **local))
        print(name, actor, local['n'], 'veto', local['veto'], flush=True)
    for (label, panel, _, seed, task, kind, stress), group in matched.items():
        require(len(group) == (4 if label == 'first' else 3) and
                len({v[0] for v in group.values()}) == 1, (label, panel, seed))
        _, ref, f0, p0 = group['S29H']
        for actor, (_, trajectory, f1, p1) in group.items():
            if actor == 'S29H':
                continue
            for col in ['all', panel] + (['main_mat'] if kind == 'mat' and panel == 'main' else []):
                versus[label, actor, col].update(dict(n=1, changed=int(ref != trajectory),
                    saved=int(f0 and not f1), added_fall=int(f1 and not f0),
                    gained=int(p1 and not p0), lost=int(p0 and not p1)))
    def tab(agg, columns):
        return as_csv([dict(zip(columns.split(), key)) | val for key, val in sorted(agg.items())])
    return {'sources.csv': as_csv(sources), 'summary.csv': tab(summary, 'actor batch panel'),
            'groups.csv': tab(bygroup, 'actor batch panel dimension level'),
            'changes.csv': as_csv(changes), 'over80.csv': as_csv(reviews),
            'vs_S29H.csv': tab(versus, 'set actor panel')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, help='write to a new directory, default verifies tracked tables')
    args = parser.parse_args()
    tables = compute()
    if args.out:
        args.out.mkdir(exist_ok=False)
    for name, data in tables.items():
        if args.out:
            with (args.out / name).open('xb') as f:
                f.write(data)
        else:
            require((HERE / 'tables' / name).read_bytes() == data, 'changed ' + name)
    print('Verified', len(tables), 'development tables')


if __name__ == '__main__':
    main()
