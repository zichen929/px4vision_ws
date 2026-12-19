"""Compare a QGC parameter backup with the Mini SIH baseline, offline."""
import argparse
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[2] / 'px4/params/sih/mini_quad.params'


def read_params(path, columns):
    values = {}
    for number, line in enumerate(path.read_text().splitlines(), 1):
        fields = line.partition('#')[0].split()
        if not fields:
            continue
        if len(fields) != columns:
            raise ValueError(f'{path}:{number}: expected {columns} fields')
        if columns == 5 and fields[1] != '1':
            continue  # QGC export may also contain non-autopilot components.
        name, value = fields[:2] if columns == 2 else fields[2:4]
        if name in values:
            raise ValueError(f'{path}:{number}: duplicate {name}')
        values[name] = float(value)
    return values


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('backup', type=Path, help='single-vehicle QGC five-column export')
    expected = read_params(PROFILE, 2)
    actual = read_params(parser.parse_args().backup, 5)
    errors = [f"{name}: expected {value:g}, found {actual.get(name, 'missing')}"
              for name, value in expected.items() if actual.get(name) != value]
    if errors:
        raise SystemExit('\n'.join(errors))
    print(f'{len(expected)} SIH settings match {PROFILE.name}')
