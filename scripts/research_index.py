"""Build or search the local research catalog without reading long reports."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/python'))
from hp_sim5_research.archive import catalog_root, render_index, write_index

OUTPUT_ROOT = ROOT / 'research/output'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=OUTPUT_ROOT,
                        help='Catalog root (default searches research/output and research/archive)')
    parser.add_argument('--search', help='Match text in titles, directory names and abstracts, in relevance order')
    parser.add_argument('--limit', type=int, help='Maximum results to print (default: 10)')
    parser.add_argument('--machine', help='Match a recorded machine name')
    parser.add_argument('--status', help='Match exploratory, reproduced, contradicted or superseded')
    parser.add_argument('--revision', help='Match a recorded Git revision or prefix')
    parser.add_argument('--evidence-type', help='Match hardware, simulation, synthetic, theoretical or imported')
    args = parser.parse_args()
    if args.limit is not None and args.limit < 1:
        parser.error('--limit must be positive')
    args.root = catalog_root(args.root)
    filters = dict(machine=args.machine, status=args.status, revision=args.revision,
                   evidence_type=args.evidence_type)
    if any(value is not None for value in (args.search, args.limit, *filters.values())):
        archive_root = OUTPUT_ROOT.with_name('archive') if args.root.resolve() == OUTPUT_ROOT else None
        print(render_index(args.root, args.search, limit=args.limit or 10,
                           archive_root=archive_root, **filters), end='')
    else:
        write_index(args.root)
        print(args.root / 'index.md')


if __name__ == '__main__':
    main()
