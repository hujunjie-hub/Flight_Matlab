"""Package verified Simulink ports without changing firmware sources."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PORT_MANIFEST = Path(__file__).with_name('firmware') / 'ports.json'
RUNTIME_SOURCES = {'rt_nonfinite.c', 'rtGetInf.c', 'rtGetNaN.c'}


def package(code, output, flight):
    definitions = json.loads(PORT_MANIFEST.read_text(encoding='utf-8'))['ports']
    report = json.loads((code / 'verification' / 'report.json').read_text(encoding='utf-8-sig'))
    ports = {}
    files = {}
    verified_contents = {}
    runtime = {}
    shared_paths = []
    references = {}
    for definition in definitions:
        name = definition['name']
        if name not in report['verified_ports']:
            raise ValueError(f'Run the Flight parity tests for {name} before packaging')
        for source in definition['referenceFiles']:
            relative = 'middleware/model/' + source
            digest = sha256((flight / relative).read_text(encoding='utf-8-sig').encode('utf-8')).hexdigest()
            if report['firmware_files'].get(relative) != digest:
                raise ValueError(f'Rerun parity after changing {relative}')
            references[relative] = digest
        ports[name] = []
        bundle = code / 'flight_ports' / name
        inputs = sorted(p for p in bundle.iterdir() if p.is_file() and p.suffix in {'.c', '.h'})
        required = {definition['source'], *(model + '.c' for model in definition['models'])}
        if required - {path.name for path in inputs}:
            raise ValueError(f'Incomplete code generation for {name}')
        for path in inputs:
            relative = path.relative_to(code).as_posix()
            contents = path.read_bytes()
            digest = sha256(contents).hexdigest()
            if report['files'].get(relative) != digest:
                raise ValueError(f'Rerun parity after changing {relative}')
            files[relative] = digest
            verified_contents[relative] = contents
            if path.name in RUNTIME_SOURCES:
                body = re.sub(rb'/\*.*?\*/\s*', b'', contents, flags=re.S)
                if path.name in runtime and runtime[path.name] != body:
                    raise ValueError(f'Incompatible generated C runtime: {relative}')
                if path.name not in runtime:
                    runtime[path.name] = body
                    shared_paths.append(relative)
            elif path.suffix == '.c':
                ports[name].append(relative)

    manifest = json.dumps({'schema': 1, 'firmware_commit': report['firmware_commit'],
                           'firmware_files': references,
                           'ports': ports, 'runtime': shared_paths, 'files': files}, indent=2) + '\n'
    version = sha256(manifest.encode('utf-8')).hexdigest()
    output.mkdir(parents=True, exist_ok=True)
    target = output / version
    if target.is_dir():
        if ((target / 'bundle.json').read_text(encoding='utf-8') != manifest or
                any(sha256((target / path).read_bytes()).hexdigest() != digest
                    for path, digest in files.items())):
            raise ValueError(f'Existing bundle is incomplete or modified: {target}')
        return target
    with tempfile.TemporaryDirectory(dir=output) as folder:
        draft = Path(folder) / 'bundle'
        for relative, contents in verified_contents.items():
            destination = draft / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(contents)
        (draft / 'bundle.json').write_text(manifest, encoding='utf-8')
        draft.rename(target)
    return target


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flight_candidate', nargs='?', type=Path, default=ROOT.parent / 'Flight')
    parser.add_argument('--code', type=Path, default=ROOT / 'work/mbd_codegen/arm_stm32')
    parser.add_argument('--output', type=Path, help='Bundle parent directory; defaults to Flight/work/mbd_bundle')
    options = parser.parse_args()
    output = options.output or options.flight_candidate / 'work/mbd_bundle'
    print(package(options.code.resolve(), output.resolve(), options.flight_candidate.resolve()))
