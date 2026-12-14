"""
Where every calibration is recorded, as timestamped text files:

    ~/wheel_calibration_logs/            (or $WHEEL_CALIB_LOG_DIR, or --log-dir)
      FL/
        history.txt                      one line per calibration event, from ANY command
        2026-12-14_18-30-05_zero/        one folder per run
        2026-12-14_18-32-40_autocalibrate/
"""
import datetime
import os
import sys

WHEEL_NAMES = {1: 'FR', 2: 'FL', 3: 'BR', 4: 'BL'}


def log_root(override=None):
    return os.path.abspath(os.path.expanduser(
        override or os.environ.get('WHEEL_CALIB_LOG_DIR') or '~/wheel_calibration_logs'))


def now_text():
    return datetime.datetime.now().isoformat(sep=' ', timespec='seconds')


def run_dir(wheel, kind, override=None):
    """A new, never-reused folder <root>/<wheel>/<timestamp>_<kind>."""
    base = os.path.join(log_root(override), wheel,
                        f'{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}_{kind}')
    path, n = base, 1
    while os.path.exists(path):
        n += 1
        path = f'{base}_{n}'
    os.makedirs(path)
    return path


def history(wheel, text, override=None):
    folder = os.path.join(log_root(override), wheel)
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, 'history.txt'), 'a') as f:
        f.write(f'{now_text()}  {text}\n')


class _Tee:
    def __init__(self, stream, parts):
        self.stream, self.parts = stream, parts

    def write(self, text):
        self.parts.append(text)
        return self.stream.write(text)

    def __getattr__(self, name):
        return getattr(self.stream, name)


class Transcript:
    """Copies everything printed (and how it ended) into <folder>/console.txt.
    Set .folder once the run folder exists; earlier output is included."""

    def __enter__(self):
        self.folder, self.parts = None, []
        self.streams = sys.stdout, sys.stderr
        sys.stdout, sys.stderr = (_Tee(s, self.parts) for s in self.streams)
        return self

    def __exit__(self, kind, value, traceback):
        sys.stdout, sys.stderr = self.streams
        if self.folder:
            # keep only the final state of lines redrawn with \r
            text = '\n'.join(line.split('\r')[-1] for line in ''.join(self.parts).split('\n'))
            if kind is not None and not (kind is SystemExit and value.code in (0, None)):
                text += f'\nended: {kind.__name__}: {value}\n'
            with open(os.path.join(self.folder, 'console.txt'), 'w') as f:
                f.write(f'$ {" ".join(sys.argv)}\n# {now_text()}\n{text}')
        return False


def write_table(path, title, names, columns):
    """Comma-separated text with '#' title lines and one header row."""
    with open(path, 'w') as f:
        for line in [f'written {now_text()}', *title]:
            f.write(f'# {line}\n')
        f.write(','.join(names) + '\n')
        for row in zip(*columns):
            f.write(','.join(v if isinstance(v, str) else f'{float(v):.10g}' for v in row) + '\n')
