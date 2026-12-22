set -eu
sha256sum -c BUILD.sha256
python3 -Bu run.py
