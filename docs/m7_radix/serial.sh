set -eu
sha256sum -c build.sha256
python3 -Bu run.py
