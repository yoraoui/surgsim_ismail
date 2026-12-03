#!/usr/bin/env bash
# (Re)crée l'environnement Python "ismail" (accès à rclpy via --system-site-packages).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
python3 -m venv --system-site-packages ismail
./ismail/bin/pip install --upgrade pip
./ismail/bin/pip install -r requirements.txt
./ismail/bin/python -c "import numpy, scipy, pandas, matplotlib, rclpy; print('venv ismail OK, numpy', numpy.__version__)"
