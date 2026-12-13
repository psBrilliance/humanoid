#!/usr/bin/env bash
# Install or refresh the Robot Lab service:  sudo robot-lab/install_service.sh
# Fills the template django-robotlab.service with this folder and your user, then (re)starts it.
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd -P)"
U="${SUDO_USER:-$(id -un)}"
sed "s#@DIR@#$DIR#g; s#@USER@#$U#g" "$DIR/django-robotlab.service" > /etc/systemd/system/django-robotlab.service
systemctl daemon-reload
systemctl enable django-robotlab >/dev/null
systemctl restart django-robotlab
systemctl --no-pager --lines=0 status django-robotlab
