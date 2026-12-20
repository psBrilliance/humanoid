"""Robot Lab: motor inventory, bench tests and logs for the humanoid (single user, LAN only).

Runs on the PC (WSL); the bench tools run on the Pi over SSH (`ssh kali`).
"""

import os
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent.parent  # ~/humanoid/robot-lab
REPO_DIR = BASE_DIR.parent  # ~/humanoid

SECRET_KEY = os.environ.get("ROBOTLAB_SECRET", "robotlab-lan-only-not-secret")
DEBUG = os.environ.get("ROBOTLAB_DEBUG", "1") == "1"
ALLOWED_HOSTS = ["*"]  # personal app on the home LAN, like the other Django apps here

# The Claude Code chat this project is worked on in (header link on every page, opens in a new tab).
# Point it at a new chat with ROBOTLAB_CHAT_URL, or edit it here.
CHAT_URL = os.environ.get("ROBOTLAB_CHAT_URL", "https://claude.ai/code/session_01NQjiSU2oM7ypXgjCmYFVPB")

INSTALLED_APPS = [
  "django.contrib.admin",
  "django.contrib.auth",
  "django.contrib.contenttypes",
  "django.contrib.sessions",
  "django.contrib.messages",
  "django.contrib.staticfiles",
  "motors",
  "prints",
  "roadmap",
]

MIDDLEWARE = [
  "django.middleware.security.SecurityMiddleware",
  "django.contrib.sessions.middleware.SessionMiddleware",
  "django.middleware.common.CommonMiddleware",
  "django.middleware.csrf.CsrfViewMiddleware",
  "django.contrib.auth.middleware.AuthenticationMiddleware",
  "django.contrib.messages.middleware.MessageMiddleware",
  "django.middleware.clickjacking.XFrameOptionsMiddleware",
]

ROOT_URLCONF = "robotlab.urls"

TEMPLATES = [
  {
    "BACKEND": "django.template.backends.django.DjangoTemplates",
    "DIRS": [],
    "APP_DIRS": True,
    "OPTIONS": {
      "context_processors": [
        "django.template.context_processors.request",
        "django.contrib.auth.context_processors.auth",
        "django.contrib.messages.context_processors.messages",
        "django.template.context_processors.media",
        "motors.context.lab",
      ],
    },
  },
]

WSGI_APPLICATION = "robotlab.wsgi.application"

# ROBOTLAB_DB points tests/demos at another file; never experiment on the real one.
DATABASES = {
  "default": {
    "ENGINE": "django.db.backends.sqlite3",
    "NAME": os.environ.get("ROBOTLAB_DB", str(BASE_DIR / "db.sqlite3")),
    "OPTIONS": {"timeout": 20},  # the run worker writes while pages read
  }
}

LANGUAGE_CODE = "en-us"
TIME_ZONE = "America/Los_Angeles"
USE_I18N = True
USE_TZ = True

STATIC_URL = "static/"
MEDIA_URL = "media/"
MEDIA_ROOT = Path(os.environ.get("ROBOTLAB_MEDIA", str(BASE_DIR / "media")))
DEFAULT_AUTO_FIELD = "django.db.models.BigAutoField"

# --- the bench -------------------------------------------------------------------
PI_HOST = os.environ.get("ROBOTLAB_PI_HOST", "kali")  # ~/.ssh/config alias
PI_DIR = os.environ.get("ROBOTLAB_PI_DIR", "robstride")  # tools live in ~/robstride on the Pi
TOOLS_DIR = REPO_DIR / "pi"  # source of truth for the bench tools
TOOL_FILES = ("robstride_at.py", "robstride_move.py", "robstride_can.py", "battery.py")  # battery.py: the battery watchdog (2026-12-14)
# The bench's USB-CAN adapter: an interface name (can0) = the candleLight / gs_usb adapter through SocketCAN
# (robstride_can.py; bring it up on the Pi first, once per boot); "" = the old serial AT adapter. Every tool command
# gets --can <it>. can0 since 2026-12-09 (the candleLight adapter replaced the serial one on the bench).
PI_CAN = os.environ.get("ROBOTLAB_PI_CAN", "can0")
BENCH_LOGS = REPO_DIR / "pi" / "logs"
PRINTS = REPO_DIR / "prints"  # STL/PNG/STEP by body part + checks/<target>.json (./cad/run build all)
