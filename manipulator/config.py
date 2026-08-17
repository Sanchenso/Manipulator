"""Загрузка конфигов.

Все конфиги читаются явно в UTF-8: на Windows системная локаль иначе ломает
кириллицу в комментариях.
"""

from pathlib import Path
from typing import Any

import yaml

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"


def load(name: str) -> dict[str, Any]:
    """Читает config/<name>.yaml, отдавая приоритет локальному переопределению.

    Если рядом лежит <name>.local.yaml — берётся он. Это позволяет держать
    машинно-зависимые вещи (номер COM-порта на другом ПК) вне репозитория.
    """
    local = CONFIG_DIR / f"{name}.local.yaml"
    path = local if local.exists() else CONFIG_DIR / f"{name}.yaml"
    if not path.exists():
        raise FileNotFoundError(f"Конфиг не найден: {path}")
    with path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)
