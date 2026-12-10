"""Les tests n'utilisent pas reglages_essai.json : ils vérifient les valeurs par défaut de conduire.py."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import conduire  # noqa: E402
import conduire_mehdi  # noqa: E402


@pytest.fixture(autouse=True)
def sans_fichier_de_reglages(monkeypatch):
    monkeypatch.setattr(conduire_mehdi, "FICHIER_REGLAGES", "")
