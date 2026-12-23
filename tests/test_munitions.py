"""Unit tests for the munitions magazine and kamikaze state machine."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim.munitions import (  # noqa: E402
    CANCELLED,
    DETONATED,
    FLYING,
    MunitionState,
    as_target,
)


def test_fire_consumes_ammo_and_enforces_cooldown() -> None:
    s = MunitionState(capacity=6, ammo=6, cooldown_s=0.8, reload_s=2.0)
    assert s.fire(0.0, (1.0, 2.0, 3.0)) is True
    assert s.ammo == 5
    assert s.shots_fired == 1
    assert s.shot_seq == 1
    assert s.last_shot_target == (1.0, 2.0, 3.0)
    assert s.fire(0.1, (4.0, 5.0, 6.0)) is False
    assert s.ammo == 5
    assert s.fire(0.9, (4.0, 5.0, 6.0)) is True
    assert s.ammo == 4


def test_empty_magazine_requires_reload() -> None:
    s = MunitionState(capacity=3, ammo=1, cooldown_s=0.1, reload_s=1.0)
    assert s.fire(0.0, (0.0, 0.0, 2.0)) is True
    assert s.ammo == 0
    assert s.fire(0.2, (0.0, 0.0, 2.0)) is False
    assert s.begin_reload(0.2) is True
    assert s.complete_reload(0.7) is False
    assert s.complete_reload(1.2) is True
    assert s.ammo == 3
    assert s.fire(1.3, (0.0, 0.0, 2.0)) is True


def test_kamikaze_flies_to_target_and_detonates() -> None:
    s = MunitionState()
    assert s.start_kamikaze(0.0, (10.0, 0.0, 3.0)) is True
    assert s.kamikaze_state == FLYING
    assert s.kamikaze_active is True
    assert s.kamikaze_due((0.0, 0.0, 1.0), (10.0, 0.0, 3.0), 1.0) is False
    assert s.kamikaze_due((10.0, 0.0, 3.0), (10.0, 0.0, 3.0), 1.0) is True
    assert s.detonate(2.0) is True
    assert s.kamikaze_state == DETONATED
    assert s.kamikaze_active is False
    assert s.detonated_at == 2.0
    assert s.kamikaze_due((10.0, 0.0, 3.0), (10.0, 0.0, 3.0), 3.0) is False


def test_kamikaze_timeout_and_cancel() -> None:
    s = MunitionState()
    s.start_kamikaze(0.0, (100.0, 100.0, 2.0))
    assert s.kamikaze_due((0.0, 0.0, 1.0), (100.0, 100.0, 2.0), 20.0, timeout=20.0) is True
    assert s.detonate(20.0) is True

    s2 = MunitionState()
    s2.start_kamikaze(0.0, (5.0, 5.0, 2.0))
    assert s2.cancel_kamikaze(1.0) is True
    assert s2.kamikaze_state == CANCELLED
    assert s2.kamikaze_active is False
    assert s2.kamikaze_target is None
    assert s2.kamikaze_due((5.0, 5.0, 2.0), (5.0, 5.0, 2.0), 2.0) is False


def test_status_dict_is_json_friendly() -> None:
    import json

    s = MunitionState()
    s.fire(0.0, (1.0, 2.0, 3.0))
    payload = s.status_dict(0.0)
    encoded = json.dumps(payload)
    assert '"ammo": 5' in encoded
    assert payload["kamikaze_state"] == "IDLE"
    assert as_target((7.0, 8.0)) == (7.0, 8.0, 0.0)
    assert as_target(None) is None