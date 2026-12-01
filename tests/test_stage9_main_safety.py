
import pytest
import main as app


def test_movement_disabled_by_default():
    assert app.ENABLE_MOVEMENT is False


def test_legacy_hardware_path_is_blocked(monkeypatch):
    calls = []

    def forbidden(*args, **kwargs):
        calls.append((args, kwargs))
        raise AssertionError("Hardware must not be accessed")

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", True)
    monkeypatch.setattr(app, "connect_pico", forbidden)
    monkeypatch.setattr(app, "execute_command", forbidden)

    with pytest.raises(RuntimeError, match="review-only"):
        app.main()

    assert calls == []


def test_stop_in_preview_mode_never_uses_serial(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Hardware must not be accessed")

    monkeypatch.setattr(app, "ENABLE_MOVEMENT", False)
    monkeypatch.setattr(app, "connect_pico", forbidden)
    monkeypatch.setattr(app, "execute_command", forbidden)
    monkeypatch.setattr(app, "load_model", lambda path: object())
    monkeypatch.setattr(
        app, "listen_live",
        lambda model, device: iter(["stop"])
    )

    app.main()
