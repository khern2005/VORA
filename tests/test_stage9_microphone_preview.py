"""Test the new functional microphone-to-Stage9 preview boundary. No USB I/O."""
import pytest
import stage9_microphone_preview as bridge


def test_explicit_home_hypothesis_is_parsed():
    assert bridge.parse_hypothetical_start('0 0 0 0 0') == (0.,)*5


@pytest.mark.parametrize('value', ['', '  ', '0 0 0 0', '0 0 0 0 nan', '0 0 0 0 inf', '1 2 3 4 nope'])
def test_missing_or_invalid_hypothesis_fails_closed(value):
    with pytest.raises(ValueError):
        bridge.parse_hypothetical_start(value)


def test_spoken_station_uses_existing_stage9_path(monkeypatch):
    calls = []
    def mock_preview(text, *, assumed_start_degrees, library=None):
        calls.append((text, assumed_start_degrees))
        return {'station_id': 'position1', 'execution_authorized': False}
    monkeypatch.setattr(bridge, 'preview_spoken_station', mock_preview)
    result = bridge.preview_voice_station('go to position one', start_text='0 0 0 0 0')
    assert result['execution_authorized'] is False
    assert calls == [('go to position one', (0.,)*5)]


def test_default_start_reads_env(monkeypatch):
    monkeypatch.setenv(bridge.START_ENV, '10,20,30,40,0')
    seen = []
    def fake(text, *, assumed_start_degrees, library=None):
        seen.append(assumed_start_degrees)
        return {'execution_authorized': False}
    monkeypatch.setattr(bridge, 'preview_spoken_station', fake)
    bridge.preview_voice_station('go to position two')
    assert seen == [(10.,20.,30.,40.,0.)]


def test_no_silent_home_default(monkeypatch):
    monkeypatch.delenv(bridge.START_ENV, raising=False)
    def forbidden(*a, **kw):
        raise AssertionError('must not invoke planner without an explicit starting hypothesis')
    monkeypatch.setattr(bridge, 'preview_spoken_station', forbidden)
    with pytest.raises(ValueError, match=bridge.START_ENV):
        bridge.preview_voice_station('go to position one')
